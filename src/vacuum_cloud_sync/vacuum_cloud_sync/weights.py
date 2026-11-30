"""Download of the approved escape-policy weights (spec 009b-R06, D-32). Pure stdlib, injected HTTP getter.

`GET url` with `If-None-Match: <stored ETag>`; 304 changes nothing; on 200 the sidecar `<url>.sha256` is fetched,
the sha256 of the body must equal its first token and the JSON must have format `vacuum-escape-policy/1`. Then the
body and the sidecar go to temporary files next to `policy_path`, are fsynced, and renamed (weights, then sidecar),
and the ETag is stored last in `<policy_path>.etag`. Anything else writes nothing and keeps the stored ETag.
The node never loads the weights: `escape_server` re-reads `policy_path` (008-R16).
"""
import hashlib
import json
import os
import tempfile
import threading
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple

FORMAT = 'vacuum-escape-policy/1'
DOWNLOADED, NOT_MODIFIED, REJECTED, FAILED, CANCELLED = 'downloaded', 'not_modified', 'rejected', 'failed', 'cancelled'
MAX_BYTES = 32 * 1024 * 1024

# http_get(url, headers, timeout_s) -> (status, response headers, body); raises on network errors and timeouts.
HttpGet = Callable[[str, Dict[str, str], float], Tuple[int, Dict[str, str], bytes]]


class HttpError(Exception):
    """A transport-level problem of the default getter (too large a body, malformed response)."""


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def urllib_get(url: str, headers: Dict[str, str], timeout_s: float, max_bytes: int = MAX_BYTES):
    """The default getter: standard library only. A non-2xx status is returned, not raised (304 included)."""
    if not url.lower().startswith(('http://', 'https://')):
        raise HttpError('weights_url must be http or https')
    request = urllib.request.Request(url, headers=headers, method='GET')
    opener = urllib.request.build_opener(_NoRedirect)
    try:
        with opener.open(request, timeout=timeout_s) as response:
            body = response.read(max_bytes + 1)
            status, response_headers = response.status, dict(response.headers.items())
    except urllib.error.HTTPError as error:             # also 304: urllib raises for every non-2xx
        try:
            body = error.read(max_bytes + 1)
        except OSError:
            body = b''
        status, response_headers = error.code, dict(error.headers.items()) if error.headers else {}
    if len(body) > max_bytes:
        raise HttpError(f'response larger than {max_bytes} bytes')
    return status, response_headers, body


@dataclass
class WeightsResult:
    status: str
    etag: Optional[str] = None
    reason: str = ''


def _header(headers: Dict[str, str], name: str) -> Optional[str]:
    for key, value in headers.items():
        if key.lower() == name.lower():
            return value
    return None


class WeightsFetcher:
    def __init__(self, http_get: HttpGet, policy_path: str, timeout_s: float,
                 cancel: Optional[threading.Event] = None, logger: Optional[Callable[[str], None]] = None):
        self._get = http_get
        self._path = policy_path
        self._timeout = timeout_s
        self._cancel = cancel or threading.Event()
        self._log = logger or (lambda message: None)

    def fetch(self, url: str) -> WeightsResult:
        if self._cancel.is_set():
            return WeightsResult(CANCELLED)
        headers = {}
        etag = self._stored_etag()
        if etag:
            headers['If-None-Match'] = etag
        try:
            status, response_headers, body = self._get(url, headers, self._timeout)
        except Exception as error:                          # timeout, refused, DNS, oversized: all "failed"
            return WeightsResult(FAILED, reason=f'GET failed: {type(error).__name__}')
        if status == 304:
            return WeightsResult(NOT_MODIFIED, etag)
        if status != 200:
            return WeightsResult(FAILED, reason=f'HTTP {status}')
        if self._cancel.is_set():
            return WeightsResult(CANCELLED)
        try:
            sidecar_status, _, sidecar = self._get(url + '.sha256', {}, self._timeout)
        except Exception as error:
            return WeightsResult(FAILED, reason=f'sidecar GET failed: {type(error).__name__}')
        if self._cancel.is_set():
            return WeightsResult(CANCELLED)
        if sidecar_status != 200:
            return WeightsResult(REJECTED, reason=f'sidecar HTTP {sidecar_status}')
        reason = self._check(body, sidecar)
        if reason:
            return WeightsResult(REJECTED, reason=reason)
        new_etag = _header(response_headers, 'ETag')
        try:
            self._write(body, sidecar, new_etag)
        except OSError as error:
            return WeightsResult(FAILED, reason=f'write failed: {type(error).__name__}')
        return WeightsResult(DOWNLOADED, new_etag)

    def _stored_etag(self) -> Optional[str]:
        if not os.path.isfile(self._path):                 # an ETag with no file to match would cause a 304 forever
            return None
        try:
            with open(self._path + '.etag', encoding='utf-8') as handle:
                return handle.read().strip() or None
        except OSError:
            return None

    @staticmethod
    def _check(body: bytes, sidecar: bytes) -> str:
        tokens = sidecar.decode('utf-8', 'replace').split()
        if not tokens or hashlib.sha256(body).hexdigest() != tokens[0].lower():
            return 'sha256 mismatch'
        try:
            document = json.loads(body.decode('utf-8'))
        except ValueError:
            return 'not JSON'
        if not isinstance(document, dict) or document.get('format') != FORMAT:
            return f'format is not {FORMAT}'
        return ''

    def _write(self, body: bytes, sidecar: bytes, etag: Optional[str]) -> None:
        directory = os.path.dirname(os.path.abspath(self._path))
        os.makedirs(directory, exist_ok=True)
        tmp_files = []
        try:
            for data in (body, sidecar):
                fd, tmp = tempfile.mkstemp(prefix='.policy.', suffix='.tmp', dir=directory)
                tmp_files.append(tmp)
                with os.fdopen(fd, 'wb') as handle:
                    handle.write(data)
                    handle.flush()
                    os.fsync(handle.fileno())
            if etag:                                       # the ETag file goes last, and its absence is safe
                fd, tmp = tempfile.mkstemp(prefix='.policy.', suffix='.tmp', dir=directory)
                tmp_files.append(tmp)
                with os.fdopen(fd, 'w', encoding='utf-8') as handle:
                    handle.write(etag)
                    handle.flush()
                    os.fsync(handle.fileno())
            os.replace(tmp_files[0], self._path)
            os.replace(tmp_files[1], self._path + '.sha256')
            if etag:
                os.replace(tmp_files[2], self._path + '.etag')
            else:
                try:
                    os.unlink(self._path + '.etag')        # a stale ETag would answer 304 for different content
                except FileNotFoundError:
                    pass
            tmp_files = []
        finally:
            for tmp in tmp_files:
                try:
                    os.unlink(tmp)
                except OSError:
                    pass
