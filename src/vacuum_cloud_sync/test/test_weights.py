"""009b-R06: download of the approved weights (If-None-Match, sha256 and format checks, atomic pair)."""
import hashlib
import http.server
import json
import os
import threading
import time

import pytest

from vacuum_cloud_sync.weights import (DOWNLOADED, FAILED, NOT_MODIFIED, REJECTED, CANCELLED, HttpError,
                                       WeightsFetcher, urllib_get)

URL = 'http://cloud.example/policies/approved/escape_policy.json'
BODY = json.dumps({'format': 'vacuum-escape-policy/1', 'w': [1, 2, 3]}).encode()
SHA = hashlib.sha256(BODY).hexdigest()


class FakeHttp:
    def __init__(self, routes):
        self.routes, self.calls = routes, []

    def __call__(self, url, headers, timeout):
        self.calls.append((url, dict(headers), timeout))
        value = self.routes[url]
        if isinstance(value, Exception):
            raise value
        return value


def ok(body=BODY, etag='"abc123"'):
    return (200, {'ETag': etag} if etag else {}, body)


def routes(weights=None, sidecar=None):
    return {URL: weights or ok(), URL + '.sha256': sidecar or (200, {}, f'{SHA}  escape_policy.json\n'.encode())}


def make(tmp_path, http, timeout=7.0, cancel=None):
    path = str(tmp_path / 'policy' / 'escape_policy.json')
    return WeightsFetcher(http, path, timeout, cancel=cancel), path


def test_009b_R06_200_writes_weights_sidecar_and_etag(tmp_path):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    result = fetcher.fetch(URL)
    assert result.status == DOWNLOADED and result.etag == '"abc123"'
    assert open(path, 'rb').read() == BODY
    assert open(path + '.sha256').read().split()[0] == SHA
    assert open(path + '.etag').read() == '"abc123"'
    assert sorted(os.listdir(os.path.dirname(path))) == ['escape_policy.json', 'escape_policy.json.etag',
                                                         'escape_policy.json.sha256']
    assert http.calls[0][1] == {} and http.calls[0][2] == 7.0          # no If-None-Match when nothing is stored


def test_009b_R06_next_get_sends_the_stored_etag_verbatim_and_304_changes_nothing(tmp_path):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    fetcher.fetch(URL)
    http.routes[URL] = (304, {}, b'')
    before = {n: os.stat(os.path.join(os.path.dirname(path), n)).st_mtime_ns for n in os.listdir(os.path.dirname(path))}
    result = fetcher.fetch(URL)
    assert result.status == NOT_MODIFIED
    assert http.calls[-1][0] == URL and http.calls[-1][1] == {'If-None-Match': '"abc123"'}
    after = {n: os.stat(os.path.join(os.path.dirname(path), n)).st_mtime_ns for n in os.listdir(os.path.dirname(path))}
    assert before == after
    assert all(call[0] != URL + '.sha256' or i == 1 for i, call in enumerate(http.calls))   # sidecar only on the 200


def test_009b_R06_a_stored_etag_without_a_policy_file_is_not_sent(tmp_path):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    os.makedirs(os.path.dirname(path))
    open(path + '.etag', 'w').write('"stale"')
    fetcher.fetch(URL)
    assert http.calls[0][1] == {}


def test_009b_R06_sha_mismatch_writes_nothing_and_keeps_the_etag(tmp_path):
    http = FakeHttp(routes(sidecar=(200, {}, b'0' * 64 + b'  x\n')))
    fetcher, path = make(tmp_path, http)
    result = fetcher.fetch(URL)
    assert result.status == REJECTED and 'sha256' in result.reason
    assert not os.path.exists(path) and not os.path.exists(path + '.sha256') and not os.path.exists(path + '.etag')


def test_009b_R06_rejected_download_keeps_the_previous_pair_and_etag(tmp_path):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    fetcher.fetch(URL)
    new = b'{"format": "vacuum-escape-policy/1", "w": [9]}'
    http.routes[URL] = ok(new, '"new"')
    http.routes[URL + '.sha256'] = (200, {}, b'f' * 64)
    assert fetcher.fetch(URL).status == REJECTED
    assert open(path, 'rb').read() == BODY and open(path + '.etag').read() == '"abc123"'
    assert os.listdir(os.path.dirname(path)).count('escape_policy.json.etag') == 1
    assert len(os.listdir(os.path.dirname(path))) == 3                  # no temporary file left


@pytest.mark.parametrize('body', [b'not json', b'[1, 2]', b'{"format": "other/1"}', b'{}', b'\xff\xfe'])
def test_009b_R06_bad_format_is_rejected_even_with_a_matching_sha(tmp_path, body):
    sha = hashlib.sha256(body).hexdigest()
    http = FakeHttp(routes(weights=ok(body), sidecar=(200, {}, sha.encode())))
    fetcher, path = make(tmp_path, http)
    assert fetcher.fetch(URL).status == REJECTED
    assert not os.path.exists(path)


def test_009b_R06_uppercase_sha_in_the_sidecar_is_accepted(tmp_path):
    http = FakeHttp(routes(sidecar=(200, {}, SHA.upper().encode())))
    fetcher, path = make(tmp_path, http)
    assert fetcher.fetch(URL).status == DOWNLOADED


@pytest.mark.parametrize('status', [403, 404, 500, 301])
def test_009b_R06_other_status_is_a_failure_and_writes_nothing(tmp_path, status):
    http = FakeHttp({URL: (status, {}, b'x')})
    fetcher, path = make(tmp_path, http)
    result = fetcher.fetch(URL)
    assert result.status == FAILED and str(status) in result.reason
    assert not os.path.exists(os.path.dirname(path)) or os.listdir(os.path.dirname(path)) == []


def test_009b_R06_missing_sidecar_is_a_rejection(tmp_path):
    http = FakeHttp(routes(sidecar=(404, {}, b'')))
    fetcher, path = make(tmp_path, http)
    assert fetcher.fetch(URL).status == REJECTED and not os.path.exists(path)


@pytest.mark.parametrize('error', [TimeoutError('slow'), OSError('refused'), HttpError('boom')])
def test_009b_R06_timeout_or_network_error_is_a_failure_keeping_the_stored_etag(tmp_path, error):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    fetcher.fetch(URL)
    http.routes[URL] = error
    result = fetcher.fetch(URL)
    assert result.status == FAILED
    assert open(path + '.etag').read() == '"abc123"' and open(path, 'rb').read() == BODY


def test_009b_R06_missing_etag_header_on_200_leaves_no_stale_etag(tmp_path):
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http)
    fetcher.fetch(URL)
    http.routes[URL] = ok(BODY.replace(b'1, 2, 3', b'4'), etag=None)
    http.routes[URL + '.sha256'] = (200, {}, hashlib.sha256(http.routes[URL][2]).hexdigest().encode())
    assert fetcher.fetch(URL).status == DOWNLOADED
    assert not os.path.exists(path + '.etag')            # an old etag would later answer 304 for other content


def test_009b_R06_rename_order_is_weights_then_sidecar_then_etag_after_fsync(tmp_path, monkeypatch):
    events = []
    real_replace, real_fsync = os.replace, os.fsync
    monkeypatch.setattr(os, 'replace', lambda a, b: (events.append(('replace', os.path.basename(b))), real_replace(a, b))[1])
    monkeypatch.setattr(os, 'fsync', lambda fd: (events.append(('fsync',)), real_fsync(fd))[1])
    fetcher, path = make(tmp_path, FakeHttp(routes()))
    fetcher.fetch(URL)
    names = [e[1] for e in events if e[0] == 'replace']
    assert names == ['escape_policy.json', 'escape_policy.json.sha256', 'escape_policy.json.etag']
    first_replace = next(i for i, e in enumerate(events) if e[0] == 'replace')
    assert sum(1 for e in events[:first_replace] if e[0] == 'fsync') >= 2     # both data files synced first


def test_009b_R06_cancel_before_the_call_makes_no_network_call(tmp_path):
    cancel = threading.Event()
    cancel.set()
    http = FakeHttp(routes())
    fetcher, path = make(tmp_path, http, cancel=cancel)
    assert fetcher.fetch(URL).status == CANCELLED and http.calls == []


def test_009b_R06_cancel_between_the_two_gets_writes_nothing(tmp_path):
    cancel = threading.Event()
    http = FakeHttp(routes())
    inner = http.__call__

    def get(url, headers, timeout):
        out = inner(url, headers, timeout)
        cancel.set()                      # the mode left CHARGED while the first GET was in flight
        return out
    fetcher, path = make(tmp_path, get, cancel=cancel)
    assert fetcher.fetch(URL).status == CANCELLED
    assert not os.path.exists(path)


def test_009b_R06_oversized_body_is_rejected_by_the_limit_of_the_default_getter():
    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'x' * 2000)

        def log_message(self, *args):
            pass
    server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with pytest.raises(HttpError):
            urllib_get(f'http://127.0.0.1:{server.server_port}/x', {}, 2.0, max_bytes=1000)
    finally:
        server.shutdown()
        server.server_close()


class Server:
    """A real stdlib HTTP server on localhost for the default getter (urllib): 200 with ETag, 304, slow."""

    def __init__(self, slow_s=0.0):
        outer = self
        self.requests = []
        self.slow_s = slow_s

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                outer.requests.append((self.path, self.headers.get('If-None-Match')))
                time.sleep(outer.slow_s)
                if self.path.endswith('.sha256'):
                    body, etag = (SHA + '  escape_policy.json\n').encode(), None
                else:
                    body, etag = BODY, '"srv1"'
                if etag and self.headers.get('If-None-Match') == etag:
                    self.send_response(304)
                    self.end_headers()
                    return
                self.send_response(200)
                if etag:
                    self.send_header('ETag', etag)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass
        self.httpd = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.url = f'http://127.0.0.1:{self.httpd.server_port}/policies/approved/escape_policy.json'

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()


def test_009b_R06_default_getter_200_then_304_over_real_http(tmp_path):
    server = Server()
    try:
        fetcher, path = make(tmp_path, urllib_get)
        assert fetcher.fetch(server.url).status == DOWNLOADED
        assert fetcher.fetch(server.url).status == NOT_MODIFIED
        assert server.requests[0] == ('/policies/approved/escape_policy.json', None)
        assert ('/policies/approved/escape_policy.json', '"srv1"') in server.requests
    finally:
        server.close()


def test_009b_R06_default_getter_times_out_on_a_slow_server(tmp_path):
    server = Server(slow_s=1.5)
    try:
        fetcher, path = make(tmp_path, urllib_get, timeout=0.3)
        t0 = time.monotonic()
        assert fetcher.fetch(server.url).status == FAILED
        assert time.monotonic() - t0 < 1.2
    finally:
        server.close()


def test_009b_R06_default_getter_connection_refused_is_a_failure(tmp_path):
    fetcher, path = make(tmp_path, urllib_get, timeout=1.0)
    assert fetcher.fetch('http://127.0.0.1:9/x').status == FAILED
