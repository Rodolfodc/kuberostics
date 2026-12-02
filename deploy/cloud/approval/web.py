"""Request handling of the approval dashboard (009b-R16) without sockets: (method, target, authorization, body) -> Response.

Every request needs HTTP basic auth. The browser repeats those credentials on cross-site posts, so each form also carries
a token: an HMAC (per-process key) over the action, the run id and the digests of the weights and of eval.json. A forged
form has no valid token, and a candidate that changed after the page was shown is refused. A token starts with a random
nonce (16 hex digits plus 8 of expiry time) that the HMAC covers, and it is single use: once an approval with it succeeded, the same POST is
refused; it also expires after TOKEN_TTL_S. The used nonces live in memory and are pruned on expiry; the key is per process,
so a restart invalidates every token anyway and the dashboard must run as a single replica.
"""
import base64
import binascii
import hashlib
import hmac
import secrets
import threading
import time
import urllib.parse
from dataclasses import dataclass, field

import approval_core as core
import pages

MAX_BODY_BYTES = 16 * 1024
TOKEN_TTL_S = 15 * 60


@dataclass
class Response:
    status: int
    body: str = ""
    headers: dict = field(default_factory=dict)


def parse_basic(header: str | None):
    """(user, password) of an Authorization header, or None when it is missing or malformed."""
    scheme, _, encoded = (header or "").partition(" ")
    if scheme.lower() != "basic":
        return None
    try:
        user, sep, password = base64.b64decode(encoded.strip(), validate=True).decode("utf-8").partition(":")
    except (binascii.Error, ValueError):
        return None
    return (user, password) if sep else None


class Dashboard:
    def __init__(self, store, table, user: str, password: str, now_fn, log, key: bytes | None = None, clock=time.time):
        if not user or not password:
            raise ValueError("the approval dashboard needs a user and a password")
        self.store, self.table, self.now_fn, self.log = store, table, now_fn, log
        self._user, self._password = user.encode("utf-8"), password.encode("utf-8")
        self._key = key or secrets.token_bytes(32)
        self._clock = clock
        self._used = {}                 # nonce -> expiry of the token that already approved something
        self._lock = threading.Lock()   # two approvals must not interleave the weights and the sidecar

    def _authenticated(self, header: str | None):
        pair = parse_basic(header)
        if pair is None:
            return None
        user_ok = hmac.compare_digest(pair[0].encode("utf-8"), self._user)
        password_ok = hmac.compare_digest(pair[1].encode("utf-8"), self._password)
        return pair[0] if user_ok and password_ok else None

    def _mac(self, nonce: str, action: str, cand: core.Candidate) -> str:
        """`nonce` is the 24 leading hex digits of a token: 16 of random and 8 of expiry time."""
        message = "\n".join((nonce, action, cand.run_id, cand.sha256, cand.eval_sha256)).encode("utf-8")
        return hmac.new(self._key, message, hashlib.sha256).hexdigest()[:40]

    def token(self, action: str, cand: core.Candidate) -> str:
        """64 hex digits: fresh random, expiry (epoch seconds), then 40 of the HMAC over both and the content."""
        nonce = secrets.token_hex(8) + "%08x" % int(self._clock() + TOKEN_TTL_S)
        return nonce + self._mac(nonce, action, cand)

    def handle(self, method: str, target: str, authorization: str | None, body: bytes = b"") -> Response:
        user = self._authenticated(authorization)
        if user is None:
            self.log.warning("unauthorized %s request", method)
            return Response(401, pages.page("Unauthorized", ""), {"WWW-Authenticate": 'Basic realm="approval", charset="UTF-8"'})
        url = urllib.parse.urlsplit(target)
        route = {("GET", "/"): self._list, ("GET", "/override"): self._confirm,
                 ("POST", "/approve"): self._approve, ("POST", "/override"): self._override}.get((method, url.path))
        if route is None:
            return Response(404, pages.message_page("Not found", "no such page"))
        raw = url.query if method == "GET" else body.decode("utf-8", errors="replace")
        form = dict(urllib.parse.parse_qsl(raw))
        try:
            return route(form, user)
        except core.ApprovalError as exc:
            self.log.warning("approval refused run_id=%r user=%s: %s", form.get("run_id"), user, exc)
            return Response(409, pages.message_page("Refused", str(exc)))
        except Exception:   # store or table failure: say so, never report success
            self.log.exception("request failed: %s %s", method, url.path)
            return Response(502, pages.message_page("Failed", "storage error: the approval may be incomplete, "
                                                    "check the log and approve again"))

    def _list(self, _form, _user) -> Response:
        candidates = core.list_candidates(self.store)
        self.log.info("listed %d candidates", len(candidates))
        return Response(200, pages.listing(candidates, lambda c: self.token("approve", c)))

    def _confirm(self, form, _user) -> Response:
        cand = core.load_candidate(self.store, form.get("run_id", ""))
        if not cand.overridable:
            raise core.ApprovalError(cand.problem or "the candidate passed: there is nothing to override")
        return Response(200, pages.override_form(cand, self.token("override", cand)))

    def _checked(self, action: str, form: dict) -> tuple:
        """The candidate as it is now and the nonce of its token, only if this process issued the form for exactly this
        content, not more than TOKEN_TTL_S ago and not used before."""
        cand = core.load_candidate(self.store, form.get("run_id", ""))
        token = form.get("token", "")
        nonce = token[:24]
        now = self._clock()
        self._used = {n: exp for n, exp in self._used.items() if exp >= now}   # an expired token cannot be replayed anyway
        valid = len(token) == 64 and hmac.compare_digest(token[24:].encode("utf-8"), self._mac(nonce, action, cand).encode("ascii"))
        expiry = int(nonce[16:], 16) if valid else 0
        if not valid or expiry < now or nonce in self._used:
            raise core.ApprovalError("the form is stale, already used or not from this dashboard: reload the candidates")
        return cand, nonce

    def _approve(self, form, user) -> Response:
        with self._lock:
            cand, nonce = self._checked("approve", form)
            core.approve(self.store, self.table, cand, user, self.now_fn(), self.log)
            self._used[nonce] = int(nonce[16:], 16)
        return Response(200, pages.message_page("Approved", f"{cand.run_id} is the approved policy."))

    def _override(self, form, user) -> Response:
        if form.get("action") != "override":   # Cancel, the default button, or anything else
            self.log.info("override cancelled run_id=%r user=%s", form.get("run_id"), user)
            return Response(303, "", {"Location": "/"})
        with self._lock:
            cand, nonce = self._checked("override", form)
            core.approve_override(self.store, self.table, cand, user, form.get("reason", ""), self.now_fn(), self.log)
            self._used[nonce] = int(nonce[16:], 16)
        return Response(200, pages.message_page("Approved by override", f"{cand.run_id} was approved although it is below "
                                                "the criterion. The override is recorded."))
