"""Tests of the approval dashboard (009b-R16) with a fake store and table. Run: pytest deploy/cloud/approval"""
import base64
import hashlib
import html
import http.client
import http.server
import io
import json
import logging
import re
import threading
import urllib.parse

import pytest

import app
import approval_core as core
import web

NOW = "2026-11-30T12:00:00Z"
log = logging.getLogger("approval-test")


class FakeStore:
    def __init__(self):
        self.objects, self.writes, self.fail_put, self.too_large = {}, [], None, set()

    def list_run_ids(self):
        return sorted({k.split("/")[1] for k in self.objects if k.startswith("candidates/")})

    def get(self, key):
        if key in self.too_large:
            raise core.ObjectTooLarge(f"{key} is too large")
        return self.objects.get(key)

    def put(self, key, data):
        if key == self.fail_put:
            raise OSError("store down")
        self.writes.append(("put", key))
        self.objects[key] = data

    def delete(self, key):
        self.writes.append(("delete", key))
        self.objects.pop(key, None)


class FakeTable:
    def __init__(self):
        self.items, self.fail = [], False

    def put_item(self, item):
        if self.fail:
            raise OSError("table down")
        self.items.append(item)


def add(store, run_id, passed=True, weights=None, eval_bytes=None, sidecar=None):
    weights = weights or json.dumps({"format": "vacuum-escape-policy/1", "run": run_id}).encode()
    base = f"candidates/{run_id}/"
    store.objects[base + "escape_policy.json"] = weights
    store.objects[base + "escape_policy.json.sha256"] = sidecar or f"{hashlib.sha256(weights).hexdigest()}  escape_policy.json\n".encode()
    if eval_bytes is None:
        eval_bytes = json.dumps({"pass": passed, "sha256": hashlib.sha256(weights).hexdigest(), "policy": {"success_rate": 0.61}, "script": {"success_rate": 0.8}}).encode()
    store.objects[base + "eval.json"] = eval_bytes
    return weights


@pytest.fixture
def world():
    return FakeStore(), FakeTable()


def approve(store, table, run_id):
    return core.approve(store, table, core.load_candidate(store, run_id), "owner", NOW, log)


def override(store, table, run_id, reason="demo for the course"):
    return core.approve_override(store, table, core.load_candidate(store, run_id), "owner", reason, NOW, log)


# ---------------------------------------------------------------- guard and copy

def test_r16_passing_candidate_is_copied_and_recorded(world):
    store, table = world
    weights = add(store, "run1")
    approve(store, table, "run1")
    assert store.objects["approved/escape_policy.json"] == weights
    assert store.objects["approved/escape_policy.json.sha256"] == store.objects["candidates/run1/escape_policy.json.sha256"]
    assert store.writes == [("put", "approved/escape_policy.json.sha256"), ("put", "approved/escape_policy.json"),
                            ("delete", "approved/escape_policy.json.override.json")]
    (item,) = table.items
    assert (item["run_id"], item["approver"], item["time"], item["sha256"], item["override"]) == (
        "run1", "owner", NOW, hashlib.sha256(weights).hexdigest(), False)


def test_r16_failing_candidate_is_refused_on_the_normal_path(world):
    store, table = world
    add(store, "run1", passed=False)
    with pytest.raises(core.ApprovalError):
        approve(store, table, "run1")
    assert store.writes == [] and table.items == []


@pytest.mark.parametrize("eval_bytes", [b'{"pass": "true"}', b'{"pass": 1}', b'{"pass": null}', b"{}", b"[true]", b"not json"])
def test_r16_only_a_boolean_pass_counts_on_either_path(world, eval_bytes):
    store, table = world
    add(store, "run1", eval_bytes=eval_bytes)
    assert core.load_candidate(store, "run1").problem   # listed as not approvable, not as "below the criterion"
    for path in (approve, override):
        with pytest.raises(core.ApprovalError):
            path(store, table, "run1")
    assert store.writes == [] and table.items == []


def test_r16_unevaluated_or_broken_pair_cannot_be_approved(world):
    store, table = world
    add(store, "noeval", passed=False)
    del store.objects["candidates/noeval/eval.json"]
    add(store, "badsha", passed=False, sidecar=b"0" * 64)
    add(store, "badformat", passed=False, weights=b'{"format": "other"}')
    add(store, "nosidecar", passed=False)
    del store.objects["candidates/nosidecar/escape_policy.json.sha256"]
    for run_id in ("noeval", "badsha", "badformat", "nosidecar"):
        assert core.load_candidate(store, run_id).problem
        for path in (approve, override):
            with pytest.raises(core.ApprovalError):
                path(store, table, run_id)
    assert store.writes == [] and table.items == []


@pytest.mark.parametrize("run_id", ["", "..", "../approved", "a/b", ".hidden", "x" * 200, "run1\n"])
def test_r16_run_id_cannot_leave_the_candidates_prefix(world, run_id):
    with pytest.raises(core.ApprovalError):
        core.load_candidate(world[0], run_id)


# ---------------------------------------------------------------- override

def test_r16_override_records_who_when_reason_numbers_and_warns(world, caplog):
    store, table = world
    weights = add(store, "run1", passed=False)
    with caplog.at_level(logging.INFO):
        override(store, table, "run1", "  RL is go  ")
    record = json.loads(store.objects["approved/escape_policy.json.override.json"])
    assert record == {"override": True, "run_id": "run1", "sha256": hashlib.sha256(weights).hexdigest(), "approver": "owner",
                      "time": NOW, "reason": "RL is go",
                      "eval": {"pass": False, "sha256": hashlib.sha256(weights).hexdigest(), "policy": {"success_rate": 0.61}, "script": {"success_rate": 0.8}}}
    assert store.objects["approved/escape_policy.json"] == weights
    assert [r for r in caplog.records if r.levelno == logging.WARNING and "OVERRIDE" in r.getMessage()]
    (item,) = table.items
    assert item["override"] is True and item["reason"] == "RL is go" and json.loads(item["eval_json"])["pass"] is False


@pytest.mark.parametrize("reason", ["", "   \n", None, "x" * 501])
def test_r16_override_needs_a_reason(world, reason):
    store, table = world
    add(store, "run1", passed=False)
    with pytest.raises(core.ApprovalError):
        override(store, table, "run1", reason)
    assert store.writes == [] and table.items == []


def test_r16_override_is_not_for_passing_candidates(world):
    store, table = world
    add(store, "run1", passed=True)
    with pytest.raises(core.ApprovalError):
        override(store, table, "run1")
    assert store.writes == []


@pytest.mark.parametrize("failing_key", ["approved/escape_policy.json.override.json", "approved/escape_policy.json"])
def test_r16_override_is_never_silent_when_the_store_fails(world, caplog, failing_key):
    store, table = world
    add(store, "run1", passed=False)
    store.fail_put = failing_key
    with pytest.raises(OSError):
        override(store, table, "run1")
    assert "OVERRIDE" in caplog.text
    assert "approved/escape_policy.json" not in store.objects   # no weights without the record having been written first


def test_r16_normal_approval_removes_the_previous_override_record(world):
    store, table = world
    add(store, "bad", passed=False)
    add(store, "good", passed=True)
    override(store, table, "bad")
    approve(store, table, "good")
    assert "approved/escape_policy.json.override.json" not in store.objects


def test_r16_non_finite_numbers_stay_strict_json(world):
    store, table = world
    add(store, "run1", eval_bytes=b'{"pass": false, "time_median_s": NaN, "p90": [Infinity]}')
    override(store, table, "run1")
    record = store.objects["approved/escape_policy.json.override.json"].decode()
    assert json.loads(record)["eval"] == {"pass": False, "time_median_s": None, "p90": [None]}
    assert "NaN" not in record + table.items[0]["eval_json"]


@pytest.mark.parametrize("failing", ["weights", "table"])
def test_r16_normal_approval_is_traced_before_anything_can_fail(world, caplog, failing):
    store, table = world
    weights = add(store, "run1")
    if failing == "weights":
        store.fail_put = "approved/escape_policy.json"
    else:
        table.fail = True
    with caplog.at_level(logging.INFO), pytest.raises(OSError):
        approve(store, table, "run1")
    messages = [r.getMessage() for r in caplog.records]
    assert f"approving run_id=run1 sha256={hashlib.sha256(weights).hexdigest()} approver=owner" in messages
    assert not [m for m in messages if m.startswith("approved ")]


BAD_EVALS = {
    "deep": b'{"pass": true, "x": ' + b"[" * 900 + b"]" * 900 + b"}",
    "deeper_than_the_parser": b'{"pass": true, "x": ' + b"[" * 100000 + b"]" * 100000 + b"}",
    "oversized": b'{"pass": true, "x": "' + b"a" * core.MAX_EVAL_BYTES + b'"}',
    "surrogate": b'{"pass": true, "x": "\\ud800"}',
}


@pytest.mark.parametrize("name", [*BAD_EVALS, "unreadably_large"])
def test_r16_a_bad_eval_disqualifies_only_its_candidate(world, name):
    store, table = world
    add(store, "good")
    add(store, "zbad", eval_bytes=BAD_EVALS.get(name))
    if name == "unreadably_large":
        store.too_large.add("candidates/zbad/eval.json")
    response = dashboard(store, table).handle("GET", "/", AUTH)
    response.body.encode("utf-8")   # what the server does with it
    assert response.status == 200 and 'action="/approve"' in response.body
    assert response.body.count("Cannot be approved") == 1 and core.load_candidate(store, "zbad").problem
    with pytest.raises(core.ApprovalError):
        approve(store, table, "zbad")


def test_r16_failure_to_record_a_normal_approval_is_not_reported_as_success(world):
    store, table = world
    add(store, "run1")
    dash = dashboard(store, table)
    token = form_token(dash.handle("GET", "/", AUTH).body)
    table.fail = True
    assert post(dash, "/approve", run_id="run1", token=token).status == 502


def test_r16_override_page_warns_that_the_record_is_public(world):
    store, table = world
    add(store, "bad", passed=False)
    page = dashboard(store, table).handle("GET", "/override?run_id=bad", AUTH).body
    assert "approver name and the reason are publicly readable" in page


# ---------------------------------------------------------------- web: auth, forms, pages

AUTH = "Basic " + base64.b64encode(b"owner:s3cret").decode()


def dashboard(store, table):
    return web.Dashboard(store, table, "owner", "s3cret", lambda: NOW, log)


def form_token(page: str) -> str:
    return re.search(r'name="token" value="([0-9a-f]{64})"', page).group(1)


def post(dash, path, **form):
    return dash.handle("POST", path, AUTH, urllib.parse.urlencode(form).encode())


@pytest.mark.parametrize("header", [None, "", "Basic", "Basic !!!", "Bearer x", "Basic " + base64.b64encode(b"owner").decode(),
                                    "Basic " + base64.b64encode(b"owner:wrong").decode(),
                                    "Basic " + base64.b64encode(b"other:s3cret").decode()])
def test_r16_every_request_needs_basic_auth(world, header):
    store, table = world
    add(store, "run1")
    for method, target in (("GET", "/"), ("GET", "/override?run_id=run1"), ("POST", "/approve"), ("POST", "/override")):
        response = dashboard(store, table).handle(method, target, header, b"run_id=run1")
        assert response.status == 401 and "WWW-Authenticate" in response.headers and "run1" not in response.body
    assert store.writes == []


def test_r16_empty_credentials_are_refused_at_start(world):
    for user, password in (("", "x"), ("x", "")):
        with pytest.raises(ValueError):
            web.Dashboard(*world, user, password, lambda: NOW, log)


def test_r16_list_offers_approve_only_to_passing_candidates(world):
    store, table = world
    add(store, "good", passed=True)
    add(store, "bad", passed=False)
    body = dashboard(store, table).handle("GET", "/", AUTH).body
    sections = {m.group(1): m.group(0) for m in re.finditer(r"<section><h2>(\w+)</h2>.*?</section>", body, re.S)}
    assert "<button" in sections["good"] and 'action="/approve"' in sections["good"]
    assert "<button" not in sections["bad"] and "/override?run_id=bad" in sections["bad"]
    assert "success_rate" in sections["bad"]


def test_r16_bucket_content_is_escaped(world):
    store, table = world
    add(store, "run1", eval_bytes=json.dumps({"pass": True, "note": "<script>x</script>"}).encode())
    body = dashboard(store, table).handle("GET", "/", AUTH).body
    assert "<script>" not in body and html.escape("<script>x</script>") in body


def test_r16_approve_through_the_form(world):
    store, table = world
    weights = add(store, "run1")
    dash = dashboard(store, table)
    token = form_token(dash.handle("GET", "/", AUTH).body)
    assert post(dash, "/approve", run_id="run1", token=token).status == 200
    assert store.objects["approved/escape_policy.json"] == weights and table.items[0]["approver"] == "owner"


def test_r16_forged_or_stale_form_is_refused(world):
    store, table = world
    add(store, "run1")
    dash = dashboard(store, table)
    token = form_token(dash.handle("GET", "/", AUTH).body)
    for bad in ("", "0" * 64, "é"):
        assert post(dash, "/approve", run_id="run1", token=bad).status == 409
    add(store, "run1", weights=b'{"format": "vacuum-escape-policy/1", "changed": true}')   # replaced after the page was shown
    assert post(dash, "/approve", run_id="run1", token=token).status == 409
    assert store.writes == [] and table.items == []


def test_r16_override_form_defaults_to_cancel(world):
    store, table = world
    add(store, "bad", passed=False)
    dash = dashboard(store, table)
    page = dash.handle("GET", "/override?run_id=bad", AUTH).body
    buttons = re.findall(r"<button[^>]*>", page)
    assert 'value="cancel"' in buttons[0] and 'value="override"' in buttons[1]   # Enter submits the first button
    assert "<textarea" in page and "required" in page and "success_rate" in page
    for form in ({"action": "cancel"}, {}):
        response = post(dash, "/override", run_id="bad", token=form_token(page), reason="x", **form)
        assert response.status == 303
    assert store.writes == [] and table.items == []


def test_r16_override_through_the_confirmation(world):
    store, table = world
    add(store, "bad", passed=False)
    dash = dashboard(store, table)
    token = form_token(dash.handle("GET", "/override?run_id=bad", AUTH).body)
    assert post(dash, "/override", run_id="bad", token=token, action="override", reason=" ").status == 409
    assert post(dash, "/approve", run_id="bad", token=token).status == 409   # an override token does not approve
    assert store.writes == []
    assert post(dash, "/override", run_id="bad", token=token, action="override", reason="because").status == 200
    assert json.loads(store.objects["approved/escape_policy.json.override.json"])["reason"] == "because"


def test_r16_a_direct_approve_of_a_failing_candidate_is_refused_by_the_server(world):
    store, table = world
    add(store, "bad", passed=False)
    dash = dashboard(store, table)
    valid = dash.token("approve", core.load_candidate(store, "bad"))   # even with a token for this content
    assert post(dash, "/approve", run_id="bad", token=valid).status == 409
    assert store.writes == []


def test_r16_storage_failure_is_not_reported_as_success(world):
    store, table = world
    add(store, "run1")
    dash = dashboard(store, table)
    token = form_token(dash.handle("GET", "/", AUTH).body)
    store.fail_put = "approved/escape_policy.json"
    assert post(dash, "/approve", run_id="run1", token=token).status == 502
    assert table.items == []


def test_r16_over_http(world):
    store, table = world
    add(store, "run1")
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(dashboard(store, table)))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def call(headers):
        c = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=5)
        c.request("GET", "/", headers=headers)
        r = c.getresponse()
        out = (r.status, dict(r.headers), r.read().decode())
        c.close()
        return out

    try:
        assert call({})[0] == 401
        status, headers, body = call({"Authorization": AUTH})
        assert status == 200 and "run1" in body
        assert headers["Cache-Control"] == "no-store" and "frame-ancestors 'none'" in headers["Content-Security-Policy"]
        assert call({"Authorization": AUTH, "Content-Length": str(web.MAX_BODY_BYTES + 1)})[0] == 413
    finally:
        server.shutdown()
        server.server_close()


# ---------------------------------------------------------------- boto3 adapters (fake client)

class _NoSuchKey(Exception):
    pass


class _InUse(Exception):
    pass


class FakeBoto:
    class exceptions:
        NoSuchKey = _NoSuchKey
        ResourceInUseException = _InUse

    def __init__(self):
        self.calls = []

    def get_paginator(self, _name):
        return self

    def paginate(self, **kw):
        self.calls.append(("list", kw))
        return [{"CommonPrefixes": [{"Prefix": "candidates/run1/"}]}, {}, {"CommonPrefixes": [{"Prefix": "candidates/run2/"}]}]

    def get_object(self, **kw):
        if kw["Key"] == "huge":
            return {"Body": io.BytesIO(b"x" * (app.MAX_OBJECT_BYTES + 1))}
        raise _NoSuchKey()

    def create_table(self, **kw):
        raise _InUse()

    def put_item(self, **kw):
        self.calls.append(("put_item", kw))


def test_r16_s3_adapter_lists_run_ids_and_maps_a_missing_object_to_none():
    s3 = app.S3Policies(FakeBoto())
    assert s3.list_run_ids() == ["run1", "run2"]
    assert s3.get("candidates/run1/eval.json") is None
    with pytest.raises(core.ObjectTooLarge):
        s3.get("huge")


def test_r16_approvals_item_is_typed_for_dynamodb_even_when_the_table_exists():
    client = FakeBoto()
    app.ApprovalsTable(client).put_item({"run_id": "r", "approver": "owner", "time": NOW, "sha256": "ab", "override": False,
                                         "reason": ""})
    ((_, call),) = client.calls
    assert call["TableName"] == "approvals"
    assert call["Item"] == {"run_id": {"S": "r"}, "approver": {"S": "owner"}, "time": {"S": NOW}, "sha256": {"S": "ab"},
                            "override": {"BOOL": False}}


# ---------------------------------------------------------------- hardening: eval.json sha256 and single-use tokens

def eval_with(sha, passed=True):
    return json.dumps({"pass": passed, "sha256": sha, "policy": {"success_rate": 0.61}}).encode()


def test_r16_approval_refuses_an_eval_made_for_other_weights(world):
    store, table = world
    add(store, "run1", eval_bytes=eval_with("ab" * 32))
    with pytest.raises(core.ApprovalError, match="differs"):
        approve(store, table, "run1")
    assert store.writes == [] and table.items == []


def test_r16_approval_accepts_a_matching_eval_sha256(world):
    store, table = world
    add(store, "run1")
    approve(store, table, "run1")
    assert len(table.items) == 1


@pytest.mark.parametrize("passed", [True, False])
def test_r16_an_eval_without_sha256_is_not_bound_to_the_weights(world, passed):
    store, table = world
    add(store, "run1", eval_bytes=json.dumps({"pass": passed}).encode())
    cand = core.load_candidate(store, "run1")
    assert not cand.passed and cand.overridable
    with pytest.raises(core.ApprovalError, match="no sha256"):
        approve(store, table, "run1")
    assert store.writes == []
    override(store, table, "run1", "hand-written evaluation")
    record = json.loads(store.objects["approved/escape_policy.json.override.json"])
    assert record["sha256_mismatch"] == {"eval": "", "weights": cand.sha256, "note": "no sha256 in eval.json"}
    assert table.items[0]["sha256_mismatch"] == "no sha256 in eval.json"


def test_r16_a_retry_after_a_failure_in_the_middle_of_an_override_is_consistent(world):
    store, table = world
    weights = add(store, "run1", passed=False)
    store.fail_put = "approved/escape_policy.json"
    with pytest.raises(OSError):
        override(store, table, "run1")
    store.fail_put = None
    override(store, table, "run1")
    record = json.loads(store.objects["approved/escape_policy.json.override.json"])
    assert store.objects["approved/escape_policy.json"] == weights and record["sha256"] == hashlib.sha256(weights).hexdigest()
    assert len(table.items) == 1


def test_r16_a_token_expires_and_the_used_nonces_do_not_grow_forever(world):
    store, table = world
    add(store, "run1")
    clock = [1000.0]
    dash = web.Dashboard(store, table, "owner", "s3cret", lambda: NOW, log, clock=lambda: clock[0])
    old = form_token(dash.handle("GET", "/", AUTH).body)
    clock[0] += web.TOKEN_TTL_S + 1
    assert post(dash, "/approve", run_id="run1", token=old).status == 409
    token = form_token(dash.handle("GET", "/", AUTH).body)
    assert post(dash, "/approve", run_id="run1", token=token).status == 200
    assert len(dash._used) == 1
    clock[0] += web.TOKEN_TTL_S + 1
    post(dash, "/approve", run_id="run1", token="0" * 64)   # any request prunes what can no longer be replayed
    assert dash._used == {}


@pytest.mark.parametrize("sha", ["0" * 64, "", "xyz", "ab" * 31, 12, None, ["ab" * 32]])
@pytest.mark.parametrize("passed", [True, False])
def test_r16_a_zeroed_or_malformed_eval_sha256_is_never_approvable(world, sha, passed):
    store, table = world
    add(store, "run1", eval_bytes=eval_with(sha, passed))
    cand = core.load_candidate(store, "run1")
    assert "sha256" in cand.problem
    with pytest.raises(core.ApprovalError):
        approve(store, table, "run1")
    with pytest.raises(core.ApprovalError):
        override(store, table, "run1")
    assert store.writes == [] and table.items == []


def test_r16_override_of_a_hash_mismatch_is_recorded_with_the_mismatch(world, caplog):
    store, table = world
    weights = add(store, "run1", eval_bytes=eval_with("ab" * 32, passed=True))
    with caplog.at_level(logging.INFO):
        override(store, table, "run1", "same model, re-exported")
    record = json.loads(store.objects["approved/escape_policy.json.override.json"])
    assert record["sha256"] == hashlib.sha256(weights).hexdigest()
    assert record["sha256_mismatch"] == {"eval": "ab" * 32, "weights": hashlib.sha256(weights).hexdigest()}
    assert table.items[0]["sha256_mismatch"] == "ab" * 32
    assert [r for r in caplog.records if r.levelno == logging.WARNING and "mismatch" in r.getMessage()]


def test_r16_override_of_a_failing_candidate_with_matching_sha_has_no_mismatch(world):
    store, table = world
    weights = add(store, "run1", passed=False)
    override(store, table, "run1")
    assert "sha256_mismatch" not in json.loads(store.objects["approved/escape_policy.json.override.json"])
    assert weights


def form_nonce_free_token(dash, path):
    return form_token(dash.handle("GET", path, AUTH).body)


def test_r16_replaying_an_approval_post_fails(world):
    store, table = world
    add(store, "run1")
    dash = dashboard(store, table)
    token = form_nonce_free_token(dash, "/")
    assert post(dash, "/approve", run_id="run1", token=token).status == 200
    writes = list(store.writes)
    assert post(dash, "/approve", run_id="run1", token=token).status == 409
    assert store.writes == writes and len(table.items) == 1
    # a fresh page gives a fresh token, so the owner can approve the same candidate again
    assert post(dash, "/approve", run_id="run1", token=form_nonce_free_token(dash, "/")).status == 200


def test_r16_replaying_an_override_post_fails(world):
    store, table = world
    add(store, "bad", passed=False)
    dash = dashboard(store, table)
    token = form_nonce_free_token(dash, "/override?run_id=bad")
    assert post(dash, "/override", run_id="bad", token=token, action="override", reason="r").status == 200
    assert post(dash, "/override", run_id="bad", token=token, action="override", reason="r").status == 409
    assert len(table.items) == 1


def test_r16_two_pages_get_different_tokens_and_a_failed_post_can_be_retried(world):
    store, table = world
    add(store, "run1")
    dash = dashboard(store, table)
    assert form_nonce_free_token(dash, "/") != form_nonce_free_token(dash, "/")
    token = form_nonce_free_token(dash, "/")
    store.fail_put = "approved/escape_policy.json"
    assert post(dash, "/approve", run_id="run1", token=token).status == 502
    store.fail_put = None
    assert post(dash, "/approve", run_id="run1", token=token).status == 200   # nothing was approved before: same form works


def test_r16_pages_are_styled_inline_without_external_assets(world):
    store, table = world
    add(store, "good", passed=True)
    add(store, "bad", passed=False)
    dash = dashboard(store, table)
    pages_html = [dash.handle("GET", "/", AUTH).body, dash.handle("GET", "/override?run_id=bad", AUTH).body,
                  dash.handle("GET", "/nope", AUTH).body]
    for body in pages_html:
        assert "<style>" in body and "prefers-color-scheme:dark" in body
        assert not re.search(r"https?://|//cdn|<script|<link|@import|url\(", body)


def test_r16_listing_shows_the_evaluation_table_and_keeps_the_raw_json_collapsed(world):
    store, table = world
    doc = {"pass": False, "sha256": "ab" * 32, "reasons": ["<b>x</b>"], "episodes_per_trap": 3, "parity": {"ok": True},
           "heldout_traps": {"ids": ["t1", "t2"]},
           "strategies": {"policy": {"success_rate": 0.5, "free_after_rate": 0.25},
                          "script_primary": {"success_rate": 0.75, "free_after_rate": float("nan")}}}
    add(store, "bad", passed=False, eval_bytes=json.dumps(doc).encode())
    dash = dashboard(store, table)
    body = dash.handle("GET", "/override?run_id=bad", AUTH).body
    assert "<table>" in body and "50.0%" in body and "75.0%" in body and "25.0%" in body and "n/a" in body
    assert "008-R23" in body and "status rejected" in body and "<details><summary>Raw eval.json</summary><pre>" in body
    assert "<b>x</b>" not in body and "&lt;b&gt;x&lt;/b&gt;" in body


def test_r16_huge_numbers_show_as_na_and_do_not_break_the_listing(world):
    import pages
    assert pages._num(10 ** 400) == "n/a" and pages._num(10 ** 400, True) == "n/a"
    assert pages._num(1e308, True) == "n/a" and pages._num(float("inf")) == "n/a" and pages._num(True) == "n/a"
    assert pages._num(0.5, True) == "50.0%"
    store, table = world
    doc = {"pass": True, "episodes_per_trap": 10 ** 400, "heldout_traps": {"ids": []},
           "strategies": {"policy": {"success_rate": 1e308, "free_after_rate": 10 ** 400}, "script_primary": {"success_rate": 1}}}
    weights = add(store, "good", passed=True)
    doc["sha256"] = hashlib.sha256(weights).hexdigest()
    store.objects["candidates/good/eval.json"] = json.dumps(doc).encode()
    store.objects["candidates/ok/escape_policy.json"] = b"{}"
    response = dashboard(store, table).handle("GET", "/", AUTH)
    assert response.status == 200 and "inf" not in response.body.replace("info", "") and "n/a" in response.body
