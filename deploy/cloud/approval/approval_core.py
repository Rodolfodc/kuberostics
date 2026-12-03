"""Pure guard and copy logic of the approval dashboard (009b-R16): no HTTP, no boto3, no clock, no logging setup.

Collaborators, all injected:
  store.list_run_ids() -> list[str]            candidates under candidates/ of the policies bucket
  store.get(key) -> bytes | None               None when the object does not exist; ObjectTooLarge above its size cap
  store.put(key, data: bytes) / store.delete(key)
  table.put_item(item: dict)                   DynamoDB table `approvals`
  log                                          a logging.Logger (or anything with info/warning/error)

Two ways to approve, never mixed: approve() takes only a candidate with `"pass": true`; approve_override() takes only a
candidate whose eval.json says `"pass": false`, needs a reason, writes OVERRIDE_RECORD_KEY next to the approved object
and logs a WARN. A candidate without a readable eval.json cannot be approved either way: there is nothing to record.
"""
import hashlib
import json
import math
import re
from dataclasses import dataclass

CANDIDATES = "candidates/"
WEIGHTS_NAME = "escape_policy.json"
APPROVED_KEY = "approved/" + WEIGHTS_NAME
APPROVED_SHA_KEY = APPROVED_KEY + ".sha256"
OVERRIDE_RECORD_KEY = APPROVED_KEY + ".override.json"   # readable anonymously, like the rest of approved/ (009b-R17)
WEIGHTS_FORMAT = "vacuum-escape-policy/1"
MAX_REASON_CHARS = 500
MAX_EVAL_BYTES = 256 * 1024
MAX_EVAL_DEPTH = 32
NO_EVAL_SHA = "no sha256 in eval.json"
_SHA256 = re.compile(r"[0-9a-f]{64}")
_RUN_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}")


class ApprovalError(Exception):
    """A refused approval. The message is shown to the approver."""


class ObjectTooLarge(ApprovalError):
    """An object the store refuses to read: it disqualifies its candidate only."""


@dataclass(frozen=True)
class Candidate:
    run_id: str
    weights: bytes = b""
    sidecar: bytes = b""
    sha256: str = ""
    eval_doc: dict | None = None
    eval_sha256: str = ""
    problem: str = ""        # why it cannot be approved at all; empty when the pair and eval.json are sound

    @property
    def claimed_sha256(self) -> str:
        """The sha256 that eval.json says it was made for; "" when it names none (the twin job always writes it)."""
        return (self.eval_doc or {}).get("sha256", "")

    @property
    def mismatch(self) -> bool:
        """eval.json is not bound to these weights: it names other ones or none (malformed ones are a problem).
        The sha256 binds an evaluation to weights; it does not authenticate the evaluation."""
        return not self.problem and self.claimed_sha256 != self.sha256

    @property
    def passed(self) -> bool:
        return not self.problem and self.eval_doc["pass"] is True and not self.mismatch

    @property
    def overridable(self) -> bool:
        return not self.problem and (self.eval_doc["pass"] is False or self.mismatch)


def valid_run_id(run_id: str) -> bool:
    return isinstance(run_id, str) and _RUN_ID.fullmatch(run_id) is not None


def candidate_key(run_id: str, name: str) -> str:
    if not valid_run_id(run_id):
        raise ApprovalError("invalid run id")
    return f"{CANDIDATES}{run_id}/{name}"


def finite(value):
    """eval.json may hold NaN or Infinity (empty groups); both become None so that records stay strict JSON."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, list):
        return [finite(v) for v in value]
    return value


def _parse_object(data: bytes, what: str) -> dict:
    try:
        doc = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, ValueError, RecursionError):
        raise ApprovalError(f"{what} is not UTF-8 JSON") from None
    if not isinstance(doc, dict):
        raise ApprovalError(f"{what} is not a JSON object")
    return doc


def _check_pair(weights: bytes | None, sidecar: bytes | None) -> str:
    """The same checks the robot makes (009b-R06): approving a pair it would reject helps nobody. Returns the sha256."""
    if weights is None or sidecar is None:
        raise ApprovalError("weights or .sha256 sidecar missing")
    digest = hashlib.sha256(weights).hexdigest()
    tokens = sidecar.decode("utf-8", errors="replace").split()
    if not tokens or tokens[0] != digest:
        raise ApprovalError("sha256 of the weights differs from the sidecar")
    if _parse_object(weights, "weights file").get("format") != WEIGHTS_FORMAT:
        raise ApprovalError(f"weights format is not {WEIGHTS_FORMAT}")
    return digest


def _check_renderable(doc: dict) -> None:
    """The page and the record serialize the whole eval.json: refuse what would fail there and break the whole list."""
    pending = [(doc, 1)]
    while pending:   # iterative on purpose: the depth is what is being checked
        value, depth = pending.pop()
        if depth > MAX_EVAL_DEPTH:
            raise ApprovalError("eval.json is nested too deeply")
        if isinstance(value, (dict, list)):
            pending.extend((child, depth + 1) for child in (value.values() if isinstance(value, dict) else value))
    try:
        json.dumps(doc, ensure_ascii=False).encode("utf-8")
    except UnicodeEncodeError:
        raise ApprovalError("eval.json holds text that is not valid Unicode") from None


def _check_eval(data: bytes | None) -> dict:
    if data is None:
        raise ApprovalError("not evaluated: no eval.json")
    if len(data) > MAX_EVAL_BYTES:
        raise ApprovalError("eval.json is too large")
    doc = _parse_object(data, "eval.json")
    if not isinstance(doc.get("pass"), bool):
        raise ApprovalError('eval.json has no boolean "pass"')
    _check_renderable(doc)
    if "sha256" in doc:
        claimed = doc["sha256"]
        if not isinstance(claimed, str) or _SHA256.fullmatch(claimed) is None or claimed == "0" * 64:
            raise ApprovalError("eval.json sha256 is malformed or all zero")
    return doc


def load_candidate(store, run_id: str) -> Candidate:
    keys = [candidate_key(run_id, name) for name in (WEIGHTS_NAME, WEIGHTS_NAME + ".sha256", "eval.json")]
    try:
        weights, sidecar, raw_eval = [store.get(key) for key in keys]
        digest = _check_pair(weights, sidecar)
        doc = _check_eval(raw_eval)
    except ApprovalError as exc:
        return Candidate(run_id, problem=str(exc))
    return Candidate(run_id, weights, sidecar, digest, doc, hashlib.sha256(raw_eval).hexdigest())


def list_candidates(store) -> list:
    return [load_candidate(store, r) for r in sorted(store.list_run_ids(), reverse=True) if valid_run_id(r)]


def _item(cand: Candidate, approver: str, now_iso: str, override: bool, reason: str) -> dict:
    return {"run_id": cand.run_id, "approver": approver, "time": now_iso, "sha256": cand.sha256, "override": override,
            "reason": reason, "eval_json": json.dumps(finite(cand.eval_doc), sort_keys=True, allow_nan=False)}


def _publish(store, cand: Candidate) -> None:
    """Sidecar first: the robot watches the ETag of the weights, so new weights never appear with the old sidecar."""
    store.put(APPROVED_SHA_KEY, cand.sidecar)
    store.put(APPROVED_KEY, cand.weights)


def approve(store, table, cand: Candidate, approver: str, now_iso: str, log) -> dict:
    """Normal path: only `"pass": true`. Removes the override record of a previous approval once it no longer applies."""
    if cand.problem:
        raise ApprovalError(cand.problem)
    if cand.mismatch:
        raise ApprovalError("no sha256 in eval.json: it is not bound to these weights" if not cand.claimed_sha256 else
                            "the sha256 in eval.json differs from the sha256 of the weights: it evaluated other weights")
    if not cand.passed:
        raise ApprovalError('the candidate did not pass: "pass" is false')
    item = _item(cand, approver, now_iso, override=False, reason="")
    # traced before anything changes: if a later step fails, the log still says what may have reached approved/
    log.info("approving run_id=%s sha256=%s approver=%s", cand.run_id, cand.sha256, approver)
    _publish(store, cand)
    store.delete(OVERRIDE_RECORD_KEY)   # the versioned bucket keeps the old versions
    table.put_item(item)
    log.info("approved run_id=%s sha256=%s approver=%s", cand.run_id, cand.sha256, approver)
    return item


def approve_override(store, table, cand: Candidate, approver: str, reason: str, now_iso: str, log) -> dict:
    """Manual override of a failing candidate. The WARN and the record come before the copy: if a later step fails, the
    trace over-reports (its sha256 tells which weights it is about) instead of leaving an unmarked override behind."""
    if cand.problem:
        raise ApprovalError(cand.problem)
    if not cand.overridable:
        raise ApprovalError("the candidate passed: use the normal approval, not an override")
    reason = (reason or "").strip()
    if not reason:
        raise ApprovalError("an override needs a reason")
    if len(reason) > MAX_REASON_CHARS:
        raise ApprovalError(f"the reason is longer than {MAX_REASON_CHARS} characters")
    record = {"override": True, "run_id": cand.run_id, "sha256": cand.sha256, "approver": approver, "time": now_iso,
              "reason": reason, "eval": finite(cand.eval_doc)}
    if cand.mismatch:
        record["sha256_mismatch"] = {"eval": cand.claimed_sha256, "weights": cand.sha256}
        if not cand.claimed_sha256:
            record["sha256_mismatch"]["note"] = NO_EVAL_SHA
    log.warning("OVERRIDE approval of a candidate below the criterion or with an eval sha256 mismatch: %s", json.dumps(record, sort_keys=True))
    store.put(OVERRIDE_RECORD_KEY, json.dumps(record, sort_keys=True, indent=1, allow_nan=False).encode("utf-8"))
    _publish(store, cand)
    item = _item(cand, approver, now_iso, override=True, reason=reason)
    if cand.mismatch:
        item["sha256_mismatch"] = cand.claimed_sha256 or NO_EVAL_SHA
    table.put_item(item)
    return item
