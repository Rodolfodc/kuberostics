"""Verifies 009b-R17 (and the R18 hardening list) reporting: tests of scripts/security-report.py (HTML escaping, secret redaction, result rendering). Run: python3 -m pytest scripts/test_security_report.py"""
import importlib.util
import json
import pathlib

_spec = importlib.util.spec_from_file_location("security_report", pathlib.Path(__file__).with_name("security-report.py"))
report = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(report)


def row(**kw):
    base = {"layer": "pods", "id": "P1", "control": "c", "result": "PASS", "command": "cmd", "evidence": "ev"}
    base.update(kw)
    return base


def test_values_are_html_escaped():
    """009b-R17: report of the security controls."""
    out = report.render([row(control="<script>alert(1)</script>", evidence='"><img src=x onerror=1>')])
    assert "<script>alert" not in out and "<img src=x" not in out
    assert "&lt;script&gt;" in out


def test_credentials_are_redacted_everywhere():
    """009b-R17: report of the security controls."""
    secret = "hunter2hunter2"
    out = report.render([row(evidence=f"MINIO_ROOT_PASSWORD={secret} token: abc12345",
                             command=f"curl -u admin:{secret}@host http://u:{secret}@h/")])
    assert secret not in out and "abc12345" not in out
    assert "[REDACTED]" in out
    assert "MINIO_ROOT_PASSWORD" in out  # the name stays, the value goes


def test_long_blob_redacted_but_digest_kept():
    """009b-R17: report of the security controls."""
    blob = "QWxhZGRpbjpvcGVuIHNlc2FtZVF3ZXJ0eXVpb3Bhc2RmZ2hqa2w="
    digest = "a" * 64
    out = report.render([row(evidence=f"{blob} image@sha256:{digest}")])
    assert blob not in out and digest in out


def test_results_render_with_their_own_class_and_counts():
    """009b-R17: report of the security controls."""
    rows = [row(result="PASS"), row(id="P2", result="FAIL"), row(id="P3", result="NOT CHECKED"),
            row(layer="limits", id="L1", result="KNOWN LIMIT")]
    out = report.render(rows)
    for cls, label in (("pass", "PASS"), ("fail", "FAIL"), ("nc", "NOT CHECKED"), ("lim", "KNOWN LIMIT")):
        assert f'<span class="b {cls}">{label}</span>' in out
        assert f'<span class="sum {cls}"><b>1</b> {label}</span>' in out
    assert "<details>" in out and "Known limits" in out


def test_known_limit_is_never_counted_as_pass():
    """009b-R17: report of the security controls."""
    out = report.render([row(layer="limits", result="KNOWN LIMIT")])
    assert '<b>0</b> PASS' in out


def test_self_contained_and_dark_mode():
    """009b-R17: report of the security controls."""
    out = report.render([row()])
    assert "prefers-color-scheme:dark" in out
    assert "http://" not in out and "https://" not in out and "<script" not in out and "<link" not in out


def test_bad_line_becomes_not_checked(tmp_path):
    """009b-R17: report of the security controls."""
    f = tmp_path / "r.jsonl"
    f.write_text(json.dumps(row()) + "\nnot json\n")
    rows = report.load(str(f))
    assert len(rows) == 2 and rows[1]["result"] == "NOT CHECKED"


def test_main_writes_file(tmp_path):
    """009b-R17: report of the security controls."""
    src, dst = tmp_path / "r.jsonl", tmp_path / "o.html"
    src.write_text(json.dumps(row()) + "\n")
    assert report.main(["x", str(src), str(dst)]) == 0
    assert dst.read_text().startswith("<!doctype html>")
