"""HTML of the approval dashboard (009b-R16). Pure strings; every value that comes from the bucket or the user is escaped.

A passing candidate has an Approve button. A failing one has no button on the list, only a link to the override page,
where the first (so the default, Enter-key) button of the form is Cancel.
"""
import html
import json
import math

from approval_core import MAX_REASON_CHARS, Candidate, finite

# Self-contained: no external font, script or asset, so the dashboard stays one response per page.
_STYLE = """
:root{color-scheme:light dark;--bg:#f6f7f9;--card:#fff;--fg:#1c2128;--muted:#59636e;--line:#d0d7de;--zebra:#f0f3f6;
--ok:#1a7f37;--ok-bg:#dafbe1;--pend:#9a6700;--pend-bg:#fff8c5;--bad:#cf222e;--bad-bg:#ffebe9;--accent:#0969da}
@media (prefers-color-scheme:dark){:root{--bg:#0d1117;--card:#161b22;--fg:#e6edf3;--muted:#8b949e;--line:#30363d;
--zebra:#1c2128;--ok:#3fb950;--ok-bg:#12261a;--pend:#d29922;--pend-bg:#2b2111;--bad:#f85149;--bad-bg:#2d1517;--accent:#58a6ff}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.5 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
main{max-width:52rem;margin:0 auto;padding:1.5rem 1rem 3rem}
h1{font-size:1.6rem;margin:0 0 1rem}
h2{font-size:1.15rem;margin:0 0 .5rem;font-family:ui-monospace,Menlo,Consolas,monospace;overflow-wrap:anywhere}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:1rem;margin:0 0 1rem}
a{color:var(--accent)}
code,pre{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:.9rem}
pre{background:var(--zebra);border:1px solid var(--line);border-radius:6px;padding:.75rem;overflow-x:auto;margin:.5rem 0}
.digest{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:.85rem;color:var(--muted);overflow-wrap:anywhere;word-break:break-all}
table{border-collapse:collapse;width:100%;margin:.5rem 0}
th{width:38%;font-weight:600}
th,td{border:1px solid var(--line);padding:.4rem .6rem;text-align:left;vertical-align:top}
tbody tr:nth-child(even){background:var(--zebra)}
.status{display:inline-block;border:1px solid;border-radius:6px;padding:.25rem .6rem;font-weight:600}
.approved{color:var(--ok);background:var(--ok-bg)}
.pending{color:var(--pend);background:var(--pend-bg)}
.rejected{color:var(--bad);background:var(--bad-bg)}
button{font:inherit;font-weight:700;min-height:3rem;min-width:9rem;padding:.6rem 1.2rem;border:2px solid var(--line);
border-radius:8px;background:var(--card);color:var(--fg);cursor:pointer;margin:.25rem .5rem .25rem 0}
button.approve{background:var(--ok);border-color:var(--ok);color:#fff}
button.reject{background:var(--bad);border-color:var(--bad);color:#fff}
button:focus-visible,textarea:focus-visible{outline:3px solid var(--accent);outline-offset:2px}
textarea{display:block;width:100%;min-height:7rem;margin-top:.25rem;padding:.5rem;font:inherit;color:var(--fg);
background:var(--card);border:2px solid var(--line);border-radius:6px}
label,summary{font-weight:600;cursor:pointer}
@media (max-width:30rem){main{padding:1rem .5rem}button{width:100%;margin-right:0}th,td{padding:.3rem .4rem}}
"""

_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title><style>{style}</style></head>
<body><main><h1>{title}</h1>
{body}
</main></body></html>
"""


def page(title: str, body: str) -> str:
    return _PAGE.format(title=html.escape(title), style=_STYLE, body=body)


def _hidden(**fields) -> str:
    return "".join(f'<input type="hidden" name="{k}" value="{html.escape(v)}">' for k, v in fields.items())


def _num(value, percent=False) -> str:
    """A finite number as text, anything else (missing, NaN, a string, too large for a float) as n/a; the result is escaped."""
    number = None
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        try:
            number = float(value) * 100 if percent else float(value)
        except (OverflowError, ValueError):
            number = None
    if number is None or not math.isfinite(number):
        return "n/a"
    return html.escape(f"{number:.1f}%" if percent else f"{number:g}")


def _summary(doc: dict) -> str:
    """The key numbers of eval.json (written by rl/scripts/twin_job.py) as a table; a missing field shows as n/a."""
    doc = doc if isinstance(doc, dict) else {}
    strategies = doc.get("strategies") if isinstance(doc.get("strategies"), dict) else {}
    pol, base = (s if isinstance(s, dict) else {} for s in (strategies.get("policy"), strategies.get("script_primary")))
    held = doc.get("heldout_traps") if isinstance(doc.get("heldout_traps"), dict) else {}
    ids = held.get("ids")
    traps = len(ids) if isinstance(ids, list) else None
    parity = doc.get("parity", {}).get("ok") if isinstance(doc.get("parity"), dict) else None
    verdict = doc.get("pass")
    badge = ("approved", "pass") if verdict is True else ("rejected", "fail") if verdict is False else ("pending", "unknown")
    reasons = doc.get("reasons")
    reasons = "; ".join(str(r) for r in reasons) if isinstance(reasons, list) and reasons else "none"
    rows = [("Verdict", f'<span class="status {badge[0]}">{badge[1]}</span>'),
            ("Success rate: policy", _num(pol.get("success_rate"), True)),
            ("Success rate: scripted baseline (script_primary)", _num(base.get("success_rate"), True)),
            ("free_after rate: policy / scripted baseline", f'{_num(pol.get("free_after_rate"), True)} / {_num(base.get("free_after_rate"), True)}'),
            ("Held-out traps", _num(traps)),
            ("Episodes per trap", _num(doc.get("episodes_per_trap"))),
            ("Parity (008-R13)", "ok" if parity is True else "failed" if parity is False else "not checked"),
            ("Criterion", "008-R23: policy success and free_after not below the scripted baseline on held-out traps, and parity"),
            ("Reasons against", html.escape(reasons)),
            ("sha256 of the weights", f'<span class="digest">{html.escape(str(doc.get("sha256", "")))}</span>')]
    body = "".join(f"<tr><th scope=\"row\">{label}</th><td>{value}</td></tr>" for label, value in rows)
    return f"<table><tbody>{body}</tbody></table>"


def _eval_block(cand: Candidate) -> str:
    raw = html.escape(json.dumps(finite(cand.eval_doc), indent=1, sort_keys=True))
    return f"{_summary(cand.eval_doc)}<details><summary>Raw eval.json</summary><pre>{raw}</pre></details>"


def _action(cand: Candidate, token: str) -> str:
    if cand.problem:
        return f"<p class=\"status pending\">Cannot be approved: {html.escape(cand.problem)}</p>"
    if cand.passed:
        return (f'<p class="status approved">Result: pass</p><form method="post" action="/approve">{_hidden(run_id=cand.run_id, token=token)}'
                '<button type="submit" class="approve">Approve</button></form>')
    why = "eval.json is not bound to these weights (sha256 differs or is missing)" if cand.mismatch else "below the criterion (pass is false)"
    return (f'<p class="status rejected"><strong>Result: {why}</strong></p>'
            f'<p><a href="/override?run_id={html.escape(cand.run_id)}">Manual override...</a></p>')


def _section(cand: Candidate, token: str) -> str:
    numbers = "" if cand.problem else _eval_block(cand) + f"<p class=\"digest\">sha256 {html.escape(cand.sha256)}</p>"
    return f"<section><h2>{html.escape(cand.run_id)}</h2>{numbers}{_action(cand, token)}</section>"


def listing(candidates: list, token_for) -> str:
    body = "".join(_section(c, token_for(c) if c.passed else "") for c in candidates)
    return page("Escape policy candidates", body or "<p>No candidates.</p>")


def override_form(cand: Candidate, token: str, message: str = "") -> str:
    note = f"<p><strong>{html.escape(message)}</strong></p>" if message else ""
    body = (f"{note}<p>Candidate <code>{html.escape(cand.run_id)}</code> is <strong>below the criterion</strong>. "
            "Approving it sends these weights to the robot. Your user name, the time, the reason and these numbers are "
            "recorded next to the approved object.</p>"
            "<p><strong>The approver name and the reason are publicly readable</strong> (anonymous read of approved/): "
            "write nothing private.</p>"
            f"{_eval_block(cand)}<p class=\"digest\">sha256 {html.escape(cand.sha256)}</p>"
            f'<form method="post" action="/override">{_hidden(run_id=cand.run_id, token=token)}'
            f'<p><label>Reason (required)<br><textarea name="reason" rows="4" cols="60" required '
            f'maxlength="{MAX_REASON_CHARS}"></textarea></label></p>'
            '<button type="submit" name="action" value="cancel" formnovalidate>Cancel</button> '
            '<button type="submit" name="action" value="override" class="reject">Approve below the criterion</button></form>')
    return page("Manual override", body)


def message_page(title: str, text: str) -> str:
    return page(title, f'<p>{html.escape(text)}</p><p><a href="/">Back to the candidates</a></p>')
