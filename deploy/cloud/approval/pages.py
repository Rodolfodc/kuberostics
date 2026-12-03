"""HTML of the approval dashboard (009b-R16). Pure strings; every value that comes from the bucket or the user is escaped.

A passing candidate has an Approve button. A failing one has no button on the list, only a link to the override page,
where the first (so the default, Enter-key) button of the form is Cancel.
"""
import html
import json

from approval_core import MAX_REASON_CHARS, Candidate, finite

_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>{title}</title></head>
<body><h1>{title}</h1>
{body}
</body></html>
"""


def page(title: str, body: str) -> str:
    return _PAGE.format(title=html.escape(title), body=body)


def _hidden(**fields) -> str:
    return "".join(f'<input type="hidden" name="{k}" value="{html.escape(v)}">' for k, v in fields.items())


def _eval_block(cand: Candidate) -> str:
    return f"<pre>{html.escape(json.dumps(finite(cand.eval_doc), indent=1, sort_keys=True))}</pre>"


def _action(cand: Candidate, token: str) -> str:
    if cand.problem:
        return f"<p>Cannot be approved: {html.escape(cand.problem)}</p>"
    if cand.passed:
        return (f'<p>Result: pass</p><form method="post" action="/approve">{_hidden(run_id=cand.run_id, token=token)}'
                '<button type="submit">Approve</button></form>')
    why = "eval.json is not bound to these weights (sha256 differs or is missing)" if cand.mismatch else "below the criterion (pass is false)"
    return (f'<p><strong>Result: {why}</strong></p>'
            f'<p><a href="/override?run_id={html.escape(cand.run_id)}">Manual override...</a></p>')


def _section(cand: Candidate, token: str) -> str:
    numbers = "" if cand.problem else _eval_block(cand) + f"<p>sha256 {cand.sha256}</p>"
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
            f"{_eval_block(cand)}<p>sha256 {cand.sha256}</p>"
            f'<form method="post" action="/override">{_hidden(run_id=cand.run_id, token=token)}'
            f'<p><label>Reason (required)<br><textarea name="reason" rows="4" cols="60" required '
            f'maxlength="{MAX_REASON_CHARS}"></textarea></label></p>'
            '<button type="submit" name="action" value="cancel" formnovalidate>Cancel</button> '
            '<button type="submit" name="action" value="override">Approve below the criterion</button></form>')
    return page("Manual override", body)


def message_page(title: str, text: str) -> str:
    return page(title, f'<p>{html.escape(text)}</p><p><a href="/">Back to the candidates</a></p>')
