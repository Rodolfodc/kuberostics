#!/usr/bin/env python3
"""Turn the JSON lines of scripts/security-check.sh into one self-contained HTML report (stdlib only).

Usage: security-report.py results.jsonl out.html
Each line: {layer, id, control, result, command, evidence}. Results: PASS, FAIL, NOT CHECKED, KNOWN LIMIT.
Secrets rule: anything that looks like a credential is redacted before it reaches the HTML; every value is html-escaped.
"""
import html
import json
import re
import sys

LAYERS = [("pods", "Pods"), ("network", "Network exposure"), ("secrets", "Secrets"), ("mqtt", "MQTT"),
          ("buckets", "Buckets"), ("images", "Images"), ("cluster", "Cluster"), ("limits", "Known limits")]
CSS_CLASS = {"PASS": "pass", "FAIL": "fail", "NOT CHECKED": "nc", "KNOWN LIMIT": "lim", "NOT PINNED": "nc"}
REDACTED = "[REDACTED]"
_PATTERNS = [
    re.compile(r"(?i)\b([\w.-]*(?:password|passwd|secret|token|api[_-]?key|access[_-]?key)[\w.-]*)(\s*[:=]\s*)(?!\[REDACTED\])[^\s,;\"']{3,}"),
    re.compile(r"(?i)(authorization:\s*(?:basic|bearer)\s+)[^\s\"']+"),
    re.compile(r"(?i)(-u\s+|://)[^\s:/@]+:[^\s@/]+@"),
    re.compile(r"\b[A-Za-z0-9+/]{40,}={0,2}(?![A-Za-z0-9+/=])"),
]


def redact(text):
    """Replace credential-looking assignments, auth headers, URL userinfo and long base64-like blobs."""
    text = _PATTERNS[0].sub(lambda m: m.group(1) + m.group(2) + REDACTED, text)
    text = _PATTERNS[1].sub(lambda m: m.group(1) + REDACTED, text)
    text = _PATTERNS[2].sub(lambda m: m.group(1) + REDACTED + "@", text)
    # image digests (sha256:<64 hex>) are public identifiers, keep them
    return _PATTERNS[3].sub(lambda m: m.group(0) if re.fullmatch(r"[0-9a-f]{64}", m.group(0)) else REDACTED, text)


def esc(text):
    return html.escape(redact(str(text)), quote=True)


def load(path):
    rows = []
    with open(path, encoding="utf-8") as handle:
        for number, line in enumerate(handle, 1):
            if line.strip():
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    rows.append({"layer": "cluster", "id": f"line{number}", "control": "Unreadable result line",
                                 "result": "NOT CHECKED", "command": "", "evidence": "line is not valid JSON"})
    return rows


def badge(result):
    return f'<span class="b {CSS_CLASS.get(result, "nc")}">{esc(result)}</span>'


def row_html(row):
    result = row.get("result", "NOT CHECKED")
    evidence = (f'<details><summary>evidence</summary><p class="cmd"><code>{esc(row.get("command", ""))}</code></p>'
                f'<pre>{esc(row.get("evidence", ""))}</pre></details>')
    return (f'<tr><td class="id">{esc(row.get("id", ""))}</td><td>{esc(row.get("control", ""))}</td>'
            f'<td>{badge(result)}</td><td>{evidence}</td></tr>')


def render(rows):
    counts = {name: sum(1 for r in rows if r.get("result") == name) for name in CSS_CLASS}
    summary = "".join(f'<span class="sum {CSS_CLASS[n]}"><b>{c}</b> {esc(n)}</span>' for n, c in counts.items())
    known = {layer for layer, _ in LAYERS}
    layers = LAYERS + [(l, l) for l in sorted({r.get("layer", "") for r in rows} - known)]
    sections = []
    for layer, title in layers:
        part = [r for r in rows if r.get("layer") == layer]
        if part:
            sections.append(f'<h2>{esc(title)}</h2><table><tr><th>ID</th><th>Control</th><th>Result</th><th>Evidence</th></tr>'
                            + "".join(row_html(r) for r in part) + "</table>")
    note = ("Known limits are listed as limits, never as PASS. Evidence shows secret names and key names only; "
            "values and credential-looking strings are redacted.")
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cloud security report</title>
<style>
:root{{--bg:#fff;--fg:#1b1f23;--mut:#586069;--line:#d0d7de;--pass:#1a7f37;--fail:#cf222e;--nc:#9a6700;--lim:#6639ba;--code:#f6f8fa}}
@media (prefers-color-scheme:dark){{:root{{--bg:#0d1117;--fg:#e6edf3;--mut:#8b949e;--line:#30363d;--pass:#3fb950;--fail:#ff7b72;--nc:#d29922;--lim:#bc8cff;--code:#161b22}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:2rem auto;padding:0 1rem}}
table{{border-collapse:collapse;width:100%;margin-bottom:1.5rem}}th,td{{border:1px solid var(--line);padding:.4rem .6rem;text-align:left;vertical-align:top}}
td.id{{white-space:nowrap;color:var(--mut)}}pre,code{{background:var(--code);padding:.1rem .3rem;border-radius:4px;white-space:pre-wrap;word-break:break-word}}
.b,.sum{{display:inline-block;border:1px solid currentColor;border-radius:1rem;padding:0 .6rem;margin:0 .4rem .4rem 0;font-weight:600}}
.pass{{color:var(--pass)}}.fail{{color:var(--fail)}}.nc{{color:var(--nc)}}.lim{{color:var(--lim)}}.mut{{color:var(--mut)}}
summary{{cursor:pointer;color:var(--mut)}}
</style></head><body>
<h1>Cloud security report</h1>
<p class="mut">{esc(note)}</p>
<p>{summary}</p>
{"".join(sections)}
</body></html>
"""


def main(argv):
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    with open(argv[2], "w", encoding="utf-8") as out:
        out.write(render(load(argv[1])))
    print(f"report: {argv[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
