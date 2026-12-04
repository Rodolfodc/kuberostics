#!/usr/bin/env python3
"""Read-only diagnostic of the ROS graph around the explore action (Art. V: local-only, runs inside the Jazzy container).

Why: the supervisor's ActionClient for /myRobot/explore may stay 'not ready' while the exploration_server is healthy. Suspects: the
client does not discover the server under load, or a QoS mismatch on <action>/_action/status (transient-local) or /feedback.
The probe is an independent participant: it never publishes and never sends goals. It only runs `ros2` CLIs, ONE AT A TIME, each
capped at 5 s. Every INTERVAL seconds (wall) it appends a timestamped block to the log with, for status and feedback: the
publishers and subscribers with their QoS; the action services; `ros2 action info`; the lifecycle state of the server; whether
supervisor and server are in the node list; once, a `topic echo --once` of the status topic (3 s). Each block ends with a one-line
verdict (server_pub, supervisor_sub, qos_compatible) and flags what changed since the previous block.
Usage (same env as the stack: ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE; sourced ROS):
  python3 explore_action_probe.py LOGFILE [--action /myRobot/explore] [--interval 5] [--max-blocks N]
The pure parts (parse_topic_info, verdict, qos_compatible, diff_verdicts) are tested by test_explore_action_probe.py.
"""
import argparse
import re
import subprocess
import sys
import time
from datetime import datetime

CLI_TIMEOUT_S = 5.0
ECHO_TIMEOUT_S = 3.0


def parse_topic_info(text):
    """Parse `ros2 topic info -v` into a list of endpoints: dicts with node, namespace, kind (PUBLISHER/SUBSCRIPTION), reliability, durability, depth."""
    endpoints, cur = [], None
    for raw in text.splitlines():
        line = raw.strip()
        key, _, value = line.partition(':')
        value = value.strip()
        if key == 'Node name':
            cur = {'node': value, 'namespace': '', 'kind': '', 'reliability': 'UNKNOWN', 'durability': 'UNKNOWN', 'depth': 'UNKNOWN'}
            endpoints.append(cur)
        elif cur is not None and key == 'Node namespace':
            cur['namespace'] = value
        elif cur is not None and key == 'Endpoint type':
            cur['kind'] = value
        elif cur is not None and key == 'Reliability':
            cur['reliability'] = value
        elif cur is not None and key == 'Durability':
            cur['durability'] = value
        elif cur is not None and key == 'History (Depth)':
            cur['depth'] = value
    return endpoints


def qos_compatible(pub, sub):
    """Y/N/unknown for one publisher/subscriber pair (DDS request-offered rules).

    A RELIABLE publisher matches any subscriber; a BEST_EFFORT publisher does not match a RELIABLE subscriber.
    A TRANSIENT_LOCAL publisher matches any subscriber; a VOLATILE publisher does not match a TRANSIENT_LOCAL subscriber."""
    rel_p, rel_s = pub.get('reliability', 'UNKNOWN'), sub.get('reliability', 'UNKNOWN')
    dur_p, dur_s = pub.get('durability', 'UNKNOWN'), sub.get('durability', 'UNKNOWN')
    result = 'Y'
    if 'UNKNOWN' in (rel_p, rel_s, dur_p, dur_s) or 'SYSTEM_DEFAULT' in (rel_p, rel_s, dur_p, dur_s):
        result = 'unknown'
    if rel_p == 'BEST_EFFORT' and rel_s == 'RELIABLE':
        result = 'N'
    if dur_p == 'VOLATILE' and dur_s == 'TRANSIENT_LOCAL':
        result = 'N'
    return result


def _named(endpoints, kind, name):
    return [e for e in endpoints if e['kind'].startswith(kind) and name in e['node']]


def combine(results):
    """N if any N; else unknown if any unknown or no pair at all; else Y."""
    if 'N' in results:
        return 'N'
    if not results or 'unknown' in results:
        return 'unknown'
    return 'Y'


def verdict(status_eps, feedback_eps, server='exploration_server', client='supervisor'):
    """Verdict dict from the parsed endpoints of the status and feedback topics (None = the CLI failed: counts as no endpoints, qos unknown)."""
    status_eps, feedback_eps = status_eps or [], feedback_eps or []
    server_pub = bool(_named(status_eps, 'PUBLISHER', server))
    supervisor_sub = bool(_named(status_eps, 'SUBSCRIPTION', client))
    pairs = []
    for eps in (status_eps, feedback_eps):
        for p in _named(eps, 'PUBLISHER', server):
            for s in _named(eps, 'SUBSCRIPTION', client):
                pairs.append(qos_compatible(p, s))
    return {'server_pub': 'Y' if server_pub else 'N', 'supervisor_sub': 'Y' if supervisor_sub else 'N', 'qos_compatible': combine(pairs)}


def verdict_line(v):
    return 'VERDICT server_pub=%s supervisor_sub=%s qos_compatible=%s' % (v['server_pub'], v['supervisor_sub'], v['qos_compatible'])


def diff_verdicts(prev, cur):
    """Lines describing the fields that changed between two verdict/fact dicts (empty list when nothing changed or no previous)."""
    if prev is None:
        return []
    return ['%s: %s -> %s' % (k, prev.get(k), cur.get(k)) for k in sorted(cur) if prev.get(k) != cur.get(k)]


def run_cli(args, timeout=CLI_TIMEOUT_S):
    """Run one ros2 CLI (never more than one at a time), return (rc, output). rc None on timeout."""
    try:
        p = subprocess.run(['ros2'] + args, capture_output=True, text=True, timeout=min(timeout, CLI_TIMEOUT_S))
        return p.returncode, (p.stdout + p.stderr).strip()
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or b'')
        out = out.decode(errors='replace') if isinstance(out, bytes) else out
        return None, (out + '\n[timeout]').strip()
    except OSError as e:
        return -1, 'cannot run ros2: %s' % e


def indent(text):
    return '\n'.join('    ' + ln for ln in text.splitlines()) if text else '    (empty)'


def collect_block(action, server='exploration_server', client='supervisor', first=False):
    """One block: the text and the facts dict used for the change flags."""
    ns = action.rsplit('/', 1)[0]
    lines = []
    _, status_txt = run_cli(['topic', 'info', '-v', action + '/_action/status'])
    _, feedback_txt = run_cli(['topic', 'info', '-v', action + '/_action/feedback'])
    _, svc_txt = run_cli(['service', 'list'])
    svc = '\n'.join(s for s in svc_txt.splitlines() if (action + '/_action') in s)
    _, info_txt = run_cli(['action', 'info', action])
    _, life_txt = run_cli(['lifecycle', 'get', '/' + server])
    _, nodes_txt = run_cli(['node', 'list'])
    nodes = [n.strip() for n in nodes_txt.splitlines()]
    lines += ['-- topic info -v %s/_action/status' % action, indent(status_txt),
              '-- topic info -v %s/_action/feedback' % action, indent(feedback_txt),
              '-- service list (filtered %s/_action)' % action, indent(svc),
              '-- action info %s' % action, indent(info_txt),
              '-- lifecycle /%s: %s' % (server, ' '.join(life_txt.split()) or '(none)')]
    sup_present = any(n.endswith('/' + client) for n in nodes)
    srv_present = any(n.endswith('/' + server) for n in nodes)
    lines.append('-- node list: /%s %s, /%s %s' % (client, 'present' if sup_present else 'ABSENT', server, 'present' if srv_present else 'ABSENT'))
    if first:
        rc, echo_txt = run_cli(['topic', 'echo', '--once', '--qos-durability', 'transient_local', '--qos-reliability', 'reliable',
                                action + '/_action/status'], ECHO_TIMEOUT_S)
        got = rc == 0 and bool(echo_txt)
        lines += ['-- echo --once %s/_action/status (transient_local, reliable, %.0f s): %s' % (action, ECHO_TIMEOUT_S, 'SAMPLE' if got else 'NO SAMPLE'),
                  indent(echo_txt[:600])]
    v = verdict(parse_topic_info(status_txt), parse_topic_info(feedback_txt), server, client)
    facts = dict(v)
    facts.update({'lifecycle': life_txt.split()[0] if life_txt.split() else 'none', 'supervisor_node': sup_present, 'server_node': srv_present,
                  'action_servers': (re.search(r'Action servers:\s*(\d+)', info_txt) or [None, '?'])[1],
                  'action_clients': (re.search(r'Action clients:\s*(\d+)', info_txt) or [None, '?'])[1]})
    return lines, v, facts


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('log')
    ap.add_argument('--action', default='/myRobot/explore')
    ap.add_argument('--interval', type=float, default=5.0)
    ap.add_argument('--max-blocks', type=int, default=0, help='0 = until killed')
    a = ap.parse_args(argv)
    prev, n = None, 0
    with open(a.log, 'a', buffering=1) as log:
        log.write('# explore_action_probe start %s action=%s interval=%.1fs (read-only, one ros2 CLI at a time, cap %.0fs)\n'
                  % (datetime.now().isoformat(timespec='seconds'), a.action, a.interval, CLI_TIMEOUT_S))
        while a.max_blocks == 0 or n < a.max_blocks:
            t0 = time.monotonic()
            lines, v, facts = collect_block(a.action, first=(n == 0))
            changes = diff_verdicts(prev, facts)
            log.write('=== %s block %d (took %.1fs)\n' % (datetime.now().isoformat(timespec='seconds'), n, time.monotonic() - t0))
            log.write('\n'.join(lines) + '\n')
            log.write(verdict_line(v) + '\n')
            log.write(('CHANGED since previous block: ' + '; '.join(changes) if changes else 'no change since previous block') + '\n')
            prev, n = facts, n + 1
            time.sleep(max(1.0, a.interval - (time.monotonic() - t0)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
