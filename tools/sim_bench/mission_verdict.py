#!/usr/bin/env python3
"""Local-only (Art. V). Verdict table of one autonomous mission run, from the evidence the recorders wrote under LOGS_DIR:
timeline.csv and samples.csv (mission_monitor.py), scene_events.csv (mission_scene_events.py), skeleton.log, stuck_provenance.txt
(`ros2 topic info -v /myRobot/stuck`, saved by mission_run.sh) and battery_clock.log. Pure file parsing: it needs no simulator and no ROS.
Output: a table `stage | autonomous? | result | evidence | defect`, printed and written to LOGS_DIR/verdict.md; it also writes
LOGS_DIR/verdict.csv.

"autonomous" means: no teleop message reached the mux (mux_teleop_n == 0 over the whole run) and every state change in the stage came
from the stack; the only operator command is the single `start` of the mission and the only external actions are the scene events.
Usage: mission_verdict.py LOGS_DIR"""
import csv
import os
import re
import sys

logs = sys.argv[1]


def rows(name):
    try:
        with open(os.path.join(logs, name), newline='') as f:
            return list(csv.DictReader(f))
    except OSError:
        return []


def text(name):
    try:
        with open(os.path.join(logs, name), errors='replace') as f:
            return f.read()
    except OSError:
        return ''


tl, sm, sc = rows('timeline.csv'), rows('samples.csv'), rows('scene_events.csv')
sk = text('skeleton.log').splitlines()


def first(kind, pred=lambda r: True):
    return next((r for r in tl if r['kind'] == kind and pred(r)), None)


def at(r):
    return f"{r['wall_s']} s wall / {r['sim_s']} s sim" if r else 'n/a'


def skline(pattern):
    for i, line in enumerate(sk, 1):
        if re.search(pattern, line):
            return i, line
    return None, ''


teleop = sum(int(r['mux_teleop_n']) for r in sm) if sm else -1
auto_ok = teleop == 0
result = []


def add(stage, autonomous, verdict, evidence, defect='-'):
    result.append((stage, autonomous, verdict, evidence, defect))


# 1 boot
ln, _ = skline('ALL_ACTIVE')
sm0 = sm[0] if sm else {}
m0 = first('ia368ii_mode')
b0 = next((r['battery'] for r in sm if float(r['battery']) >= 0), 'n/a')
chg_first = next((r for r in tl if r['kind'] == 'ia368ii_mode' and r['value'] == 'CHARGED'), None)
undock_seen = any(r['kind'] == 'undock_status' for r in tl)
late = (not chg_first) and undock_seen and sm0 and float(sm0.get('battery', -1)) >= 0.99      # the recorder started after the first mode
boot_ok = bool(ln) and bool((m0 and m0['value'] == 'CHARGED') or chg_first or late or
                           (sm0 and float(sm0.get('battery', -1)) >= 0.99 and sm0.get('submode', '').startswith('CHARGED')))
add('1 Boot', 'yes' if ln else 'no', 'PASS' if boot_ok else 'FAIL',
    f'ALL_ACTIVE skeleton.log:{ln}; first IA368II mode {m0["value"] if m0 else "n/a"}, battery {b0}' +
    ('; recorder started late: first sample full battery and an undock followed (CHARGED row not seen)' if late else ''), '-')

# 2 undock
ud = [r for r in tl if r['kind'] == 'undock_status']
ok = next((r for r in ud if 'SUCCEEDED' in r['value']), None)
aborted = sum(1 for r in ud if r['value'].count('ABORTED') and r is ud[0] or False)
tries = len({tok.split(':')[0] for r in ud for tok in r['value'].split()})
add('2 Undock', 'yes' if auto_ok else 'no (teleop seen)', 'PASS' if ok else 'FAIL',
    f'{tries} goal(s), SUCCEEDED at {at(ok)}', 'A1b (TF extrapolation, retry) if more than one goal' if tries > 1 else '-')

# 3 coverage
cov = first('submode', lambda r: r['value'] == 'CLEANING/COVERING')
wp = [l for l in sk if 'nav goal' in l and 'coverage_server' in l]
dist = 0.0
for a, b in zip(sm, sm[1:]):
    dist += ((float(b['world_x']) - float(a['world_x'])) ** 2 + (float(b['world_y']) - float(a['world_y'])) ** 2) ** 0.5
coverfail = first('cover_status', lambda r: 'ABORTED' in r['value'])
cov_ok = bool(cov) and not coverfail and len(wp) >= 1
add('3 Coverage', 'yes' if auto_ok else 'no (teleop seen)', 'PASS' if cov_ok else 'FAIL',
    f'COVERING from {at(cov)}; {len(wp)} nav goals sent; {dist:.1f} m driven in total' +
    (f'; goal ABORTED at {at(coverfail)}' if coverfail else ''), '-' if cov_ok else 'D3 (first waypoint fails in the pocket)')

# 4 real stuck
placed = next((r for r in sc if r['event'] in ('obstacle_placed', 'trap_placed')), None)
se = first('StuckEvent')
prov = text('stuck_provenance.txt')
pubs = re.findall(r'Node name: (\S+)', prov.split('Subscription count')[0]) if prov else []
dl, dline = skline(r'stuck_detector.*stuck: ')
only_detector = (bool(pubs) and set(pubs) == {'stuck_detector'}) or (not pubs and bool(dl))      # no provenance captured: the detector log line is the evidence
add('4 Stuck (real)', 'yes' if (placed and auto_ok and only_detector) else 'no',
    'PASS' if (placed and se and dl) else ('NOT REACHED' if not placed else 'FAIL'),
    f'obstacle placed {placed["wall_s"] + " s wall" if placed else "n/a"}; StuckEvent {at(se)}; detector log skeleton.log:{dl}; '
    f'publishers of /myRobot/stuck: {", ".join(pubs) or "n/a"}; teleop msgs {teleop}', '-' if se else 'see notes')

# 5 escape
esc = first('submode', lambda r: r['value'] == 'CLEANING/ESCAPING')
back = None
if esc:
    back = next((r for r in tl if r['kind'] == 'submode' and r['value'] == 'CLEANING/COVERING' and float(r['wall_s']) > float(esc['wall_s'])), None)
old_ids = {tok.split(':')[0] for r in tl if r['kind'] == 'escape_status' and se is not None and float(r['wall_s']) < float(se['wall_s'])
           for tok in r['value'].split()}      # goals before the stuck (the post-undock pocket exit, when the stack has one)
es = first('escape_status', lambda r: esc is not None and float(r['wall_s']) >= float(esc['wall_s']) and
           any(tok.endswith(':SUCCEEDED') and tok.split(':')[0] not in old_ids for tok in r['value'].split()))
# the escape result: the goal status row, or (when the recorder missed it) the escape_server log line after the escape started
esc_log = next((l for l in sk if 'Escape finished: success' in l and 'escape_server' in l), None) if esc else None
if esc_log and not es:
    es_note = 'Escape SUCCEEDED (escape_server log; status row not recorded)'
else:
    es_note = f'Escape SUCCEEDED {at(es)}'
add('5 Escape (supervisor)', 'yes' if (esc and auto_ok and se) else 'no',
    'PASS' if (esc and (es or esc_log) and back) else ('NOT REACHED' if not esc else 'FAIL'),
    f'ESCAPING {at(esc)}; {es_note}; back to COVERING {at(back)}', '-')

# 6 battery -> dock
low = first('notification', lambda r: r['value'] == 'BATTERY_LOW_DOCK')
docked = first('notification', lambda r: r['value'] == 'DOCKED')
dock_goals = len({tok.split(':')[0] for r in tl if r['kind'] == 'dock_status' for tok in r['value'].split()})
add('6 Low battery -> return to dock', 'yes' if (low and auto_ok) else 'no',
    'PASS' if (low and docked) else ('NOT REACHED' if not low else 'FAIL'),
    f'BATTERY_LOW_DOCK {at(low)}; DOCKED {at(docked)}; DockRobot goals {dock_goals}', 'D2 if more than one goal' if dock_goals > 1 else '-')

# 7 charging
chg = first('charging', lambda r: r['value'] == 'True')
full = first('ia368ii_mode', lambda r: r['value'] == 'CHARGED' and docked is not None and float(r['wall_s']) > float(docked['wall_s']))
add('7 CHARGING -> CHARGED', 'yes' if (chg and auto_ok) else 'no', 'PASS' if (chg and full) else ('NOT REACHED' if not chg else 'FAIL'),
    f'charging flag {at(chg)}; CHARGED {at(full)}', '-')

import battery_clock_check as bcc  # noqa: E402
bat_text = text('battery_clock.log')
note = [f'teleop messages on the mux over the run: {teleop}', f'battery clock: {bcc.describe(bat_text)}']
out = ['| stage | autonomous? | result | evidence | defect |', '|---|---|---|---|---|'] + \
      ['| ' + ' | '.join(str(c) for c in row) + ' |' for row in result] + [''] + [f'- {n}' for n in note]
print('\n'.join(out))
with open(os.path.join(logs, 'verdict.md'), 'w') as f:
    f.write('\n'.join(out) + '\n')
with open(os.path.join(logs, 'verdict.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['stage', 'autonomous', 'result', 'evidence', 'defect'])
    w.writerows(result)
