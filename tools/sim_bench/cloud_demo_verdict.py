#!/usr/bin/env python3
"""Local-only (Art. V). Timeline and verdict of one cloud + learned-escape run (cloud-demo-sim.sh). Pure file parsing: no simulator,
no ROS, no cluster. Reads, under LOGS_DIR: timeline.csv + monitor_t0.txt (mission_monitor.py), skeleton.log (node logs, wall epochs),
cloud_events.csv (cloud-demo-sim.sh), scene_events.csv, cloud_*.txt evidence, stuck_provenance.txt.
Writes demo_timeline.csv (wall_iso, t_s, source, event, detail), merged and sorted, and demo_verdict.md / demo_verdict.csv, one row
per stage: stage | autonomous? | result | evidence | note.
"autonomous" = no human or bench action inside the stage. Bench settings and the human step are named in the note column.
Usage: cloud_demo_verdict.py LOGS_DIR [LOGS_DIR_OF_THE_RESTARTED_STACK...]"""
import csv
import datetime
import os
import re
import sys

dirs = sys.argv[1:]            # the first one holds the cloud evidence and receives the outputs; later ones are restarts of the stack (RUNb, ...)
logs = dirs[0]
LOG_RE = re.compile(r'\[(?P<node>[\w./-]+)\] \[(?P<lvl>\w+)\] \[(?P<t>\d{10}\.\d+)\] \[(?P<name>[\w./]+)\]: (?P<msg>.*)')
NODE_KEEP = {
    'cloud_sync': re.compile(r'spooled|sync attempt|mode |weights|activated|configured|deactivated|publish|cancel', re.I),
    'escape_server': re.compile(r'policy|Escape goal accepted|Escape finished|configured', re.I),
    'stuck_detector': re.compile(r'stuck|STUCK|NO_PROGRESS|event', re.I),
}


def read(name, d=None):
    try:
        with open(os.path.join(d or logs, name), errors='replace') as f:
            return f.read()
    except OSError:
        return ''


def read_all(name):
    return ''.join(read(name, d) for d in dirs)


def csv_rows(name, d=None):
    try:
        with open(os.path.join(d or logs, name), newline='') as f:
            return list(csv.reader(f))
    except OSError:
        return []


rows = []   # (epoch, source, event, detail)
for d in dirs:
    try:
        t0 = float(read('monitor_t0.txt', d).strip())
    except ValueError:
        continue
    for r in csv_rows('timeline.csv', d)[1:]:
        if len(r) >= 4 and r[2] in ('StuckEvent', 'submode', 'ia368ii_mode', 'notification', 'charging', 'docked'):
            rows.append((t0 + float(r[0]), 'mission', r[2], (r[3] + (' | ' + r[4] if len(r) > 4 and r[4] else '')).strip()))
skel = (read_all('skeleton.log') + read_all('cloud_sync.log')).splitlines()
for line in skel:
    m = LOG_RE.search(re.sub(r'\x1b\[[0-9;]*m', '', line))
    if m and m['name'] in NODE_KEEP and NODE_KEEP[m['name']].search(m['msg']):
        rows.append((float(m['t']), m['name'], m['lvl'], m['msg']))
for r in [x for d in dirs for x in csv_rows('cloud_events.csv', d)]:
    if len(r) >= 3:
        rows.append((float(r[0]), 'bench/cloud', r[1], ','.join(r[2:])))
for r in csv_rows('scene_events.csv')[1:]:
    pass   # wall_s is relative to the scene script start; its events are mirrored by the mission timeline
rows.sort(key=lambda x: x[0])
start = rows[0][0] if rows else 0.0
with open(os.path.join(logs, 'demo_timeline.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['wall_iso', 't_s', 'source', 'event', 'detail'])
    for e, s, ev, d in rows:
        w.writerow([datetime.datetime.fromtimestamp(e).strftime('%H:%M:%S.%f')[:-3], f'{e - start:.1f}', s, ev, d])

sk_text = '\n'.join(skel)
ce = [x for d in dirs for x in csv_rows('cloud_events.csv', d)]
cl = {r[1]: (float(r[0]), ','.join(r[2:])) for r in ce if len(r) >= 3}
ts = lambda e: f'{e - start:.0f} s'


def first(source, pat, after=0.0):
    rx = re.compile(pat)
    return next((r for r in rows if r[1] == source and r[0] > after and rx.search(r[2] + ' ' + r[3])), None)


def last(source, pat):
    rx = re.compile(pat)
    return next((r for r in reversed(rows) if r[1] == source and rx.search(r[2] + ' ' + r[3])), None)


table = []   # stage, autonomous, result, evidence, note


def add(stage, auto, ok, evidence, note='-'):
    table.append((stage, auto, 'PASS' if ok else 'FAIL', evidence, note))


stuck = [r for r in rows if r[1] == 'mission' and r[2] == 'StuckEvent']
prov = read('stuck_provenance.txt')
teleop_n = 0
for d in dirs:
    with open(os.path.join(d, 'samples.csv'), newline='') as f:
        teleop_n += sum(int(float(r.get('mux_teleop_n') or 0)) for r in csv.DictReader(f)) if os.path.exists(os.path.join(d, 'samples.csv')) else 0
publishers = re.findall(r'Node name: (\w+)', prov.split('Subscription count')[0]) if prov else []
add('1 real stuck (box, real stuck_detector)', 'yes (environment event only)', bool(stuck) and (publishers == ['stuck_detector'] or (not publishers and 'stuck_detector' in read_all('skeleton.log') and 'stuck event published' in read_all('skeleton.log'))) and teleop_n == 0,
    f'{len(stuck)} StuckEvent row(s), first at {ts(stuck[0][0]) if stuck else "-"}; publishers of /myRobot/stuck: {publishers or 'not captured (the provenance file is empty), the stuck_detector log line `stuck event published` is the evidence'}; teleop messages on the mux: {teleop_n}',
    'the box is placed by mission_scene_events.py through the Remote API')
esc1 = first('escape_server', r'Escape goal accepted \(cause=(?!POCKET)', stuck[0][0] if stuck else 0)
fin1 = first('escape_server', r'Escape finished', esc1[0] if esc1 else 0)
add('2 escape runs', 'yes', bool(esc1 and fin1), f'{esc1[3] if esc1 else "no goal"} -> {fin1[3] if fin1 else "no result"}')
spl = [r for r in rows if r[1] == 'cloud_sync' and 'spooled' in r[3]]
add('3 StuckEvent spooled by the real cloud_sync', 'yes', bool(spl), f'{len(spl)} line(s): {spl[0][3] if spl else "none"}')
dock = first('mission', r'BATTERY_LOW_DOCK')
chg = [r for r in rows if r[1] == 'mission' and r[2] == 'ia368ii_mode' and r[3].startswith('CHARGED')]
chg_after = next((r for r in chg if dock and r[0] > dock[0]), None)
add('4 low battery -> dock -> CHARGED', 'yes', bool(dock and chg_after),
    f'BATTERY_LOW_DOCK {ts(dock[0]) if dock else "-"}, CHARGED {ts(chg_after[0]) if chg_after else "-"}')
att = [r for r in rows if r[1] == 'cloud_sync' and re.search(r'sync attempt \d+ (ok|partial|failed|started)|sync attempt (ok|failed|partial)', r[3])]
done = next((r for r in att if re.search(r'sync attempt (ok|OK|partial).*sent [1-9]', r[3])), None)
add('5 attempt at CHARGED publishes the spool (PUBACK)', 'yes', bool(done and chg_after and done[0] >= chg_after[0]),
    done[3] if done else 'no attempt with sent >= 1', 'attempt started by SyncGate on the mode change, publish acked per record')
ing = cl.get('ingested'); ddb = cl.get('ingested_dynamodb')
ing_txt = read('cloud_ingest_evidence.txt')
add('5b ingestion stores it (MinIO + DynamoDB)', 'yes', bool(ing and ddb), (ing[1] if ing else 'no object') + '; ' + ('DynamoDB item found' if ddb else 'no DynamoDB item'),
    'cloud_ingest_evidence.txt; stuck-rejected must stay 0: ' + (re.search(r'stuck-rejected objects: (\d+)', ing_txt).group(1) if re.search(r'stuck-rejected objects: (\d+)', ing_txt) else '?'))
tw = cl.get('twin_done'); ev_txt = read('cloud_candidate_eval.txt')
m_pass = re.search(r'pass=(\w+)', ev_txt)
add('6 cloud cycle: traps, training Job, twin Job (008-R23)', 'yes (Jobs started by the script)', bool(tw and 'sha256' in ev_txt),
    f"eval.json pass={m_pass.group(1) if m_pass else '?'}; " + ('sha matches sidecar' if 'sidecar sha256: True' in ev_txt else 'sha not confirmed'),
    'traps = real event(s) + the earlier rehearsal synthetic events; the learned policy is not claimed to be better than the scripted escape')
ap = cl.get('approved'); am = cl.get('human_step') or cl.get('approval_mode')
add('6b approval', 'NO: human step done through the approval API', bool(ap), (am[1] if am else '-'),
    'cloud-demo-sim.sh approve (APPROVE_MODE=manual leaves the click to a person)')
rel = cl.get('weights_released')
dl = first('cloud_sync', r'sync attempt (ok|OK).*weights downloaded|POLICY_DOWNLOADED|weights downloaded', rel[0] if rel else 0)
add('7a robot downloads (ETag, sidecar sha256)', 'yes after the bench release', bool(dl), dl[3] if dl else 'no download line after the release',
    'bench setting: weights_url set with ros2 param set after the approval (approved/ held the earlier rehearsal weights, see note in CLOUD_SIM_VALIDATION.md)')
ld = [r for r in rows if r[1] == 'escape_server' and 'policy weights loaded' in r[3]]
# the first load decides: a later one is the boot of a restarted stack, before its recorder is up (no mode row yet)
mode_prior = [r for r in rows if ld and r[1] == 'mission' and r[2] == 'ia368ii_mode' and r[0] <= ld[0][0]]
mode_at = mode_prior[-1][3] if mode_prior else None
sha = read('cloud_approved_sha').strip()[:12]
add('7b loaded only in CHARGED, sha256 in the log', 'yes', bool(ld and mode_at and mode_at.startswith('CHARGED') and sha and all(sha in r[3] for r in ld)),
    f"{ld[0][3] if ld else 'no load line'}; mode at that time: {mode_at}; approved sha {sha}; {len(ld)} load line(s) in all, every one with the approved sha (older weights left in approved/ were never loaded)")
t_load = ld[0][0] if ld else 1e18
pol = [r for r in rows if r[1] == 'escape_server' and 'policy phase start' in r[3] and r[0] > t_load]
ends = [r for r in rows if r[1] == 'escape_server' and re.search(r'policy phase (done|abandoned)', r[3]) and r[0] > t_load]
add('8 next real stuck(s) served by the policy', 'yes (operator start + box event)', bool(pol and ends),
    f'{len(pol)} policy-served escape(s): ' + '; '.join(
        f"{e[3].replace('policy phase ', '')}" for e in ends) if pol else 'no policy phase after the load',
    'information only (no success-rate claim): done = the policy phase ended by itself, abandoned = the scripted fallback sweep ran; '
    '"after 0 steps" means the laser already saw a free front (defect D-C), so no motion was commanded')

up2 = cl.get('ingested_leg2')
leg2_ids = re.findall(r'stuck event ([0-9a-f]{8}) spooled', '\n'.join(read('cloud_sync.log', d) for d in dirs[1:]))
add('9 the policy-leg stuck event reaches the cloud', 'yes (second CHARGED, upload, ingestion)', bool(up2), up2[1] if up2 else f'not seen (leg-2 spooled ids: {sorted(set(leg2_ids))})')
scene_logs = ''.join(read('scene_events2.log', d) for d in dirs[1:]) + read('scene_events.log') + ''.join(read('scene_events.log', d) for d in dirs[1:])
removed = re.findall(r'obstacle_removed .*left in the scene: (\d+)', scene_logs)
add('9b trap boxes taken away, none left near the dock', 'yes', bool(removed) and all(n == '0' for n in removed) and 'boxes left in the scene: 0' in scene_logs,
    f'obstacle_removed lines: {len(removed)} (left: {removed}); final check-clean: ' + ('0 left' if 'boxes left in the scene: 0' in scene_logs else 'not seen'))

md = ['| stage | autonomous? | result | evidence | note |', '|---|---|---|---|---|']
md += [f'| {a} | {b} | {c} | {d.replace("|", "/")} | {e.replace("|", "/")} |' for a, b, c, d, e in table]
open(os.path.join(logs, 'demo_verdict.md'), 'w').write('\n'.join(md) + '\n')
with open(os.path.join(logs, 'demo_verdict.csv'), 'w', newline='') as f:
    csv.writer(f).writerows([('stage', 'autonomous', 'result', 'evidence', 'note')] + table)
print('\n'.join(md))
print(f'\ntimeline: {os.path.join(logs, "demo_timeline.csv")} ({len(rows)} rows)')
