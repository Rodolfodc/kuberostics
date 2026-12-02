#!/usr/bin/env python3
"""Local-only (Art. V). Host-side driver of one supervisor-driven docking cycle on the stack of dock_run_stack.sh
(container simdock-jazzy, started with dock_run_restart.sh). It starts `dock_run_goal.py watch` in the container, sends
`start`, waits for the battery interrupt, the dock, CHARGING and CHARGED, then sends the closing `start` (undock).

  dock_cycle_run.py LABEL [--variant plain|stop|battery] [--watch-s 600]

  plain    closing `start`, then wait for the undock to finish.
  stop     closing `start`, then `stop` --stop-after seconds later (the case that stranded the robot 0.19 m out).
  battery  closing `start` sent --battery-after seconds after CHARGING began, while the battery is still near the 0.50
           threshold, so the battery interrupt falls inside the undock.

Prints the state events with wall time. Raw log: /ws/log_run/LABEL.jsonl in the container (copy it out before removing it)."""
import argparse
import json
import subprocess
import time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('label')
ap.add_argument('--variant', default='plain', choices=['plain', 'stop', 'battery'])
ap.add_argument('--watch-s', type=float, default=600.0)
ap.add_argument('--stop-after', type=float, default=4.0)
ap.add_argument('--battery-after', type=float, default=2.0)
ap.add_argument('--tail-s', type=float, default=150.0, help='wall seconds to keep watching after the closing start')
a = ap.parse_args()

SRC = 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; '
GOAL = 'python3 /repo/tools/sim_bench/dock_run_goal.py '


def exec_(cmd, detach=False, timeout=120):
    args = ['docker', 'exec'] + (['-d'] if detach else []) + ['simdock-jazzy', 'bash', '-c', SRC + cmd]
    return subprocess.run(args, capture_output=True, text=True, timeout=timeout).stdout


def command(name):
    t = time.time()
    out = exec_(GOAL + f'start_stop --command {name}')
    print(f'[{time.time() - t0:6.1f}] sent {name}: {out.strip()[:120]}', flush=True)


KEEP = ('mode', 'submode', 'charging', 'dock_status', 'undock_status', 'lock_stop', 'stuck', 'goal_accepted')


def events():
    raw = exec_(f'cat /ws/log_run/{a.label}.jsonl 2>/dev/null')
    out = []
    for line in raw.splitlines():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if r.get('event') in KEEP:
            out.append(r)
    return out


def seen(evs, kind, pred):
    return [e for e in evs if e['event'] == kind and pred(str(e.get('value')))]


exec_(GOAL + f'watch --label {a.label} --timeout {a.watch_s}', detach=True)
t0 = time.time()
time.sleep(14)
command('start')
printed = 0
closing = None          # wall time of the closing start
step = 'wait_charged'
sent_stop = False
flip_wall = None
deadline = time.time() + a.watch_s - 20
while time.time() < deadline:
    time.sleep(3)
    evs = events()
    for e in evs[printed:]:
        print(f"[{e['t']:6.1f}] {e['event']:14s} {e.get('value')} d={e.get('sensor_d')} {e.get('reason', '')}", flush=True)
    printed = len(evs)
    now = time.time() - t0
    if step == 'wait_charged':
        auto = seen(evs, 'mode', lambda v: v == 'AUTODOCKING')
        flip = seen(evs, 'charging', lambda v: v == 'True')
        charged = [e for e in seen(evs, 'mode', lambda v: v == 'CHARGED') if auto and e['t'] > auto[0]['t']]
        if flip and flip_wall is None:
            flip_wall = time.time()
        if a.variant == 'battery' and flip_wall is not None and time.time() - flip_wall >= a.battery_after:
            command('start')
            closing, step = now, 'tail'
        elif charged:
            time.sleep(6)       # let CHARGED settle
            command('start')
            closing, step = time.time() - t0, 'tail'
    elif step == 'tail':
        if a.variant == 'stop' and not sent_stop and time.time() - t0 - closing >= a.stop_after:
            command('stop')
            sent_stop = True
        if time.time() - t0 - closing >= a.tail_s:
            break
print('end of driver', flush=True)
