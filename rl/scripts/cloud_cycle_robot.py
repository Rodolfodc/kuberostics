"""Robot side of the cloud cycle, at library level (no ROS): the real `vacuum_cloud_sync` classes against a live broker and
weights store. Used by the end-to-end check on the local cluster; it is not part of the product.

    PYTHONPATH=src/vacuum_cloud_sync python3 rl/scripts/cloud_cycle_robot.py --host 172.22.0.2 --port 31883 \
        --user robot1 --password-file pw --weights-url http://172.22.0.2:30900/policies/approved/escape_policy.json \
        --policy-path /tmp/p/escape_policy.json --spool-dir /tmp/spool --count 40

Stuck events are synthetic scans of a robot with a blocked front (a wall or a corner within 0.3 m), spooled with
`payload.event_record` and published by `sync_job.run_attempt` only when `SyncGate` says so. The gate is fed the modes
CLEANING, CHARGED, CLEANING: an attempt must start on CHARGED and never on the others. Prints one JSON document.
"""
import argparse
import json
import logging
import math
import random
import sys
import threading
import time
from pathlib import Path

from vacuum_cloud_sync.mqtt_adapter import MqttPublisher
from vacuum_cloud_sync.payload import event_record
from vacuum_cloud_sync.spool import Spool
from vacuum_cloud_sync.sync_gate import SyncGate
from vacuum_cloud_sync.sync_job import run_attempt
from vacuum_cloud_sync.weights import WeightsFetcher, urllib_get

BEAMS = 360
GATE_MODES = ('CLEANING', 'CHARGED', 'CLEANING')
LOG = logging.getLogger('cloud_cycle_robot')


def scan_of_walls(walls, range_max=8.0):
    """Ranges of a 360 degree scan from the origin facing +x; `walls` are (nx, ny, d): the line nx*x + ny*y = d."""
    out = []
    for i in range(BEAMS):
        a = -math.pi + i * 2.0 * math.pi / BEAMS
        cx, cy = math.cos(a), math.sin(a)
        best = math.inf
        for nx, ny, d in walls:
            denom = nx * cx + ny * cy
            if denom > 1e-9 and d / denom > 0.0:
                best = min(best, d / denom)
        out.append(best if best <= range_max else math.inf)
    return out


def random_trap(rng):
    front = rng.uniform(0.10, 0.30)
    walls = [(1.0, 0.0, front)]                                # blocked front
    if rng.random() < 0.7:
        walls.append((0.0, 1.0, rng.uniform(0.25, 0.9)))        # left wall
    if rng.random() < 0.7:
        walls.append((0.0, -1.0, rng.uniform(0.25, 0.9)))       # right wall
    if rng.random() < 0.3:
        walls.append((-1.0, 0.0, rng.uniform(0.4, 1.2)))        # something behind
    return scan_of_walls(walls)


def build_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', required=True)
    ap.add_argument('--port', type=int, default=1883)
    ap.add_argument('--user', default='robot1')
    ap.add_argument('--password-file', required=True)
    ap.add_argument('--weights-url', default='')
    ap.add_argument('--policy-path', required=True)
    ap.add_argument('--spool-dir', required=True)
    ap.add_argument('--count', type=int, default=0)
    ap.add_argument('--seed', type=int, default=1)
    return ap


def spool_events(spool, count, rng, user):
    """Append `count` synthetic stuck events to the spool."""
    scan_meta = {'angle_min': -math.pi, 'angle_increment': 2.0 * math.pi / BEAMS, 'range_max': 8.0}
    for _ in range(count):
        record = event_record(time.time(), rng.choice(('NO_PROGRESS', 'BUMPER')), (0.0, 0.0, 0.0), 'map',
                              scan_meta, random_trap(rng), user, 'myrobot', spooled_at=time.time())
        spool.append(record)


def run_attempt_now(args, password, spool, gate):
    """One sync attempt, as `cloud_sync` would start it; returns the attempt result as a dict."""
    cancel = threading.Event()
    publisher = MqttPublisher(args.host, args.port, f'vacuum/{args.user}/stuck/v1', f'cycle-{args.user}',
                              args.user, password, 5.0, 5.0, cancel)
    fetcher = WeightsFetcher(urllib_get, args.policy_path, 10.0, cancel, logger=LOG.info)
    gate.attempt_started(time.monotonic())
    result = run_attempt(spool, publisher, fetcher, args.weights_url, cancel)
    gate.attempt_finished(time.monotonic())
    return dict(result.__dict__)


def run_gate(args, password, spool, modes=GATE_MODES):
    """Feed the modes to the gate; an attempt runs only when it says `start`. Returns the gate part of the report."""
    gate = SyncGate(60.0)
    report = {'gate': [], 'attempts_started_in': []}
    for mode in modes:
        decision = gate.on_mode(mode, time.monotonic())
        report['gate'].append({'mode': mode, 'decision': decision})
        LOG.info('mode %s -> %s', mode, decision)
        if decision == 'start':
            report['attempt'] = run_attempt_now(args, password, spool, gate)
            report['attempts_started_in'].append(mode)
    return report


def main(argv=None):
    logging.basicConfig(level=logging.INFO, stream=sys.stderr, format='%(levelname)s %(message)s')
    args = build_parser().parse_args(argv)
    password = Path(args.password_file).read_text(encoding='utf-8').strip()
    spool = Spool(args.spool_dir.rstrip('/') + '/stuck_spool.jsonl', 500)
    spool_events(spool, args.count, random.Random(args.seed), args.user)
    report = {'spooled': spool.size}
    report.update(run_gate(args, password, spool))
    report['spool_left'] = spool.size
    print(json.dumps(report))
    return 0


if __name__ == '__main__':
    sys.exit(main())
