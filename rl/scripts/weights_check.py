"""Shows what the robot does with a weights file: the checks of PolicyInference.load and the CHARGED gate (008-R13, R16).

    rl/run.sh python scripts/weights_check.py --run <part of run id> [--tamper]

Loads weights.json of a run with the same class the robot runs (no torch, no SB3), prints what the file says about
itself, and then prints the decision of `LoadGate` for several modes. With --tamper the file is first copied under
rl/runs/tamper_demo/ with one byte changed and the sidecar left alone: the load must be rejected (sha256 mismatch).
Nothing outside rl/runs is written.
"""
import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from escape_rl import runlog  # noqa: E402
from vacuum_coverage.core.escape_policy import LoadGate, PolicyInference  # noqa: E402


def find_weights(part: str) -> Path:
    hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and part in p.name and (p / 'weights.json').exists()]
    if len(hits) != 1:
        raise SystemExit('--run %r matches %d runs with weights' % (part, len(hits)))
    return hits[0] / 'weights.json'


def tampered_copy(src: Path) -> Path:
    out = runlog.RUNS_DIR / 'tamper_demo'
    out.mkdir(parents=True, exist_ok=True)
    dst = out / src.name
    raw = bytearray(src.read_bytes())
    at = raw.index(b'"W"') + 10                    # inside the first weight matrix
    raw[at] = ord('1') if raw[at] != ord('1') else ord('2')
    dst.write_bytes(bytes(raw))
    shutil.copy(str(src) + '.sha256', str(dst) + '.sha256')
    return dst


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--tamper', action='store_true', help='flip one byte of a copy and try to load that')
    args = ap.parse_args(argv)
    path = find_weights(args.run)
    if args.tamper:
        path = tampered_copy(path)
        print('tampered copy: %s' % path)
    raw = path.read_bytes()
    doc = json.loads(raw)
    print('file sha256   %s' % hashlib.sha256(raw).hexdigest())
    print('sidecar       %s' % Path(str(path) + '.sha256').read_text().strip())
    print('run_id        %s   obs_version %s   n_obs %s   n_actions %s' % (doc['run_id'], doc['obs_version'], doc['n_obs'], doc['n_actions']))
    print('layers        %s' % [(len(layer['W']), len(layer['W'][0]), layer['activation']) for layer in doc['layers']])
    policy = PolicyInference()
    ok, reason = policy.load(str(path))
    print('PolicyInference.load -> ok=%s reason=%r' % (ok, reason))
    file_sha = hashlib.sha256(raw).hexdigest()
    for mode, goal in (('CLEANING', False), ('AUTODOCKING', False), ('CHARGING', False), ('CHARGED', True), ('CHARGED', False)):
        print('LoadGate mode=%-11s goal_running=%-5s -> %s' % (mode, goal, LoadGate.decide(mode, goal, None, file_sha)))
    return 0 if ok or args.tamper else 1


if __name__ == '__main__':
    sys.exit(main())
