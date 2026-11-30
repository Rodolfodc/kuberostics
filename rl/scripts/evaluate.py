"""Compares the learned policy with EscapeScript on the same held-out seeds, per class (008-R20).

    rl/run.sh python scripts/evaluate.py --run <run_id> [--run <run_id2> ...] [--per-class 250] [--split test]
    rl/run.sh python scripts/evaluate.py --weights path/to/weights.json ...
    scripts/evaluate.py --watch <weights.json or part of a run id> [--episodes N] [--class corner] [--fps F]   # window, no tables
    scripts/evaluate.py --run <id> --render [--render-every N]       # the same tables, one episode in N shown in a window

The window is optional and off by default (needs pygame and a display, see rl/README.md, "Watching the robot"); with
--render the episodes run one after the other in this process instead of in the worker pool. Results do not change.

Configurations, all on identical episodes (the episode seed fixes class, layout and every random draw):
  script_primary   EscapeScript, primary phase only (5 s)
  script_full      EscapeScript, primary then fallback (16.5 s)
  spin_baseline    always "turn left" for 5 s: shows how much of a result is just spinning in place
  policy           the exported weights through PolicyInference (the code the robot runs), policy phase only (5 s)
  policy_fallback  the policy for 5 s, then the scripted fallback sweep (16.5 s): what the node runs
Writes rl/runs/eval/<stamp>_<tag>/ with episodes.csv, summary.csv, report.md, and test_eval_<stamp>.json in each run.
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np
import yaml

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from escape_rl import runlog  # noqa: E402
from escape_rl.agents import run_policy, run_script  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, config_hash, load_env_config  # noqa: E402
from escape_rl.evaluation import CLASS_ORDER, by_class  # noqa: E402
from escape_rl.export import parity  # noqa: E402
from escape_rl.robot import DEFAULT_PATH as ROBOT_PATH, load_robot  # noqa: E402
from escape_rl.render import require_window  # noqa: E402
from escape_rl.viewer import EpisodeGate, watch  # noqa: E402
from vacuum_coverage.core.escape_policy import PolicyInference  # noqa: E402

FIXED = ('script_primary', 'script_full', 'spin_baseline')
# Like against like: the policy alone against the primary phase, the node sequence against the full script (same budget).
PAIRS = (('policy', 'script_primary'), ('policy_fallback', 'script_full'))
_STATE = {}


def _init(split, overrides, render_fps=None):
    import dataclasses
    robot = dataclasses.replace(load_robot(), **overrides)
    mode = None if render_fps is None else 'human'        # the window exists only when --render asked for it
    _STATE['env'] = EscapeEnv2D(split, load_env_config(), robot, render_mode=mode, render_fps=render_fps)
    _STATE['policies'] = {}


def _policy(path):
    if path not in _STATE['policies']:
        p = PolicyInference()
        ok, reason = p.load(path)
        if not ok:
            raise SystemExit('weights %s rejected: %s' % (path, reason))
        _STATE['policies'][path] = p
    return _STATE['policies'][path]


def _episode(job):
    config, weights, seed = job
    env = _STATE['env']
    if config == 'script_primary':
        r = run_script(env, seed, full=False)
    elif config == 'script_full':
        r = run_script(env, seed, full=True)
    elif config == 'spin_baseline':
        r = run_policy(env, seed, lambda obs: 2, fallback=False)
        r['agent'] = 'spin_baseline'
    else:
        r = run_policy(env, seed, _policy(weights).act, fallback=(config == 'policy_fallback'))
    r['config'], r['weights'] = config, weights
    return r


def _run_with_window(jobs, args, overrides):
    """Same episodes as the pool, one after the other here, showing one in every `--render-every` in a window."""
    _init(args.split, overrides, render_fps=args.fps)
    env, gate, rows = _STATE['env'], EpisodeGate(args.render_every), []
    try:
        for job in jobs:
            env.render_enabled = gate.update(1) and not env.render_closed
            env.hud_note = '%s %s' % (job[0], Path(job[1]).parent.name[-20:] if job[1] else '')
            rows.append(_episode(job))
            env.render_pause(0.5 if env.render_enabled else 0.0)
    finally:
        env.close()
    return rows


def _find_weights(part):
    """A path to a weights file, or a part of a run id that matches exactly one run with weights."""
    if Path(part).is_file():
        return str(Path(part).resolve())
    hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and part in p.name and (p / 'weights.json').exists()]
    if len(hits) != 1:
        raise SystemExit('--watch %r is not a file and matches %d runs with weights' % (part, len(hits)))
    return str(hits[0] / 'weights.json')


def _watch(args) -> int:
    rows = watch(_find_weights(args.watch), args.split, args.first, args.episodes, args.cls, args.with_fallback, args.fps)
    ok = sum(1 for r in rows if r['success'])
    print('%d of %d episodes escaped' % (ok, len(rows)))
    return 0


def _fmt(x, pct=False):
    if isinstance(x, float) and math.isnan(x):
        return '-'
    return '%.1f%%' % (100 * x) if pct else ('%.2f' % x if isinstance(x, float) else str(x))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', action='append', default=[], help='run id (or unique part) whose weights.json is evaluated')
    ap.add_argument('--weights', action='append', default=[])
    ap.add_argument('--split', default='test', choices=['train', 'val', 'test'])
    ap.add_argument('--per-class', type=int, default=250, help='episodes per class (the test range holds 250)')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--footprint-offset-x', type=float, help='override robot.yaml footprint.offset_x_m (Q-18 sensitivity)')
    ap.add_argument('--tag', default='')
    ap.add_argument('--render', action='store_true', help='show episodes in a window (off by default; runs in-process)')
    ap.add_argument('--render-every', type=int, default=1, help='with --render: show one episode in every N')
    ap.add_argument('--fps', type=float, default=30.0, help='frame-rate cap of the window (10 is real time, 0 is uncapped)')
    ap.add_argument('--watch', metavar='POLICY', help='replay a saved policy (weights.json or part of a run id) in a window and exit')
    ap.add_argument('--episodes', type=int, default=10, help='with --watch: episodes to show (0: until the window closes)')
    ap.add_argument('--class', dest='cls', choices=['corner', 'leg', 'gap', 'wall'], help='with --watch: only this class')
    ap.add_argument('--first', type=int, default=0, help='with --watch: skip this many seeds of the split')
    ap.add_argument('--with-fallback', action='store_true', help='with --watch: then run the scripted fallback, as the node does')
    args = ap.parse_args(argv)
    if args.render or args.watch:
        require_window()
    if args.watch:
        return _watch(args)

    weights = list(args.weights)
    for part in args.run:
        hits = [p for p in runlog.RUNS_DIR.iterdir() if p.is_dir() and part in p.name and (p / 'weights.json').exists()]
        if len(hits) != 1:
            raise SystemExit('run %r matches %d runs with weights' % (part, len(hits)))
        weights.append(str(hits[0] / 'weights.json'))
    env_cfg = load_env_config()
    lo, hi = env_cfg['seeds'][args.split]
    seeds = [s for c in range(4) for s in range(lo, hi + 1) if s % 4 == c][:0]
    per = {c: [s for s in range(lo, hi + 1) if s % 4 == i][:args.per_class] for i, c in enumerate(env_cfg['classes'])}
    seeds = [s for c in per for s in per[c]]
    # The world a run trained in is part of its record: evaluate in the same world unless a cross-check is asked for.
    recorded = []
    for w in weights:
        rec = Path(w).parent / 'record.json'
        recorded.append(json.loads(rec.read_text()).get('robot_overrides', {}) if rec.exists() else {})
    if any(r != recorded[0] for r in recorded):
        raise SystemExit('the runs were trained with different robot overrides %s: evaluate them in separate calls' % recorded)
    trained_with = recorded[0] if recorded else {}
    overrides = dict(trained_with)
    if args.footprint_offset_x is not None:
        overrides['footprint_offset_x_m'] = args.footprint_offset_x
    cross = bool(weights) and overrides != trained_with
    configs = list(FIXED) + ([c for c in ('policy', 'policy_fallback')] if weights else [])
    jobs = [(c, w, s) for c in configs for w in (weights if c.startswith('policy') else [''])
            for s in seeds]

    t0 = time.time()
    print('evaluating %d episodes (%d seeds x %d runs) on the %s split, %d workers' % (
        len(jobs), len(seeds), max(1, len(weights)), args.split, args.workers), flush=True)
    if args.render:
        rows = _run_with_window(jobs, args, overrides)
    else:
        with mp.get_context('spawn').Pool(args.workers, initializer=_init, initargs=(args.split, overrides)) as pool:
            rows = pool.map(_episode, jobs, chunksize=20)
    wall = time.time() - t0

    stamp = time.strftime('%Y%m%d-%H%M%S')
    out = runlog.RUNS_DIR / 'eval' / ('%s_%s' % (stamp, args.tag or args.split))
    out.mkdir(parents=True, exist_ok=True)
    cols = ['config', 'weights', 'cls', 'episode_seed', 'success', 'time_to_success_s', 'truncated', 'contacts', 'free_after',
            'free_ahead_m', 'steps', 'travelled_m', 'start_retries', 'start_trivial', 'script_success', 'script_phase',
            'policy_error', 'p_tau_s', 'p_k_lin', 'p_k_ang', 'p_sigma_m', 'p_p_drop', 'p_delay_steps', 'p_odom_sigma']
    with open(out / 'episodes.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)

    groups = {}
    for r in rows:
        groups.setdefault((r['config'], r['weights']), []).append(r)
    summ_cols = ['config', 'weights', 'cls', 'n', 'success_rate', 'success_lo', 'success_hi', 'time_median_s', 'time_p90_s',
                 'truncation_rate', 'contacts_mean', 'free_after_rate', 'free_ahead_median_m', 'policy_errors']
    summary = {}
    with open(out / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=summ_cols)
        w.writeheader()
        for (cfgname, wpath), rs in groups.items():
            agg = by_class(rs)
            summary[(cfgname, wpath)] = agg
            for cls, d in agg.items():
                w.writerow({'config': cfgname, 'weights': wpath, 'cls': cls, **d})

    run_ids = {w: Path(w).parent.name for w in weights}
    meta = {'stamp': stamp, 'split': args.split, 'per_class': args.per_class, 'seeds': [lo, hi], 'footprint_overrides': overrides, 'trained_with_overrides': trained_with, 'cross_evaluation': cross,
            'config_hash': config_hash(env_cfg), 'git_sha': runlog.git_info()['git_sha'], 'wall_s': round(wall, 1),
            'weights': run_ids, 'versions': runlog.package_versions()}
    (out / 'meta.json').write_text(json.dumps(meta, indent=2))
    report = build_report(summary, rows, weights, run_ids, meta)
    (out / 'report.md').write_text(report)
    for wpath in weights:
        d = Path(wpath).parent
        (d / ('test_eval_%s.json' % stamp)).write_text(json.dumps({
            'summary': {c: {k: v for k, v in summary[(c, wpath if c.startswith('policy') else '')]['all'].items()} for c in configs},
            'meta': meta, 'report': str(out / 'report.md')}, indent=1, default=float))
    print(report)
    print('written to', out, '(%.0f s)' % wall)
    return 0


def paired(rows, a, b, wpath):
    """Counts of episodes where only `a`, only `b`, both or neither succeeded (same seeds)."""
    ra = {r['episode_seed']: r['success'] for r in rows if r['config'] == a and r['weights'] == (wpath if a.startswith('policy') else '')}
    rb = {r['episode_seed']: r['success'] for r in rows if r['config'] == b and r['weights'] == (wpath if b.startswith('policy') else '')}
    both = sum(1 for s in ra if ra[s] and rb.get(s)); only_a = sum(1 for s in ra if ra[s] and not rb.get(s))
    only_b = sum(1 for s in ra if not ra[s] and rb.get(s)); none = len(ra) - both - only_a - only_b
    return both, only_a, only_b, none


def _paired_table(rows, weights, run_ids, agent, reference) -> list:
    """Markdown lines: per run, how many episodes `agent` and `reference` solve together, alone or not at all."""
    lines = ['', '## Paired: `%s` against `%s` (same seeds)' % (agent, reference), '',
             '| run | both ok | only %s | only %s | neither |' % (agent, reference), '|---|---|---|---|---|']
    for w in weights:
        counts = paired(rows, agent, reference, w)
        lines.append('| %s | %d | %d | %d | %d |' % ((run_ids[w].split('_', 1)[-1],) + counts))
    return lines


def build_report(summary, rows, weights, run_ids, meta) -> str:
    L = ['# Escape evaluation, %s split' % meta['split'], '',
         'Seeds %s..%s, %d per class, same episodes for every configuration. Config hash `%s`, git `%s`, footprint overrides %s. '
         'Success = front clearance >= 0.40 m (the node rule). Times are for successful episodes. `free_after` = a straight '
         '0.30 m advance from the end pose touches nothing (008-R07). The scripted rows use the same footprint as the table.%s' % (
             meta['seeds'][0], meta['seeds'][1], meta['per_class'], meta['config_hash'][:12], meta['git_sha'][:12],
             meta['footprint_overrides'] or 'none (disc on the axle centre)',
             ' CROSS-CHECK: the policy was trained with %s and is evaluated here with %s.' % (
                 meta['trained_with_overrides'] or 'the default footprint', meta['footprint_overrides']) if meta['cross_evaluation'] else ''), '']
    head = '| config | run | ' + ' | '.join(CLASS_ORDER) + ' | **all** (95% CI) | median s | p90 s | trunc | contacts | free_after | ahead m |'
    L += [head, '|' + '---|' * (head.count('|') - 1)]
    for (cfgname, wpath), agg in summary.items():
        a = agg['all']
        L.append('| %s | %s | %s | **%s** (%s to %s) | %s | %s | %s | %s | %s | %s |' % (
            cfgname, run_ids.get(wpath, '-').split('_', 1)[-1], ' | '.join(_fmt(agg[c]['success_rate'], True) if c in agg else '-' for c in CLASS_ORDER),
            _fmt(a['success_rate'], True), _fmt(a['success_lo'], True), _fmt(a['success_hi'], True),
            _fmt(a['time_median_s']), _fmt(a['time_p90_s']), _fmt(a['truncation_rate'], True), _fmt(a['contacts_mean']),
            _fmt(a['free_after_rate'], True), _fmt(a['free_ahead_median_m'])))
    if len(weights) > 1:
        L += ['', '## Spread over %d training runs (policy phase, all classes)' % len(weights), '']
        for c in ('policy', 'policy_fallback'):
            v = [summary[(c, w)]['all']['success_rate'] for w in weights]
            L.append('- %s: mean %.1f%%, min %.1f%%, max %.1f%%' % (c, 100 * np.mean(v), 100 * min(v), 100 * max(v)))
    if weights:
        for agent, reference in PAIRS:
            L += _paired_table(rows, weights, run_ids, agent, reference)
        L += ['', '## Go/no-go check of 008-R23 (2D only)', '']
        sp = summary[('script_primary', '')]['all']
        spin = summary[('spin_baseline', '')]['all']
        L.append('Reference: always turning left (no learning) reaches %.1f%% success with free_after %.1f%%; `script_full` reaches %.1f%%. '
                 'A policy that does not clearly beat the spin does not show that it learned more than turning in place.' % (
                     100 * spin['success_rate'], 100 * spin['free_after_rate'], 100 * summary[('script_full', '')]['all']['success_rate']))
        L.append('')
        for w in weights:
            pol = summary[('policy', w)]['all']
            g = Path(w).parent / 'golden.json'
            par = parity(w, g) if g.exists() else None
            ok_succ = pol['success_rate'] >= sp['success_rate']
            ok_free = pol['free_after_rate'] >= sp['free_after_rate']
            ok_par = bool(par and par['ok'])
            L.append('- %s: success %.1f%% vs script primary %.1f%% -> %s; free_after %.1f%% vs %.1f%% -> %s; parity %s -> %s. '
                     'Mechanical outcome of the rule, not a go/no-go verdict (see the reference line and the run count): **%s**' % (
                         run_ids[w].split('_', 1)[-1], 100 * pol['success_rate'], 100 * sp['success_rate'], 'ok' if ok_succ else 'FAIL',
                         100 * pol['free_after_rate'], 100 * sp['free_after_rate'], 'ok' if ok_free else 'FAIL',
                         par and {k: par[k] for k in ('max_logit_error', 'argmax_agree', 'argmax_checked')}, 'ok' if ok_par else 'FAIL',
                         'PASS' if ok_succ and ok_free and ok_par else 'FAIL'))
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    sys.exit(main())
