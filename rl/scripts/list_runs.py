#!/usr/bin/env python3
"""Prints the run registry (rl/runs/index.csv) and compares runs. Standard library only: runs on the host or in the image.

    python3 rl/scripts/list_runs.py                       # the registry, newest last
    python3 rl/scripts/list_runs.py --show <run_id>       # one run: record, config, eval curve, test evaluations
    python3 rl/scripts/list_runs.py --compare <a> <b> ... # side by side: what differs in the config and how they ended
A run id may be given as any unique part of it (for example the seed and hash: `s1_ed5908`).
"""
import argparse
import csv
import json
import os
import sys
from pathlib import Path

RUNS = Path(os.environ.get('RL_RUNS_DIR', Path(__file__).resolve().parents[1] / 'runs'))
SHOW = [('run_id', 'run_id'), ('status', 'status'), ('steps', 'steps'), ('final_val_success', 'val'),
        ('final_val_corner', 'corner'), ('final_val_leg', 'leg'), ('final_val_gap', 'gap'), ('final_val_wall', 'wall'),
        ('best_val_success', 'best'), ('wall_time_s', 'wall_s'), ('config_hash', 'cfg'), ('git_sha', 'git')]


def read_csv(path):
    if not Path(path).exists():
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def fmt(v):
    try:
        f = float(v)
        return '%.3f' % f if abs(f) < 1000 and not float(v).is_integer() else '%d' % f
    except (TypeError, ValueError):
        return str(v)


def table(rows, cols):
    cells = [[h for _, h in cols]] + [[fmt(r.get(k, '')) for k, _ in cols] for r in rows]
    widths = [max(len(c[i]) for c in cells) for i in range(len(cols))]
    return '\n'.join('  '.join(c.ljust(w) for c, w in zip(row, widths)).rstrip() for row in cells)


def resolve(part):
    ids = [r['run_id'] for r in read_csv(RUNS / 'index.csv')] or sorted(p.name for p in RUNS.iterdir() if p.is_dir())
    hits = [i for i in ids if part in i]
    if len(hits) != 1:
        sys.exit('run id %r matches %d runs: %s' % (part, len(hits), hits))
    return hits[0]


def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        out.update(flatten(v, prefix + k + '.') if isinstance(v, dict) else {prefix + k: v})
    return out


def load_run(run_id):
    d = RUNS / run_id
    j = lambda n: json.loads((d / n).read_text()) if (d / n).exists() else {}
    return {'id': run_id, 'record': j('record.json'), 'summary': j('summary.json'),
            'cfg': flatten(j('configs/effective_train_config.json')), 'eval': read_csv(d / 'eval.csv'),
            'test': sorted(d.glob('test_eval_*.json'))}


def cmd_show(part):
    r = load_run(resolve(part))
    rec, s = r['record'], r['summary']
    print('run      ', r['id'])
    print('status   ', s.get('status'), '| steps', s.get('steps'), '| wall %ss' % s.get('wall_time_s'),
          '| %s steps/s' % s.get('steps_per_s'))
    print('git      ', rec.get('git_sha'), '(modified files %s)' % rec.get('git_dirty_files'))
    print('config   ', rec.get('config_hash'), '| seeds', json.dumps(rec.get('seeds')))
    print('versions ', json.dumps(rec.get('versions')))
    print('command  ', ' '.join(rec.get('command', [])))
    print('parity   ', s.get('parity'))
    print('\nvalidation curve (policy phase, validation seeds):')
    cols = [('timesteps', 'steps'), ('success_rate', 'succ'), ('success_corner', 'corner'), ('success_leg', 'leg'),
            ('success_gap', 'gap'), ('success_wall', 'wall'), ('time_median_s', 'med_t'), ('contacts_mean', 'contacts'),
            ('free_after_rate', 'free_after'), ('is_best', 'best')]
    print(table(r['eval'], cols))
    for t in r['test']:
        print('\ntest evaluation', t.name)
        print(json.dumps(json.loads(t.read_text()).get('summary', {}), indent=1)[:2000])
    print('\nfiles:', *sorted(p.name for p in (RUNS / r['id']).iterdir()))


def cmd_compare(parts):
    runs = [load_run(resolve(p)) for p in parts]
    print(table([{**r['summary'].get('final_val', {}), 'run_id': r['id'], 'steps': r['summary'].get('steps'),
                  'best_val_success': r['summary'].get('best_val_success'), 'wall_time_s': r['summary'].get('wall_time_s'),
                  'status': r['summary'].get('status'), 'final_val_success': r['summary'].get('final_val', {}).get('all'),
                  'final_val_corner': r['summary'].get('final_val', {}).get('corner'),
                  'final_val_leg': r['summary'].get('final_val', {}).get('leg'),
                  'final_val_gap': r['summary'].get('final_val', {}).get('gap'),
                  'final_val_wall': r['summary'].get('final_val', {}).get('wall'),
                  'config_hash': r['record'].get('config_hash', '')[:12], 'git_sha': r['record'].get('git_sha', '')[:12]}
                 for r in runs], SHOW))
    keys = sorted(set().union(*[r['cfg'].keys() for r in runs]))
    diff = [k for k in keys if len({json.dumps(r['cfg'].get(k)) for r in runs}) > 1]
    print('\nconfig keys that differ:' + ('' if diff else ' none'))
    for k in diff:
        print('  %-32s %s' % (k, ' | '.join(json.dumps(r['cfg'].get(k)) for r in runs)))
    print('\nlast validation point of each run:')
    for r in runs:
        if r['eval']:
            e = r['eval'][-1]
            print('  %s  steps %s  succ %s  median_t %s  contacts %s  free_after %s' % (
                r['id'], e['timesteps'], fmt(e['success_rate']), fmt(e['time_median_s']), fmt(e['contacts_mean']),
                fmt(e['free_after_rate'])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--show')
    ap.add_argument('--compare', nargs='+')
    a = ap.parse_args()
    if a.show:
        cmd_show(a.show)
    elif a.compare:
        cmd_compare(a.compare)
    else:
        rows = read_csv(RUNS / 'index.csv')
        print(table(rows, SHOW) if rows else 'no runs in %s' % RUNS)


if __name__ == '__main__':
    main()
