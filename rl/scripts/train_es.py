"""Fine-tunes a PPO actor with an evolution strategy on the argmax success of the escape (escape_rl/es.py).

    rl/run.sh python scripts/train_es.py --config configs/es_base_link.yaml [--seed N] [--init <part of run id>] [--generations N]

It starts from the best checkpoint of a recorded PPO run in the same world and writes the same run directory as
train.py (record, eval.csv, checkpoints/best_model.zip, weights.json + sha256, golden.json, summary, index), so
evaluate.py and action_histogram.py work on it. Candidates are scored on train seeds; the kept policy is the one with
the best validation success. Test seeds take no part in scoring or selection; as in train.py, test-seed episodes only
supply the observations of golden.json (008-R12).

A run stops at `generations` or after `max_minutes`, whichever comes first. The time cap depends on the machine, so to
repeat a run pass `--generations` with the count it reached: that drops the time cap.
"""
import argparse
import dataclasses
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np
import torch
import yaml

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

from escape_rl import es, runlog  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, config_hash  # noqa: E402
from escape_rl.evaluation import CLASS_ORDER  # noqa: E402
from escape_rl.export import collect_observations, export_weights, parity, write_golden  # noqa: E402
from escape_rl.robot import load_robot  # noqa: E402

EVAL_COLUMNS = ['generation', 'wall_s', 'success_rate', 'success_corner', 'success_leg', 'success_gap',
                'success_wall', 'time_median_s', 'train_score', 'is_best']
_WORKER = {}


def _init_worker(env_cfg, robot, shapes):
    _WORKER['envs'] = {s: EscapeEnv2D(s, env_cfg, robot) for s in ('train', 'val')}
    _WORKER['shapes'] = shapes


def run_episode(env, layers, seed):
    """One greedy episode of the policy phase: (success, time to success or None, class)."""
    obs, info = env.reset(options={'episode_seed': int(seed)})
    done = False
    while not done:
        obs, _, terminated, truncated, info = env.step(es.greedy_action(layers, obs))
        done = terminated or truncated
    return bool(info['success']), info['time_to_success_s'], info['cls']


def _score(job):
    """Mean score of a candidate over its train seeds: 1 per escape, plus up to `time_bonus` for a fast one.

    `deadline` (epoch seconds or None) is checked before every episode; once it has passed the candidate is abandoned and
    the score is None, so that a generation ends within one episode of the time cap."""
    vector, seeds, time_bonus, deadline = job
    env = _WORKER['envs']['train']
    layers = es.unflatten(vector, _WORKER['shapes'])
    total = 0.0
    for seed in seeds:
        if deadline is not None and time.time() >= deadline:
            return None
        ok, t, _ = run_episode(env, layers, seed)
        if ok:
            total += 1.0 + time_bonus * (1.0 - t / env.robot.primary_budget_s)
    return total / len(seeds)


def complete_scores(scores):
    """The scores of a generation, or None when the deadline abandoned any candidate: a partial generation is not told."""
    return None if any(s is None for s in scores) else scores


def _validate(job):
    vector, seeds = job
    env = _WORKER['envs']['val']
    layers = es.unflatten(vector, _WORKER['shapes'])
    return [run_episode(env, layers, s) for s in seeds]


def draw_seeds(rng, seed_range, class_names, class_weights, n):
    """`n` train seeds, each class taking its share of `class_weights` (a seed's class is `seed % len(classes)`)."""
    w = np.asarray([class_weights[c] for c in class_names], dtype=np.float64)
    counts = np.floor(n * w / w.sum()).astype(int)
    counts[:n - counts.sum()] += 1
    lo, hi = seed_range
    out = []
    for index, count in enumerate(counts):
        first = lo + (index - lo) % len(class_names)
        pool = np.arange(first, hi + 1, len(class_names))
        out += rng.choice(pool, size=count, replace=False).tolist()
    return out


def finished(generation: int, elapsed_s: float, strategy_cfg: dict) -> bool:
    """True once the generation count is reached or, when there is a time cap, the time is up."""
    cap_min = strategy_cfg.get('max_minutes')
    return generation >= strategy_cfg['generations'] or (cap_min is not None and elapsed_s >= 60.0 * cap_min)


def validation_result(pool, vector, seeds, workers) -> dict:
    rows = [r for part in pool.map(_validate, [(vector, seeds[i::workers]) for i in range(workers)]) for r in part]
    res = {'success_rate': float(np.mean([ok for ok, _, _ in rows])),
           'time_median_s': float(np.median([t for ok, t, _ in rows if ok] or [np.inf]))}
    for c in CLASS_ORDER:
        res['success_%s' % c] = float(np.mean([ok for ok, _, cls in rows if cls == c]))
    return res


def actor_modules(model):
    return [model.policy.mlp_extractor.policy_net[0], model.policy.mlp_extractor.policy_net[2], model.policy.action_net]


def read_actor(model):
    return es.flatten([(m.weight.detach().numpy().copy(), m.bias.detach().numpy().copy()) for m in actor_modules(model)])


def write_actor(model, vector, shapes) -> None:
    with torch.no_grad():
        for module, (w, b) in zip(actor_modules(model), es.unflatten(vector, shapes)):
            module.weight.copy_(torch.as_tensor(np.array(w)))
            module.bias.copy_(torch.as_tensor(np.array(b)))


def find_init(part: str) -> Path:
    hits = [p for p in runlog.RUNS_DIR.iterdir()
            if p.is_dir() and part in p.name and (p / 'checkpoints' / 'best_model.zip').exists()]
    if len(hits) != 1:
        raise SystemExit('init %r matches %d runs with a best checkpoint' % (part, len(hits)))
    return hits[0]


def save_best(run, model, env_cfg, robot, git, chash, golden_rows, seed) -> dict:
    """Checkpoint, weights, golden vectors and parity of the current best, so an interrupted run keeps them."""
    model.save(str(run.path / 'checkpoints' / 'best_model'))
    sha = export_weights(model, run.path / 'weights.json', run.run_id, git['git_sha'], chash)
    env = EscapeEnv2D('test', env_cfg, robot)      # 008-R12: the parity rows come from test-seed episodes
    act = lambda o: int(model.predict(o, deterministic=True)[0])
    obs = collect_observations(env, act, golden_rows, range(20000, 20400), np.random.default_rng(seed))
    golden = write_golden(model, run.path / 'golden.json', obs)
    return {'weights_sha256': sha, 'golden': golden, 'parity': parity(run.path / 'weights.json', run.path / 'golden.json')}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=str(RL / 'configs' / 'es_base_link.yaml'))
    ap.add_argument('--seed', type=int)
    ap.add_argument('--init', help='part of the id of the PPO run to start from (overrides the config)')
    ap.add_argument('--generations', type=int, help='stop exactly there, ignoring max_minutes (to repeat a run)')
    args = ap.parse_args(argv)
    from stable_baselines3 import PPO

    cfg_path = Path(args.config).resolve()
    cfg = yaml.safe_load(cfg_path.read_text())
    if args.seed is not None:
        cfg['seed'] = args.seed
    if args.init:
        cfg['init_run'] = args.init
    if args.generations is not None:
        cfg['es'].update({'generations': args.generations, 'max_minutes': None})
    init = find_init(cfg['init_run'])
    cfg['init_run'] = init.name
    env_path = (cfg_path.parent / cfg['env_config']).resolve()
    robot_path = (cfg_path.parent / cfg['robot_config']).resolve()
    env_cfg = yaml.safe_load(env_path.read_text())
    robot = dataclasses.replace(load_robot(robot_path), **cfg.get('robot_overrides', {}))
    chash = runlog.hashlib.sha256((config_hash(env_cfg, robot_path) + yaml.safe_dump(cfg, sort_keys=True)).encode()).hexdigest()
    seed, k, workers = int(cfg['seed']), cfg['es'], int(cfg['workers'])
    run = runlog.RunDir(runlog.make_run_id(cfg['name'], seed, chash))
    for p in (cfg_path, env_path, robot_path):
        run.copy_config(p)
    run.write_json('configs/effective_train_config.json', cfg)
    git = runlog.git_info()
    run.write_json('record.json', {
        'run_id': run.run_id, 'name': cfg['name'], 'algo': cfg['algo'], 'seed': seed, 'config_hash': chash,
        'command': sys.argv, 'started': time.strftime('%Y-%m-%dT%H:%M:%S'), 'versions': runlog.package_versions(),
        'robot_overrides': cfg.get('robot_overrides', {}), 'init_run': init.name,
        'seeds': {'strategy': seed, 'splits': env_cfg['seeds'], 'validation_episodes': cfg['evaluation']['episodes']}, **git})
    print('run %s from %s' % (run.run_id, init.name), flush=True)

    torch.set_num_threads(1)
    model = PPO.load(str(init / 'checkpoints' / 'best_model.zip'), device='cpu')
    theta, shapes = read_actor(model)
    rng = np.random.default_rng(seed)
    strategy = es.EvolutionStrategy(theta, k['sigma'], k['learning_rate'], k['pairs'], rng, k.get('weight_decay', 0.0))
    ev = cfg['evaluation']
    val_seeds = list(range(env_cfg['seeds']['val'][0], env_cfg['seeds']['val'][0] + ev['episodes']))
    t0, best, saved, generation, status, steps_done = time.time(), None, {}, 0, 'completed', 0
    deadline = None if k.get('max_minutes') is None else t0 + 60.0 * k['max_minutes']
    dropped = False        # the time cap hit inside a generation: it was discarded, the last told theta is validated

    with mp.get_context('spawn').Pool(workers, initializer=_init_worker, initargs=(env_cfg, robot, shapes)) as pool:
        score = float('nan')
        while True:
            last = dropped or finished(generation, time.time() - t0, k)
            if generation % ev['every_generations'] == 0 or last:
                res = validation_result(pool, strategy.theta, val_seeds, workers)
                key = (res['success_rate'], -res['time_median_s'])
                is_best = best is None or key > best[0]
                if is_best:
                    best = (key, res, generation)
                    write_actor(model, strategy.theta, shapes)
                    saved = save_best(run, model, env_cfg, robot, git, chash, cfg['golden_rows'], seed)
                run.append_csv('eval.csv', EVAL_COLUMNS, {'generation': generation, 'wall_s': round(time.time() - t0, 1),
                                                          'train_score': score, 'is_best': int(is_best), **res})
                print('[eval] gen=%d val=%.3f %s train_score=%.3f%s' % (
                    generation, res['success_rate'], {c: round(res['success_%s' % c], 2) for c in CLASS_ORDER}, score,
                    ' *best*' if is_best else ''), flush=True)
            if last:
                break
            candidates = strategy.ask()
            seeds = draw_seeds(rng, env_cfg['seeds']['train'], env_cfg['classes'], k['class_weights'], k['episodes'])
            scores = complete_scores(pool.map(_score, [(c, seeds, k['time_bonus'], deadline) for c in candidates], chunksize=1))
            if scores is None:
                dropped = True
                print('[es] time cap inside generation %d: dropped, not applied' % generation, flush=True)
                continue
            strategy.tell(scores)
            score = float(np.mean(scores))
            steps_done += len(candidates) * len(seeds)
            generation += 1

    _, res, best_gen = best
    wall = time.time() - t0
    summary = {'run_id': run.run_id, 'status': status, 'generations': generation, 'episodes': steps_done,
               'wall_time_s': round(wall, 1), 'best_val_success': res['success_rate'], 'best_generation': best_gen,
               'best_val': res, 'partial_generation_dropped': dropped, **saved}
    run.write_json('summary.json', summary)
    runlog.append_index({
        'run_id': run.run_id, 'date': time.strftime('%Y-%m-%d %H:%M'), 'status': status, 'name': cfg['name'],
        'algo': cfg['algo'], 'seed': seed, 'config_hash': chash[:12], 'git_sha': git['git_sha'][:12],
        'git_dirty_files': git['git_dirty_files'], 'steps': '', 'final_val_success': res['success_rate'],
        'final_val_corner': res['success_corner'], 'final_val_leg': res['success_leg'],
        'final_val_gap': res['success_gap'], 'final_val_wall': res['success_wall'],
        'best_val_success': res['success_rate'], 'best_step': best_gen, 'wall_time_s': summary['wall_time_s'],
        'steps_per_s': ''})
    print('done: %s' % json.dumps(summary), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
