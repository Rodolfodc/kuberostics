"""Trains the escape policy with Stable-Baselines3 PPO in EscapeEnv2D and records the run (008-R11).

    rl/run.sh python scripts/train.py --config configs/ppo_short.yaml [--seed N] [--total-timesteps N] [--name X]
                                  [--render [--render-every N] [--fps F]]

`--render` (off by default) opens a window and, after every N finished training episodes, plays one episode of the
current policy on a train seed, so you can watch it learn. It only reads the policy: the training numbers are the
same with and without it (tests/test_render.py). Needs pygame and a display (rl/README.md, "Watching the robot").

Writes rl/runs/<run_id>/ (see escape_rl/runlog.py) and appends a line to rl/runs/index.csv, also when the run fails or
is interrupted (status says which). The best checkpoint on the validation seeds is exported to weights.json.
"""
import argparse
import dataclasses
import math
import shutil
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import yaml

RL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL))

import torch  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback, CallbackList  # noqa: E402
from stable_baselines3.common.monitor import Monitor  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv  # noqa: E402

from escape_rl import runlog  # noqa: E402
from escape_rl.env2d import EscapeEnv2D, config_hash, load_env_config  # noqa: E402
from escape_rl.robot import load_robot  # noqa: E402
from escape_rl.evaluation import CLASS_ORDER, by_class  # noqa: E402
from escape_rl.export import collect_observations, export_weights, parity, raw_logits, write_golden  # noqa: E402
from escape_rl.agents import run_policy  # noqa: E402
from escape_rl.render import require_window  # noqa: E402
from escape_rl.viewer import EpisodeGate, play_episode  # noqa: E402

EPISODE_COLUMNS = ['timesteps', 'episode', 'env_index', 'episode_seed', 'cls', 'return', 'length', 'success',
                   'contacts', 'time_to_success_s', 'truncated', 'start_retries']
EVAL_COLUMNS = ['timesteps', 'wall_s', 'success_rate', 'success_corner', 'success_leg', 'success_gap',
                'success_wall', 'time_median_s', 'contacts_mean', 'free_after_rate', 'is_best']


class EpisodeLogger(BaseCallback):
    """Writes one CSV row per finished training episode and rolling success rates to TensorBoard."""

    def __init__(self, run: runlog.RunDir):
        super().__init__()
        self.run, self.n_episodes = run, 0
        self.recent = {c: [] for c in CLASS_ORDER}

    def _on_step(self) -> bool:
        for i, (done, info) in enumerate(zip(self.locals['dones'], self.locals['infos'])):
            if not done or 'episode' not in info:
                continue
            self.n_episodes += 1
            ep = info['episode']
            self.recent[info['cls']] = (self.recent.get(info['cls'], []) + [float(info['success'])])[-100:]
            self.run.append_csv('episodes.csv', EPISODE_COLUMNS, {
                'timesteps': self.num_timesteps, 'episode': self.n_episodes, 'env_index': i,
                'episode_seed': info['episode_seed'], 'cls': info['cls'], 'return': ep['r'], 'length': ep['l'],
                'success': int(info['success']), 'contacts': info['contacts'],
                'time_to_success_s': '' if info['time_to_success_s'] is None else info['time_to_success_s'],
                'truncated': int(not info['success']), 'start_retries': info['start_retries']})
        if self.num_timesteps % 4096 < self.training_env.num_envs:
            allv = [v for vs in self.recent.values() for v in vs]
            if allv:
                self.logger.record('episodes/success_rate_last100_per_class', float(np.mean(allv)))
                for c, vs in self.recent.items():
                    if vs:
                        self.logger.record('episodes/success_%s' % c, float(np.mean(vs)))
        return True


class ValidationEval(BaseCallback):
    """Every `every_steps`: runs the current policy on validation seeds (policy phase only), logs to eval.csv and
    TensorBoard, and keeps the best checkpoint by success rate (ties: lower median time to success)."""

    def __init__(self, run, env_cfg, robot, every_steps, episodes, t0):
        super().__init__()
        self.run, self.every, self.episodes, self.t0 = run, every_steps, episodes, t0
        self.env = EscapeEnv2D('val', env_cfg, robot)
        self.next_at = every_steps
        self.best = (-1.0, math.inf)
        self.best_step = 0
        self.last = None

    def evaluate(self) -> dict:
        def act(obs):
            a, _ = self.model.predict(obs, deterministic=True)
            return int(a)
        rows = [run_policy(self.env, 10000 + i, act, fallback=False) for i in range(self.episodes)]
        return by_class(rows)

    def _on_step(self) -> bool:
        if self.num_timesteps >= self.next_at:
            self.next_at += self.every
            self.run_eval()
        return True

    def run_eval(self) -> None:
        res = self.evaluate()
        allr = res['all']
        t_med = allr['time_median_s'] if not math.isnan(allr['time_median_s']) else math.inf
        key = (allr['success_rate'], -t_med)
        is_best = key > (self.best[0], -self.best[1])
        if is_best:
            self.best, self.best_step = (allr['success_rate'], t_med), self.num_timesteps
            self.model.save(str(self.run.path / 'checkpoints' / 'best_model'))
        row = {'timesteps': self.num_timesteps, 'wall_s': round(time.time() - self.t0, 1),
               'success_rate': allr['success_rate'], 'time_median_s': allr['time_median_s'],
               'contacts_mean': allr['contacts_mean'], 'free_after_rate': allr['free_after_rate'],
               'is_best': int(is_best)}
        for c in CLASS_ORDER:                              # a class can be absent when traps take its episodes
            row['success_%s' % c] = res.get(c, {}).get('success_rate', math.nan)
        self.run.append_csv('eval.csv', EVAL_COLUMNS, row)
        self.logger.record('val/success_rate', allr['success_rate'])
        self.logger.record('val/time_median_s', 0.0 if math.isinf(t_med) else t_med)
        self.logger.record('val/contacts_mean', allr['contacts_mean'])
        self.logger.record('val/free_after_rate', allr['free_after_rate'])
        for c in CLASS_ORDER:
            self.logger.record('val/success_%s' % c, row['success_%s' % c])
        self.logger.dump(self.num_timesteps)
        self.last = res
        print('[eval] steps=%d val success=%.3f %s median_t=%.2fs%s' % (
            self.num_timesteps, allr['success_rate'], {c: round(row['success_%s' % c], 2) for c in CLASS_ORDER},
            allr['time_median_s'], ' *best*' if is_best else ''), flush=True)


class WatchTraining(BaseCallback):
    """Optional window: every `every` finished training episodes, plays one episode of the current policy (deterministic,
    on the next train seed) in the main process. It consumes no training random numbers and changes no training state."""

    def __init__(self, env_cfg, robot, every, fps):
        super().__init__()
        self.gate = EpisodeGate(every)
        self.env = EscapeEnv2D('train', env_cfg, robot, render_mode='human', render_fps=fps)   # fails here, before training, if no GUI
        self.first_seed = env_cfg['seeds']['train'][0]
        self.shown = 0

    def _on_step(self) -> bool:
        finished = sum(1 for done, info in zip(self.locals['dones'], self.locals['infos']) if done and 'episode' in info)
        if finished and self.gate.update(finished) and not self.env.render_closed:
            act = lambda obs: int(self.model.predict(obs, deterministic=True)[0])
            seed = self.first_seed + self.shown
            self.shown += 1
            play_episode(self.env, act, seed, 'training step %d' % self.num_timesteps)
            if self.env.render_closed:
                print('[render] window closed, training goes on without it', flush=True)
        return True

    def _on_training_end(self) -> None:
        self.env.close()


class EntropyAnneal(BaseCallback):
    """Moves `ent_coef` linearly from `start` to `end` over the run. The robot acts on the argmax (008-R13), so the
    policy should end close to deterministic; a negative `end` pushes it there."""

    def __init__(self, start: float, end: float, total_steps: int):
        super().__init__()
        self.start, self.end, self.total = start, end, total_steps

    def value_at(self, step: int) -> float:
        return self.start + (self.end - self.start) * min(1.0, step / self.total)

    def _on_rollout_end(self) -> None:
        self.model.ent_coef = self.value_at(self.num_timesteps)       # read by PPO.train(), which runs next
        self.logger.record('train/ent_coef', self.model.ent_coef)

    def _on_step(self) -> bool:
        return True


class CheckpointEvery(BaseCallback):
    def __init__(self, run, every):
        super().__init__()
        self.run, self.every, self.next_at = run, every, every

    def _on_step(self) -> bool:
        if self.num_timesteps >= self.next_at:
            self.next_at += self.every
            self.model.save(str(self.run.path / 'checkpoints' / ('step_%d' % self.num_timesteps)))
        return True


def make_env_fn(env_cfg, robot, rank, seed):
    def _init():
        env = Monitor(EscapeEnv2D('train', env_cfg, robot), info_keywords=())
        env.reset(seed=seed + rank)
        return env
    return _init


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=str(RL / 'configs' / 'ppo_short.yaml'))
    ap.add_argument('--seed', type=int)
    ap.add_argument('--total-timesteps', type=int)
    ap.add_argument('--name')
    ap.add_argument('--render', action='store_true', help='show the current policy in a window (off by default)')
    ap.add_argument('--render-every', type=int, default=50, help='with --render: show one episode every N training episodes')
    ap.add_argument('--fps', type=float, default=30.0, help='with --render: frame-rate cap (10 is real time, 0 is uncapped)')
    args = ap.parse_args(argv)
    if args.render:
        require_window()          # before any run directory exists

    cfg_path = Path(args.config).resolve()
    cfg = yaml.safe_load(cfg_path.read_text())
    if args.seed is not None:
        cfg['seed'] = args.seed
    if args.total_timesteps is not None:
        cfg['total_timesteps'] = args.total_timesteps
    name = args.name or cfg['name']
    env_path = (cfg_path.parent / cfg['env_config']).resolve()
    robot_path = (cfg_path.parent / cfg['robot_config']).resolve()
    env_cfg = yaml.safe_load(env_path.read_text())
    robot = dataclasses.replace(load_robot(robot_path), **cfg.get('robot_overrides', {}))   # e.g. footprint_offset_x_m: 0.0 (Q-18)
    chash = runlog.hashlib.sha256((config_hash(env_cfg, robot_path) + yaml.safe_dump(cfg, sort_keys=True)).encode()).hexdigest()
    seed = int(cfg['seed'])
    run_id = runlog.make_run_id(name, seed, chash)
    run = runlog.RunDir(run_id)
    for p in (cfg_path, env_path, robot_path):
        run.copy_config(p)
    run.write_json('configs/effective_train_config.json', cfg)           # seed / steps overrides applied
    git = runlog.git_info()
    record = {'run_id': run_id, 'name': name, 'algo': cfg['algo'], 'seed': seed, 'config_hash': chash,
              'command': sys.argv, 'started': time.strftime('%Y-%m-%dT%H:%M:%S'), 'versions': runlog.package_versions(),
              'robot_overrides': cfg.get('robot_overrides', {}),
              'seeds': {'ppo_and_env': seed, 'env_ranks': [seed + r for r in range(cfg['n_envs'])],
                        'splits': env_cfg['seeds'], 'validation_episodes': cfg['evaluation']['episodes']}, **git}
    run.write_json('record.json', record)
    print('run %s\n  dir %s\n  config hash %s  git %s (modified files %s)' % (
        run_id, run.path, chash[:12], git['git_sha'][:12], git['git_dirty_files']), flush=True)

    torch.set_num_threads(int(cfg.get('torch_threads', 1)))
    t0, status, evaluator, model = time.time(), 'running', None, None
    try:
        venv = SubprocVecEnv([make_env_fn(env_cfg, robot, r, seed) for r in range(cfg['n_envs'])])
        pk = cfg['ppo']
        model = PPO('MlpPolicy', venv, n_steps=pk['n_steps'], batch_size=pk['batch_size'], n_epochs=pk['n_epochs'],
                    gamma=pk['gamma'], gae_lambda=pk['gae_lambda'], ent_coef=pk['ent_coef'],
                    learning_rate=pk['learning_rate'], seed=seed, device='cpu', verbose=0,
                    policy_kwargs=dict(net_arch=dict(pi=pk['net_arch_pi'], vf=pk['net_arch_vf'])),
                    tensorboard_log=str(run.path / 'tensorboard'))
        from stable_baselines3.common.logger import configure
        model.set_logger(configure(str(run.path / 'tensorboard' / 'PPO'), ['tensorboard', 'stdout']))
        ev = cfg['evaluation']
        evaluator = ValidationEval(run, env_cfg, robot, ev['every_steps'], ev['episodes'], t0)
        callback_list = [EpisodeLogger(run), evaluator, CheckpointEvery(run, cfg['checkpoint_every_steps'])]
        if 'ent_coef_final' in pk:
            anneal_steps = int(pk.get('ent_anneal_fraction', 1.0) * cfg['total_timesteps'])      # then hold the final value
            callback_list.append(EntropyAnneal(pk['ent_coef'], pk['ent_coef_final'], anneal_steps))
        if args.render:
            callback_list.append(WatchTraining(env_cfg, robot, args.render_every, args.fps))
        callbacks = CallbackList(callback_list)
        model.learn(total_timesteps=cfg['total_timesteps'], callback=callbacks, progress_bar=False)
        evaluator.num_timesteps = model.num_timesteps
        evaluator.run_eval()                                   # final point, so the last row is the end of training
        model.save(str(run.path / 'checkpoints' / 'final_model'))
        status = 'completed'
    except KeyboardInterrupt:
        status = 'interrupted'
    except Exception:
        status = 'failed'
        (run.path / 'error.txt').write_text(traceback.format_exc())
        traceback.print_exc()
    wall = time.time() - t0
    steps = int(model.num_timesteps) if model is not None else 0
    summary = {'run_id': run_id, 'status': status, 'steps': steps, 'wall_time_s': round(wall, 1),
               'steps_per_s': round(steps / wall, 1) if wall > 0 else 0.0}
    if evaluator is not None and evaluator.last is not None:
        last = evaluator.last
        summary.update({'final_val': {c: last[c]['success_rate'] for c in (*CLASS_ORDER, 'all') if c in last},
                        'best_val_success': evaluator.best[0], 'best_step': evaluator.best_step})
        best_zip = run.path / 'checkpoints' / 'best_model.zip'
        if best_zip.exists():
            best = PPO.load(str(best_zip), device='cpu')
            sha = export_weights(best, run.path / 'weights.json', run_id, git['git_sha'], chash)
            env = EscapeEnv2D('test', env_cfg, robot)
            act = lambda o: int(best.predict(o, deterministic=True)[0])
            obs = collect_observations(env, act, int(cfg['golden_rows']), range(20000, 20400), np.random.default_rng(seed))
            summary['golden'] = write_golden(best, run.path / 'golden.json', obs)
            summary['parity'] = parity(run.path / 'weights.json', run.path / 'golden.json')
            summary['weights_sha256'] = sha
    run.write_json('summary.json', summary)
    fv = summary.get('final_val', {})
    runlog.append_index({
        'run_id': run_id, 'date': time.strftime('%Y-%m-%d %H:%M'), 'status': status, 'name': name, 'algo': cfg['algo'],
        'seed': seed, 'config_hash': chash[:12], 'git_sha': git['git_sha'][:12], 'git_dirty_files': git['git_dirty_files'],
        'steps': steps, 'final_val_success': fv.get('all', ''), 'final_val_corner': fv.get('corner', ''),
        'final_val_leg': fv.get('leg', ''), 'final_val_gap': fv.get('gap', ''), 'final_val_wall': fv.get('wall', ''),
        'best_val_success': summary.get('best_val_success', ''), 'best_step': summary.get('best_step', ''),
        'wall_time_s': summary['wall_time_s'], 'steps_per_s': summary['steps_per_s']})
    print('done: %s' % summary, flush=True)
    return 0 if status == 'completed' else 1


if __name__ == '__main__':
    sys.exit(main())
