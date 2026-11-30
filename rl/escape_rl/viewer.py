"""Watching the policy: which episodes to show, and a replay of a saved policy file (optional GUI).

Toolbox (D-19): small functions that pick seeds, count episodes and play one episode on an environment that has a
window. Nothing here changes how an episode is computed; the window only reads the environment. The GUI library is
reached only through `EscapeEnv2D(render_mode=...)`, so importing this module needs no GUI.
"""
import itertools
import json
from pathlib import Path
from typing import Callable, Dict, List, Optional

from escape_rl.agents import run_policy
from escape_rl.env2d import EscapeEnv2D, load_env_config
from escape_rl.robot import load_robot

HOLD_SECONDS = 0.8          # the last picture stays on screen this long before the next episode starts


class EpisodeGate:
    """Says when a multiple of `every` finished episodes has been crossed ("show one episode in every N")."""

    def __init__(self, every: int):
        if every < 1:
            raise ValueError('every must be at least 1')
        self.every, self.count = int(every), 0

    def update(self, finished_now: int) -> bool:
        before = self.count // self.every
        self.count += int(finished_now)
        return self.count // self.every > before


def watch_seeds(env_cfg: dict, split: str, first: int = 0, episodes: int = 10, cls: Optional[str] = None) -> List[int]:
    """Episode seeds to replay: the split's seeds in order, from the `first`-th, of one class if given. `episodes` 0
    means one full pass over the split (the caller cycles until the window closes)."""
    lo, hi = env_cfg['seeds'][split]
    classes = env_cfg['classes']
    if cls is not None and cls not in classes:
        raise ValueError('class must be one of %s' % classes)
    pool = [s for s in range(lo, hi + 1) if cls is None or classes[s % len(classes)] == cls]
    pool = pool[first:]
    return pool[:episodes] if episodes > 0 else pool


def play_episode(env: EscapeEnv2D, act: Callable, seed: int, note: str, fallback: bool = False,
                 cls: Optional[str] = None) -> Dict:
    """Plays one episode of `act` on a window env, with a note in the heads-up display, then holds the last picture."""
    env.hud_note = note
    row = run_policy(env, seed, act, fallback=fallback, cls=cls)
    env.render_pause(HOLD_SECONDS)
    return row


def trained_with_overrides(weights_path) -> dict:
    """Robot overrides recorded next to a run's weights (empty when there is no record), so a replay uses the same world."""
    rec = Path(weights_path).parent / 'record.json'
    return json.loads(rec.read_text()).get('robot_overrides', {}) if rec.exists() else {}


def load_policy(weights_path):
    """The exported weights through `PolicyInference`, the code the robot runs. Raises ValueError if it is rejected."""
    from vacuum_coverage.core.escape_policy import PolicyInference
    policy = PolicyInference()
    ok, reason = policy.load(str(weights_path))
    if not ok:
        raise ValueError('weights %s rejected: %s' % (weights_path, reason))
    return policy


def watch(weights_path, split: str = 'test', first: int = 0, episodes: int = 10, cls: Optional[str] = None,
          fallback: bool = False, fps: float = 10.0, log: Callable[[str], None] = print) -> List[Dict]:
    """Replays a saved policy in a window, one episode after another, until `episodes` are done or the window closes
    (`episodes` 0: keep cycling over the split until the window closes). Returns the summary row of each episode."""
    import dataclasses
    policy = load_policy(weights_path)
    robot = dataclasses.replace(load_robot(), **trained_with_overrides(weights_path))
    env_cfg = load_env_config()
    seeds = watch_seeds(env_cfg, split, first, episodes, cls)
    if not seeds:
        raise ValueError('no episode seeds to show (split %s, first %d, class %s)' % (split, first, cls))
    sequence = seeds if episodes > 0 else itertools.cycle(seeds)
    env = EscapeEnv2D(split, env_cfg, robot, render_mode='human', render_fps=fps)
    rows = []
    try:
        for n, seed in enumerate(sequence, 1):
            row = play_episode(env, policy.act, seed, 'policy %s' % Path(weights_path).parent.name[-28:], fallback, cls=None)
            rows.append(row)
            log('episode %d: seed %d class %s -> %s in %.1f s, contacts %d' % (
                n, seed, row['cls'], 'escaped' if row['success'] else 'timeout', row['time_s'], row['contacts']))
            if env.render_closed:
                log('window closed, stopping')
                break
    finally:
        env.close()
    return rows
