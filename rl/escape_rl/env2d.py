"""EscapeEnv2D: Gymnasium environment of the stuck-escape task (008-R01 to R07).

One `step` is 0.1 s of simulated time (10 Hz, like `escape_server`). The agent picks one of the 8 actions of the
shared table; the robot is a differential drive about its axle centre (`kinematics`), blocked by a disc footprint
(`contact`), and sees a 452-beam laser (`laser2d`) through the shared `ObservationBuilder` (D-31). The episode
ends with success as soon as the front clearance reaches 0.40 m (same `scan_utils.sector_min` call as the node),
and is truncated after `horizon_steps`.

Determinism: everything random in an episode (class, layout, wheel lag and gains, laser noise, odometry error) is drawn
from generators seeded by the episode seed, so the same seed and actions give the same trajectory. Seeds are split
into train, validation and test ranges; an environment built for one split refuses seeds of another (008-R05).
"""
import hashlib
import json
import math
from pathlib import Path
from typing import Dict, Optional

import gymnasium as gym
import numpy as np
import yaml
from gymnasium import spaces

from escape_rl.geometry import Obstacles
from escape_rl.kinematics import WheelModel, axle_to_base, footprint_centre, integrate
from escape_rl.laser2d import Laser2D
from escape_rl.robot import DEFAULT_PATH as ROBOT_PATH, RobotDef, load_robot
from escape_rl.scenarios import CLASSES, sample_scenario
from vacuum_coverage.core.escape_policy import N_ACTIONS, N_OBS, ObservationBuilder
from vacuum_coverage.core.scan_utils import sector_min

ENV_CONFIG_PATH = Path(__file__).resolve().parents[1] / 'configs' / 'env_v1.yaml'


def load_env_config(path=ENV_CONFIG_PATH) -> dict:
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def config_hash(env_cfg: dict, robot_path=ROBOT_PATH) -> str:
    """sha256 over the env config and the robot file, so a run record shows exactly which numbers it trained with."""
    with open(robot_path, 'r') as f:
        robot_doc = yaml.safe_load(f)
    blob = json.dumps({'env': env_cfg, 'robot': robot_doc}, sort_keys=True).encode()
    return hashlib.sha256(blob).hexdigest()


class EscapeEnv2D(gym.Env):
    metadata = {'render_modes': ['human', 'rgb_array'], 'render_fps': 10}

    def __init__(self, split: str = 'train', env_cfg: Optional[dict] = None, robot: Optional[RobotDef] = None,
                 horizon_steps: Optional[int] = None, render_mode: Optional[str] = None,
                 render_fps: Optional[float] = None, render_size: int = 720):
        super().__init__()
        self.cfg = env_cfg or load_env_config()
        self.robot = robot or load_robot()
        if split not in self.cfg['seeds']:
            raise ValueError('split must be one of %s' % list(self.cfg['seeds']))
        self.split = split
        self.horizon = int(horizon_steps or self.cfg['horizon_steps'])
        self.observation_space = spaces.Box(0.0, 1.0, (N_OBS,), np.float32)
        self.action_space = spaces.Discrete(N_ACTIONS)
        self._rew = self.cfg['reward']
        self._obs_builder = ObservationBuilder(budget_s=self.robot.primary_budget_s, n_sectors=self.robot.n_sectors,
                                               range_cap_m=self.robot.range_cap_m)
        self._angle_min, self._angle_inc = self.robot.angle_min_rad, self.robot.angle_increment_rad
        # the front sector as a fixed beam mask: the same set of beams `sector_min` selects (tests/test_env2d.py checks it)
        ang = self.robot.beam_angles()
        wrapped = np.arctan2(np.sin(ang), np.cos(ang))
        self._front_mask = np.abs(wrapped) <= self.robot.front_sector_half_width_rad + 1e-9
        self.trap_pool, self.trap_fraction = self._make_trap_pool()
        self.scenario = None
        self._ready = False
        self._view = None
        self.episode_return = 0.0
        self._last_command = (0.0, 0.0)
        self.hud_note = ''               # free text for the heads-up display, set by whoever drives the episode
        self.render_enabled = True       # with render_mode='human', lets the caller show only some episodes
        self.render_mode = render_mode
        self._renderer = self._make_renderer(render_mode, render_fps, render_size)

    # ------------------------------------------------------------------ helpers
    def _make_trap_pool(self):
        """Optional env config keys `traps` (documents, `vacuum-trap/1`) and `trap_fraction` (share of the episodes that
        start in one of them, 009b). Without them every episode is synthetic."""
        fraction = float(self.cfg.get('trap_fraction', 0.0))
        if not 0.0 <= fraction <= 1.0:
            raise ValueError('trap_fraction must be in [0, 1], got %r' % fraction)
        if fraction == 0.0 or not self.cfg.get('traps'):
            return None, 0.0
        from envs.traps import TrapPool              # lazy: only runs that train on traps need the adapter
        return TrapPool(self.cfg['traps'], self.robot), fraction

    def _start_scenario(self, cls: str, rng, trap):
        """The scenario of the episode, its noise-free start ranges and the number of resamples. A trap is used as it is;
        a synthetic start whose front is already clear is resampled."""
        retries = 0
        for retries in range(int(self.cfg['trivial_start_retries']) + 1):
            sc = trap or sample_scenario(cls, rng, self.robot, self.cfg['scenario'])
            base = axle_to_base(sc.pose, self.robot.axle_offset_x_m)
            clear = Laser2D(self.robot).true_ranges(sc.obstacles, base)
            if trap is not None or not self._front_ok(clear.tolist()):
                break                                   # a real stuck start: the front is blocked
        return sc, clear, retries

    def front_clearance(self, ranges) -> Optional[float]:
        """Minimum valid range in the front sector: the success test of the node (008-R07). A fast equivalent of
        `scan_utils.sector_min(ranges, angle_min, increment, 0.0, half_width)`; `reference_front_clearance` is the
        real call and the tests compare the two."""
        v = np.asarray(ranges, dtype=np.float64)[self._front_mask]
        v = v[v > 0.0]                                   # drops NaN and non-positive readings, keeps inf
        return float(v.min()) if v.size else None

    def reference_front_clearance(self, ranges) -> Optional[float]:
        return sector_min(ranges, self._angle_min, self._angle_inc, 0.0, self.robot.front_sector_half_width_rad)

    def _front_ok(self, ranges) -> bool:
        f = self.front_clearance(ranges)
        return f is not None and f >= self.robot.front_clearance_m

    def _phi(self, ranges) -> float:
        f = self.front_clearance(ranges)
        return 0.0 if f is None else min(f, self.robot.range_cap_m) / self.robot.range_cap_m

    def _seed_in_split(self, seed: int) -> bool:
        lo, hi = self.cfg['seeds'][self.split]
        return lo <= seed <= hi

    @property
    def base_pose(self):
        """True `base_link` pose (x, y, yaw), the frame of the laser."""
        return axle_to_base(self._pose, self.robot.axle_offset_x_m)

    @property
    def odom_pose(self):
        """Pose the node would read from odometry, at `base_link` (noisy)."""
        return axle_to_base(self._odom, self.robot.axle_offset_x_m)

    # ------------------------------------------------------------------ gym API
    def reset(self, *, seed: Optional[int] = None, options: Optional[dict] = None):
        super().reset(seed=seed)
        options = options or {}
        if 'episode_seed' in options:
            ep_seed = int(options['episode_seed'])
            if not self._seed_in_split(ep_seed):
                raise ValueError('episode_seed %d is outside the %s split %s' % (ep_seed, self.split, self.cfg['seeds'][self.split]))
        else:
            lo, hi = self.cfg['seeds'][self.split]
            ep_seed = int(self.np_random.integers(lo, hi + 1))
        self.episode_seed = ep_seed
        self.horizon_now = int(options.get('horizon_steps', self.horizon))
        classes = self.cfg['classes']
        cls = options.get('cls', classes[ep_seed % len(classes)])
        rng = np.random.default_rng([ep_seed, classes.index(cls) if cls in classes else 0, 7919])
        self._draw_episode_params(rng)

        trap = None
        if self.trap_pool is not None and 'cls' not in options:       # a requested class is always synthetic
            trap = self.trap_pool.draw(ep_seed, self.trap_fraction)
        sc, clear, retries = self._start_scenario(cls, rng, trap)
        self.scenario, self.start_retries = sc, retries
        self.start_trivial = self._front_ok(clear.tolist())       # still clear after all retries: counted, not hidden
        self._pose = tuple(sc.pose)
        self._odom = tuple(sc.pose)
        self.wheels = WheelModel(self.robot, self.p['tau_s'], self.p['k_lin'], self.p['k_ang'])
        self.laser = Laser2D(self.robot, self.p['sigma_m'], self.p['p_drop'], self.p['delay_steps'])
        self._scan_rng = np.random.default_rng([ep_seed, 104729])
        self._odom_rng = np.random.default_rng([ep_seed, 1299709])
        self.steps = 0
        self.episode_return = 0.0
        self.contacts = 0
        self.travelled_m = 0.0
        self.success = False
        self.truncated = False
        self.time_to_success_s = None
        self._prev_action = None
        self._obs_builder.reset(self.odom_pose)
        self.ranges = self.laser.measure(self.scenario.obstacles, self.base_pose, self._scan_rng)
        self._phi_prev = self._phi(self.ranges)
        self._ready = True
        self._view = None
        self._auto_render()
        return self._observe(), self._info()

    def _draw_episode_params(self, rng) -> None:
        r = self.cfg['randomization']
        u = lambda k: float(rng.uniform(r[k][0], r[k][1]))
        self.p = {'tau_s': u('tau_s'), 'k_lin': u('k_lin'), 'k_ang': u('k_ang'), 'sigma_m': u('sigma_m'),
                  'p_drop': u('p_drop'), 'delay_steps': int(rng.integers(r['delay_steps'][0], r['delay_steps'][1] + 1)),
                  'odom_sigma': u('odom_sigma')}

    def _observe(self) -> np.ndarray:
        obs = self._obs_builder.build(self.ranges, self.odom_pose, self.steps * self.robot.dt, self._prev_action)
        return np.clip(np.asarray(obs, dtype=np.float32), 0.0, 1.0)

    def step(self, action):
        a = int(action)
        v, w = self.robot.action_table[a]
        self._prev_action = a
        return self._advance(v, w)

    def step_command(self, v: float, w: float):
        """Continuous command, used by the adapter that runs `EscapeScript` (008-R10). Same dynamics as `step`."""
        self._prev_action = None
        return self._advance(v, w)

    def _advance(self, v: float, w: float):
        if not self._ready:
            raise RuntimeError('step() before reset()')
        rb = self.robot
        self.wheels.command(v, w)
        self._last_command = (v, w)
        contact = False
        dt = rb.substep_s
        for _ in range(rb.n_substeps):
            vb, wb = self.wheels.advance(dt)
            new = integrate(self._pose, vb, wb, dt)
            cx, cy = footprint_centre(new, rb)
            if self.scenario.obstacles.clearance(cx, cy, rb.footprint_radius_m) < 0.0:
                contact = True                       # the move is refused: the pose does not change (008-R04)
                continue
            ds, dyaw = vb * dt, wb * dt
            self._pose = new
            self.travelled_m += abs(ds)
            s = self.p['odom_sigma']
            ds_o = ds * (1.0 + s * self._odom_rng.standard_normal())
            dyaw_o = dyaw * (1.0 + s * self._odom_rng.standard_normal())
            self._odom = integrate(self._odom, ds_o / dt, dyaw_o / dt, dt)
        self.steps += 1
        self.contacts += int(contact)
        self.ranges = self.laser.measure(self.scenario.obstacles, self.base_pose, self._scan_rng)

        phi = self._phi(self.ranges)
        reward = self._rew['time'] + (self._rew['contact'] if contact else 0.0)
        reward += self._rew['shaping_gamma'] * phi - self._phi_prev
        self._phi_prev = phi
        terminated = self._front_ok(self.ranges)
        truncated = (not terminated) and self.steps >= self.horizon_now
        if terminated:
            self.success = True
            self.time_to_success_s = self.steps * rb.dt
            reward += self._rew['success']
        elif truncated:
            self.truncated = True
            reward += self._rew['truncation']
        self.episode_return += float(reward)
        self._auto_render()
        return self._observe(), float(reward), terminated, truncated, self._info(contact)

    # ------------------------------------------------------------------ optional GUI (escape_rl/render.py)
    def _make_renderer(self, mode, fps, size):
        if mode is None:
            return None
        from escape_rl.render import Renderer          # lazy: a headless run never imports the GUI library
        return Renderer(mode, fps if fps is not None else self.metadata['render_fps'], size)

    @property
    def render_closed(self) -> bool:
        """True once the window was closed by the user (the caller should stop showing episodes)."""
        return self._renderer is not None and self._renderer.closed

    def _auto_render(self) -> None:
        if self.render_mode == 'human' and self.render_enabled and not self.render_closed:
            self.render()

    def render(self):
        if self._renderer is None:
            raise ValueError('EscapeEnv2D was built without render_mode; pass render_mode="human" or "rgb_array"')
        if not self._ready:
            raise RuntimeError('render() before reset()')
        from escape_rl.render import Frame, outcome_of, view_bounds
        sc, rb = self.scenario, self.robot
        base = self.base_pose
        if self._view is None:
            self._view = view_bounds(sc.obstacles.segs, sc.obstacles.discs, base[:2])
        t = self.steps * rb.dt
        phase = 'primary' if t < rb.primary_budget_s else 'fallback'
        front = self.front_clearance(self.ranges)
        lines = ['%s  seed %d  %s' % (sc.cls, self.episode_seed, self.hud_note),
                 'phase %s   step %d/%d   t %.1f s' % (phase, self.steps, self.horizon_now, t),
                 'command v %.2f m/s  w %.2f rad/s' % self._last_command,
                 'front clearance %s (needs %.2f m)   contacts %d' % (
                     'n/a' if front is None else '%.2f m' % front, rb.front_clearance_m, self.contacts),
                 'episode return %.2f' % self.episode_return]
        frame = Frame(sc.obstacles.segs, sc.obstacles.discs, footprint_centre(self._pose, rb), rb.footprint_radius_m,
                      self._pose[2], base[:2], base[2] + rb.beam_angles(), np.asarray(self.ranges, dtype=np.float64),
                      self._front_mask, self._view, lines, outcome_of(self.success, self.truncated))
        return self._renderer.draw(frame)

    def render_pause(self, seconds: float) -> None:
        """Holds the last picture on screen (human mode only)."""
        if self._renderer is not None:
            self._renderer.pause(seconds)

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    # ------------------------------------------------------------------ metrics
    def free_ahead_m(self, limit_m: float = 1.0, step_m: float = 0.025) -> float:
        """Geometric (evaluation only): how far the robot can advance in a straight line from the current pose before
        the footprint touches an obstacle, up to `limit_m`."""
        rb = self.robot
        yaw = self._pose[2]
        c0 = footprint_centre(self._pose, rb)
        d = 0.0
        while d + step_m <= limit_m + 1e-9:
            c1 = (c0[0] + (d + step_m) * math.cos(yaw), c0[1] + (d + step_m) * math.sin(yaw))
            if self.scenario.obstacles.swept_clearance(c0, c1, rb.footprint_radius_m) < 0.0:
                break
            d += step_m
        return d

    def free_after(self) -> bool:
        """008-R07 secondary metric: a straight 0.30 m advance at the end pose touches nothing."""
        return self.free_ahead_m(0.30) >= 0.30 - 1e-9

    def _info(self, contact: bool = False) -> Dict:
        return {'cls': self.scenario.cls, 'episode_seed': self.episode_seed, 'steps': self.steps,
                'contact': contact, 'contacts': self.contacts, 'success': self.success,
                'time_to_success_s': self.time_to_success_s, 'start_retries': self.start_retries,
                'start_trivial': self.start_trivial,
                'n_distractors': self.scenario.n_distractors}

    def episode_summary(self) -> Dict:
        """Final metrics of the episode (008-R20)."""
        d = self._info()
        d.update({'free_after': bool(self.free_after()), 'free_ahead_m': self.free_ahead_m(), 'travelled_m': self.travelled_m,
                  'truncated': self.truncated, 'time_s': self.steps * self.robot.dt, 'horizon_steps': self.horizon_now})
        d.update({'p_' + k: v for k, v in self.p.items()})
        return d
