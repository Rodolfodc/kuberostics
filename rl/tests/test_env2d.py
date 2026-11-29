"""008-R01 to R07, R10: the environment, its parts, and the scripted adapter."""
import math

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env

from escape_rl.agents import run_policy, run_script
from escape_rl.env2d import EscapeEnv2D, load_env_config
from escape_rl.geometry import Obstacles, box_segments
from escape_rl.kinematics import WheelModel, axle_to_base, footprint_centre, integrate
from escape_rl.laser2d import Laser2D
from escape_rl.robot import load_robot
from escape_rl.scenarios import CLASSES, sample_scenario

ROBOT = load_robot()
CFG = load_env_config()


def test_check_env():
    check_env(EscapeEnv2D('train'), skip_render_check=True)


def test_spaces_and_step_time():
    env = EscapeEnv2D('train')
    assert env.observation_space.shape == (43,) and env.observation_space.dtype == np.float32
    assert env.action_space.n == 8
    obs, info = env.reset(seed=1)
    assert obs.dtype == np.float32 and ((obs >= 0) & (obs <= 1)).all()
    env.step(0)
    assert env.steps == 1 and env.steps * ROBOT.dt == pytest.approx(0.1)


def _rollout(seed, actions):
    env = EscapeEnv2D('train')
    obs, _ = env.reset(seed=seed)
    out = [obs.copy()]
    for a in actions:
        obs, r, te, tr, _ = env.step(a)
        out.append(np.append(obs, r))
        if te or tr:
            break
    return np.concatenate(out), env.episode_seed


def test_same_seed_same_trajectory():
    acts = np.random.default_rng(3).integers(0, 8, 50).tolist()
    a, sa = _rollout(11, acts)
    b, sb = _rollout(11, acts)
    assert sa == sb and np.array_equal(a, b)
    c, sc = _rollout(12, acts)
    assert sc != sa or not np.array_equal(a, c)


def test_split_refuses_foreign_seed():
    env = EscapeEnv2D('train')
    with pytest.raises(ValueError):
        env.reset(options={'episode_seed': 20000})
    EscapeEnv2D('test').reset(options={'episode_seed': 20000})


def test_random_reset_stays_in_split():
    env = EscapeEnv2D('val')
    for s in range(5):
        env.reset(seed=s)
        assert 10000 <= env.episode_seed <= 10999


# ---- kinematics (008-R02)
def _drive(action_idx, seconds, tau=0.1, k_lin=1.0, k_ang=1.0):
    wm = WheelModel(ROBOT, tau, k_lin, k_ang)
    v, w = ROBOT.action_table[action_idx]
    pose = (0.0, 0.0, 0.0)
    for i in range(int(seconds / 0.01)):
        wm.command(v, w) if i % 10 == 0 else None
        vb, wb = wm.advance(0.01)
        pose = integrate(pose, vb, wb, 0.01)
    return pose


def test_forward_and_reverse_in_free_space():
    x, y, yaw = _drive(0, 3.0)
    assert x == pytest.approx(0.15 * (3.0 - 0.1), abs=0.01) and abs(y) < 1e-9 and abs(yaw) < 1e-9
    assert _drive(1, 3.0)[0] < 0


def test_turn_in_place_rate_and_gain():
    _, _, yaw = _drive(2, 3.0, tau=0.05, k_ang=1.0)
    assert yaw == pytest.approx(1.0 * (3.0 - 0.05), abs=0.01)
    _, _, yaw = _drive(2, 3.0, tau=0.05, k_ang=0.5)
    assert yaw == pytest.approx(0.5 * (3.0 - 0.05), abs=0.01)
    x, y, _ = _drive(2, 3.0)
    assert math.hypot(x, y) < 1e-9                       # about the axle centre: the axle does not move


def test_caps_and_timeout():
    wm = WheelModel(ROBOT, 0.01, 1.0, 1.0)
    wm.command(5.0, 50.0)
    for _ in range(100):
        v, w = wm.advance(0.01)
    assert v <= ROBOT.max_linear_m_s + 1e-9 and w <= ROBOT.max_angular_rad_s + 1e-9
    for _ in range(80):                                   # 0.8 s with no new command: stops after 0.5 s
        v, w = wm.advance(0.01)
    assert abs(v) < 1e-3 and abs(w) < 1e-3


def test_base_link_is_behind_the_axle():
    assert axle_to_base((1.0, 2.0, 0.0), 0.07) == pytest.approx((0.93, 2.0, 0.0))
    assert footprint_centre((1.0, 2.0, 0.3), ROBOT) == pytest.approx((1.0, 2.0))     # default: disc on the axle


# ---- laser (008-R03)
def test_laser_wall_distances_are_analytic():
    obs = Obstacles.from_lists([(1.0, -5, 1.0, 5)], [])
    laser = Laser2D(ROBOT)
    r = laser.true_ranges(obs, (0.0, 0.0, 0.0))
    assert len(r) == 452
    mid = 225                                            # beam 225 is at -90 + 225*0.4 = 0 deg
    assert math.degrees(ROBOT.angle_min_rad + mid * ROBOT.angle_increment_rad) == pytest.approx(0.0, abs=1e-9)
    assert r[mid] == pytest.approx(1.0)
    k = mid + 50                                         # +20 deg
    assert r[k] == pytest.approx(1.0 / math.cos(math.radians(20.0)), abs=1e-6)
    assert math.isinf(laser.true_ranges(obs, (0.0, 0.0, math.pi))[mid])      # facing away: no rear coverage


def test_laser_disc_range_limits_and_misses():
    laser = Laser2D(ROBOT)
    disc = Obstacles.from_lists([], [(0.5, 0.0, 0.1)])
    assert laser.true_ranges(disc, (0, 0, 0))[225] == pytest.approx(0.4)
    assert math.isinf(laser.true_ranges(Obstacles.from_lists([(0.04, -5, 0.04, 5)], []), (0, 0, 0))[225])   # below 0.055
    assert math.isinf(laser.true_ranges(Obstacles.from_lists([(11, -5, 11, 5)], []), (0, 0, 0))[225])       # beyond 10 m
    assert np.isinf(laser.true_ranges(Obstacles(), (0, 0, 0))).all()


def test_laser_noise_dropout_delay_are_seeded():
    obs = Obstacles.from_lists([(1.0, -5, 1.0, 5)], [])
    rng = lambda: np.random.default_rng(5)
    a = Laser2D(ROBOT, 0.02, 0.1, 0).measure(obs, (0, 0, 0), rng())
    b = Laser2D(ROBOT, 0.02, 0.1, 0).measure(obs, (0, 0, 0), rng())
    assert a == b and any(math.isinf(x) for x in a[150:300])
    delayed = Laser2D(ROBOT, 0.0, 0.0, 1)
    first = delayed.measure(obs, (0, 0, 0), rng())
    second = delayed.measure(obs, (0.5, 0, 0), rng())
    assert second == first                                # one step late: still the old scan
    assert delayed.measure(obs, (0.5, 0, 0), rng())[225] == pytest.approx(0.5)


def test_fast_front_clearance_equals_sector_min():
    env = EscapeEnv2D('train')
    env.reset(seed=0)
    rng = np.random.default_rng(0)
    for _ in range(30):
        r = rng.uniform(0.0, 3.0, 452)
        r[rng.random(452) < 0.2] = math.inf
        r[rng.random(452) < 0.05] = math.nan
        assert env.front_clearance(r.tolist()) == env.reference_front_clearance(r.tolist())
    assert env.front_clearance([math.nan] * 452) is None and env.reference_front_clearance([math.nan] * 452) is None


# ---- contact (008-R04)
def test_contact_blocks_motion_and_never_ends_the_episode():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 3})               # class from seed
    # a wall straight ahead of a fresh disc: drive into it for the whole horizon
    env.scenario.obstacles = Obstacles.from_lists([(0.0, -5, 0.0, 5)], [])
    env._pose = (-0.19, 0.0, 0.0)
    env._odom = env._pose
    env.laser.reset()
    contacts, last = 0, env._pose
    for _ in range(10):
        _, _, te, tr, info = env.step(0)
        assert not te or env.success
        contacts += int(info['contact'])
        assert env.scenario.obstacles.clearance(*footprint_centre(env._pose, ROBOT), ROBOT.footprint_radius_m) >= -1e-9
    assert contacts >= 8 and env._pose[0] <= 0.0 - 0.18 + 1e-9


def test_turning_in_place_never_touches_with_the_default_footprint():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 3})
    env.scenario.obstacles = Obstacles.from_lists([(0.0, -5, 0.0, 5)], [])
    env._pose = (-0.18, 0.0, 0.0)
    env._odom = env._pose
    for _ in range(20):
        _, _, _, _, info = env.step(2)
        assert not info['contact']


# ---- scenarios (008-R05)
@pytest.mark.parametrize('cls', CLASSES)
def test_each_class_starts_in_contact_without_overlap(cls):
    robot = ROBOT
    for seed in range(60):
        rng = np.random.default_rng(seed)
        sc = sample_scenario(cls, rng, robot, CFG['scenario'])
        cx, cy = footprint_centre(sc.pose, robot)
        c = sc.obstacles.clearance(cx, cy, robot.footprint_radius_m)
        assert -1e-9 <= c <= 0.01 + 1e-9, (cls, seed, c)


@pytest.mark.parametrize('cls', CLASSES)
def test_class_structure(cls):
    n_legs, n_segs = set(), set()
    for seed in range(60):
        sc = sample_scenario(cls, np.random.default_rng(seed), ROBOT, CFG['scenario'])
        n_legs.add(len(sc.obstacles.discs) - sc.n_distractors if cls == 'leg' else 0)
        n_segs.add(len(sc.obstacles.segs))
    if cls == 'leg':
        assert max(n_legs) <= 4 and len(n_legs) > 1
    if cls == 'gap':
        assert all(n >= 8 for n in n_segs)               # two boxes


def test_all_classes_appear_and_starts_are_blocked():
    env = EscapeEnv2D('train')
    seen, blocked = set(), 0
    for s in range(120):
        env.reset(options={'episode_seed': s})
        seen.add(env.scenario.cls)
        blocked += not env.start_trivial
    assert seen == set(CLASSES) and blocked >= 115


def test_gap_width_between_obstacles():
    sc = sample_scenario('gap', np.random.default_rng(1), ROBOT, CFG['scenario'])
    assert len(sc.obstacles.segs) >= 8


def test_free_after_geometry():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 3})
    env.scenario.obstacles = Obstacles.from_lists([(0.30, -5, 0.30, 5)], [])
    env._pose = (0.0, 0.0, 0.0)
    assert not env.free_after()                           # the wall is 0.30 - 0.18 = 0.12 m ahead of the disc
    assert env.free_ahead_m() == pytest.approx(0.12, abs=0.026)
    env._pose = (0.0, 0.0, math.pi)
    assert env.free_after() and env.free_ahead_m() == pytest.approx(1.0, abs=0.026)
    env._pose = (-0.05, 0.0, 0.0)               # wall at 0.30: the disc front is at 0.13, so about 0.17 m of room
    assert env.free_ahead_m() == pytest.approx(0.30 - 0.18 + 0.05, abs=0.026)


# ---- reward (008-R06) and success (008-R07)
def test_reward_terms_on_a_hand_case():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 3})
    env.scenario.obstacles = Obstacles.from_lists([(0.185, -5, 0.185, 5)], [])     # touching: 0.005 m of clearance
    env._pose = (0.0, 0.0, 0.0)
    env._odom = env._pose
    env.laser.reset()
    env.ranges = env.laser.measure(env.scenario.obstacles, env.base_pose, env._scan_rng)
    env._phi_prev = env._phi(env.ranges)
    env.steps = 0
    # drive into the wall: contact steps cost 0.1 each, the time cost 0.01, shaping is ~0 because nothing moves
    for _ in range(5):
        _, r, te, tr, _ = env.step(0)
    assert r == pytest.approx(-0.01 - 0.1, abs=0.01) and not te
    # truncation: -5
    env.steps = env.horizon_now - 1
    _, r, te, tr, _ = env.step(0)
    assert tr and r == pytest.approx(-0.11 - 5.0, abs=0.01)


def test_success_terminates_with_bonus():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 3})
    env.scenario.obstacles = Obstacles()                  # nothing in range: the front is clear at once
    env._pose = (0.0, 0.0, 0.0)
    env._odom = env._pose
    _, r, te, tr, info = env.step(2)
    assert te and info['success'] and r > 9.0 and info['time_to_success_s'] == pytest.approx(0.1)


# ---- adapter (008-R10)
def test_script_adapter_runs_to_a_result():
    env = EscapeEnv2D('test', horizon_steps=165)
    res = [run_script(env, 20000 + i, full=True) for i in range(8)]
    assert all(r['agent'] == 'script_full' and r['steps'] > 0 for r in res)
    assert any(r['success'] for r in res)
    prim = run_script(env, 20001, full=False)
    assert prim['horizon_steps'] == 50 and prim['steps'] <= 50


def test_policy_with_fallback_uses_both_phases():
    env = EscapeEnv2D('test')
    never = lambda obs: 1                                  # always reverse: the policy phase cannot win in a wall
    r = run_policy(env, 20003, never, fallback=True)
    assert r['agent'] == 'policy_fallback' and r['horizon_steps'] == 165
    p = run_policy(env, 20003, never, fallback=False)
    assert p['horizon_steps'] == 50 and p['steps'] <= 50


def test_policy_error_goes_to_fallback():
    from vacuum_coverage.core.escape_policy import PolicyError
    env = EscapeEnv2D('test')

    def boom(obs):
        raise PolicyError('non-finite logit')
    r = run_policy(env, 20003, boom, fallback=True)
    assert r['policy_error'] is True and r['steps'] > 0
