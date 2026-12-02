"""009b-R12, R13: trap documents as starts of the 2D environment, and the train / held-out split."""
import dataclasses
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from envs.split import is_heldout
from envs.traps import STEP_M, TrapPool, build_trap, parse_obstacles, place
from escape_rl.env2d import EscapeEnv2D, load_env_config
from escape_rl.kinematics import axle_to_base, footprint_centre
from escape_rl.robot import load_robot

GENERATOR = Path(__file__).resolve().parents[2] / 'deploy' / 'cloud' / 'trap_generator'
ROBOT = dataclasses.replace(load_robot(), footprint_offset_x_m=0.0)      # the world of the Job's base configs


def generator_module(name):
    spec = importlib.util.spec_from_file_location('gen_' + name, GENERATOR / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def trap_doc(obstacles, trap_id='stuck_testtrap'):
    return {'schema': 'vacuum-trap/1', 'trap_id': trap_id, 'class_hint': 'unknown', 'obstacles': obstacles}


def wall(x, trap_id='stuck_testtrap'):
    return trap_doc([{'type': 'segment', 'x1': x, 'y1': -1.0, 'x2': x, 'y2': 1.0}], trap_id)


def clearance(doc, pose, robot=ROBOT):
    cx, cy = footprint_centre(pose, robot)
    return parse_obstacles(doc).clearance(cx, cy, robot.footprint_radius_m)


def test_split_matches_the_generator_vectors():                          # 009b-R13
    vectors = json.loads((GENERATOR / 'split_vectors.json').read_text())['vectors']
    assert len(vectors) >= 40
    assert [is_heldout(v['trap_id']) for v in vectors] == [v['heldout'] for v in vectors]
    theirs = generator_module('split').is_heldout
    ids = ['llm_%032x' % n for n in range(500)]
    assert [is_heldout(i) for i in ids] == [theirs(i) for i in ids]


@pytest.mark.parametrize('wall_x', [0.30, 0.15])
def test_start_is_in_contact_after_push_or_back_off(wall_x):             # 009b-R12
    doc = wall(wall_x)
    pose = place(parse_obstacles(doc), ROBOT)
    assert 0.0 <= clearance(doc, pose) <= STEP_M + 1e-9
    base_x, base_y, yaw = axle_to_base(pose, ROBOT.axle_offset_x_m)
    assert base_x == pytest.approx(wall_x - ROBOT.footprint_radius_m, abs=STEP_M + 1e-9)
    assert (base_y, yaw) == (0.0, 0.0)


def test_unusable_traps_are_rejected_with_a_reason():                    # 009b-R12
    side_walls = trap_doc([{'type': 'segment', 'x1': -1.0, 'y1': y, 'x2': 1.0, 'y2': y} for y in (0.1, -0.1)])
    behind = trap_doc([{'type': 'disc', 'x': -1.0, 'y': 0.0, 'r': 0.05}])
    assert build_trap(side_walls, ROBOT) == (None, 'overlap')
    assert build_trap(behind, ROBOT) == (None, 'trivial')
    for broken in ({**wall(0.3), 'schema': 'vacuum-trap/2'}, trap_doc([{'type': 'disc', 'x': 9.0, 'y': 0, 'r': 0.02}]),
                   trap_doc([{'type': 'disc', 'x': float('nan'), 'y': 0, 'r': 0.02}]), trap_doc([])):
        assert build_trap(broken, ROBOT) == (None, 'invalid')


@pytest.mark.parametrize('huge', [10 ** 400, -10 ** 400])
def test_a_number_too_large_for_float_is_counted_as_invalid(huge):       # 009b-R12
    doc = trap_doc([{'type': 'disc', 'x': huge, 'y': 0.0, 'r': 0.02}])
    assert build_trap(doc, ROBOT) == (None, 'invalid')
    assert TrapPool([doc, wall(0.22)], ROBOT).counts == {'usable': 1, 'invalid': 1, 'overlap': 0, 'trivial': 0}


def run_trace(env, seed, steps=15):
    obs, info = env.reset(options={'episode_seed': seed})
    trace = [obs.copy()]
    for k in range(steps):
        obs, *_ = env.step(k % 8)
        trace.append(obs.copy())
    return info['cls'], np.asarray(trace)


def test_trap_fraction_mixes_and_leaves_synthetic_episodes_untouched():  # 009b-R12, 008-R01
    cfg = load_env_config()
    plain = EscapeEnv2D('train', cfg, ROBOT)
    mixed = EscapeEnv2D('train', {**cfg, 'traps': [wall(0.22)], 'trap_fraction': 0.5}, ROBOT)
    classes = []
    for seed in range(40):
        cls, trace = run_trace(mixed, seed)
        classes.append(cls)
        if cls != 'trap':
            assert np.array_equal(trace, run_trace(plain, seed)[1])
        assert np.array_equal(trace, run_trace(mixed, seed)[1])          # same seed, same episode
    assert 10 <= classes.count('trap') <= 30
    off = EscapeEnv2D('train', {**cfg, 'traps': [wall(0.22)], 'trap_fraction': 0.0}, ROBOT)
    assert off.trap_pool is None


def test_a_requested_class_is_never_replaced_by_a_trap():
    env = EscapeEnv2D('train', {**load_env_config(), 'traps': [wall(0.22)], 'trap_fraction': 1.0}, ROBOT)
    assert env.reset(options={'episode_seed': 3})[1]['cls'] == 'trap'
    assert env.reset(options={'episode_seed': 3, 'cls': 'gap'})[1]['cls'] == 'gap'
    with pytest.raises(ValueError):
        EscapeEnv2D('train', {**load_env_config(), 'trap_fraction': 1.5}, ROBOT)


def test_generator_output_from_synthetic_stuck_starts_is_mostly_usable():
    """End to end with the real producer: scan of a stuck start -> `event_to_trap` -> a start of the environment."""
    event_to_trap = generator_module('traps_core').event_to_trap
    env = EscapeEnv2D('train', load_env_config(), ROBOT)
    docs = []
    for seed in range(200):
        env.reset(options={'episode_seed': seed})
        event = {'event_id': '%032x' % seed, 'robot': 'myrobot', 'robot_id': 'robot1', 'cause': 'NO_PROGRESS',
                 'scan': {'angle_min': ROBOT.angle_min_rad, 'angle_increment': ROBOT.angle_increment_rad,
                          'ranges': [r if np.isfinite(r) else None for r in env.ranges]}}
        trap, _ = event_to_trap(event)
        if trap is not None:
            docs.append(trap)
    pool = TrapPool(docs, ROBOT)
    print('traps from %d events: %s' % (len(docs), pool.counts))
    assert pool.counts['invalid'] == 0
    assert pool.counts['usable'] >= 0.5 * len(docs)
