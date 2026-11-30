"""Robot profile files (spec 011): loader, validator, shipped profiles. Requirements: 011-R02, R05, R07, R10."""
import math
import os

import pytest
import yaml

from vacuum_sim_bridge.profile import RobotProfile, profile_fields
from vacuum_sim_bridge.robot_profile import (ProfileError, available_robots, load_profile, profile_path,
                                             resolve_params_file, robot_radius_m, validate)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')
ROBOTS = os.path.join(CONFIG, 'robots')
TOPICS = os.path.join(HERE, '..', '..', '..', 'specs', '000-system', 'contracts', 'topics.yaml')
CONNECTION_KEYS = {'zmq_host', 'zmq_port', 'atomic_wheel_write'}


def block(path):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def good():
    p = block(os.path.join(ROBOTS, 'myrobot.yaml'))
    return dict(p)


def test_011_R02_myrobot_profile_minus_radius_equals_profile_py_and_sim_bridge_yaml():
    mine = block(os.path.join(ROBOTS, 'myrobot.yaml'))
    legacy = block(os.path.join(CONFIG, 'sim_bridge.yaml'))
    assert mine.pop('robot_radius_m') == 0.18
    mine = {k: v for k, v in mine.items() if not k.startswith('dock.')}
    assert mine == legacy
    defaults = {k: (list(v) if isinstance(v, tuple) else v) for k, v in profile_fields()}
    assert mine == defaults


def test_011_R02_every_shipped_profile_validates_and_has_exactly_the_keys():
    assert available_robots(ROBOTS) == ['myrobot', 'p3dx']
    expected = {k for k, _ in profile_fields()} | {'robot_radius_m'}
    for name in available_robots(ROBOTS):
        assert {k for k in block(profile_path(name, ROBOTS)) if not k.startswith('dock.')} == expected
        load_profile(profile_path(name, ROBOTS))


def test_011_R02_key_set_matches_the_sim_bridge_block_of_topics_yaml():
    if not os.path.exists(TOPICS):
        pytest.skip('specs/ not available in this tree')
    with open(TOPICS) as f:
        contract = yaml.safe_load(f)['parameters']['sim_bridge']
    assert set(contract) - CONNECTION_KEYS == {k for k, _ in profile_fields()} | {'robot_radius_m'}
    for key, default in profile_fields():       # the documented defaults are the profile.py defaults
        want = list(default) if isinstance(default, tuple) else default
        assert contract[key]['default'] == pytest.approx(want), key
    assert contract['robot_radius_m']['default'] == 0.18


def test_011_R07_p3dx_values_and_placeholders_are_marked():
    loaded = load_profile(profile_path('p3dx', ROBOTS))
    v = loaded.values
    assert v['drive_mode'] == 'joints' and v['forward_yaw_offset'] == 0.0
    assert (v['wheel_radius'], v['wheel_separation'], v['axle_offset_x']) == (0.0975, 0.331, 0.0445)
    assert v['laser_xyz'] == [0.0776, 0.0, 0.1611] and v['camera_xyz'] == [0.1293, 0.0141, 0.2638]
    assert loaded.robot_radius_m == 0.34
    text = open(profile_path('p3dx', ROBOTS)).read()
    for key in ('joint_sign', 'footprint_to_base_z', 'camera_quat', 'robot_radius_m'):
        line = [ln for ln in text.splitlines() if ln.strip().startswith(key + ':')][0]
        assert 'PLACEHOLDER (T1105)' in line, key


def test_011_R05_loader_returns_values_and_radius_and_logs():
    logs = []
    loaded = load_profile(profile_path('myrobot', ROBOTS), logs.append)
    assert loaded.robot_radius_m == 0.18 and loaded.values['laser_xyz'] == [0.0, 0.0, 0.16]
    assert math.isclose(loaded.values['forward_yaw_offset'], math.pi / 2)
    assert logs and 'robot_radius_m 0.18' in logs[0]
    # the loaded values build the same profile as the defaults
    from dataclasses import replace
    conv = {k: (tuple(v) if isinstance(v, list) else v) for k, v in loaded.values.items()}
    assert replace(RobotProfile(), **conv) == RobotProfile()


@pytest.mark.parametrize('mutate, message', [
    (lambda p: p.pop('wheel_radius'), 'missing keys'),
    (lambda p: p.update(bogus=1), 'unknown keys'),
    (lambda p: p.pop('robot_radius_m'), 'missing keys'),
    (lambda p: p.update(wheel_radius='big'), 'wheel_radius must be float'),
    (lambda p: p.update(scan_num_beams=1.5), 'scan_num_beams must be int'),
    (lambda p: p.update(laser_xyz=[0.0, 0.0]), 'laser_xyz must be tuple of 3'),
    (lambda p: p.update(camera_flip_vertical='yes'), 'camera_flip_vertical must be bool'),
    (lambda p: p.update(robot_radius_m=0.0), 'robot_radius_m must be a number > 0'),
    (lambda p: p.update(drive_mode='wheels'), 'drive_mode must be one of'),
])
def test_011_R05_validator_rejects(mutate, message):
    params = good()
    mutate(params)
    with pytest.raises(ProfileError, match=message):
        validate(params)


def test_011_R05_malformed_files_are_rejected(tmp_path):
    for text in ('not: [valid', '/**: {ros__parameters: 3}', 'node:\n  ros__parameters: {}\n'):
        f = tmp_path / 'x.yaml'
        f.write_text(text)
        with pytest.raises(ProfileError):
            load_profile(str(f))
    with pytest.raises(ProfileError):
        load_profile(str(tmp_path / 'missing.yaml'))


def test_011_R01_unknown_name_lists_the_available_ones_and_path_tricks_fail():
    with pytest.raises(ProfileError, match='available: myrobot, p3dx'):
        profile_path('nope', ROBOTS)
    for bad in ('', '../robots/myrobot'):
        with pytest.raises(ProfileError):
            profile_path(bad, ROBOTS)


def test_011_R01_params_file_wins_over_robot(tmp_path):
    logs = []
    assert resolve_params_file('nope', '/x.yaml', ROBOTS, logs.append) == '/x.yaml'
    assert resolve_params_file('p3dx', '', ROBOTS, logs.append).endswith('p3dx.yaml')
    assert len(logs) == 2


def test_011_R06_robot_radius_comes_from_the_profile_or_the_params_file(tmp_path):
    assert robot_radius_m('p3dx', config_dir=ROBOTS) == 0.34
    assert robot_radius_m('myrobot', config_dir=ROBOTS) == 0.18
    f = tmp_path / 'p.yaml'
    f.write_text("/**:\n  ros__parameters:\n    robot_radius_m: 0.25\n")
    assert robot_radius_m('myrobot', str(f), ROBOTS) == 0.25
    f.write_text("/**:\n  ros__parameters:\n    wheel_radius: 0.05\n")        # an override file without the key
    assert robot_radius_m('p3dx', str(f), ROBOTS) == 0.34
