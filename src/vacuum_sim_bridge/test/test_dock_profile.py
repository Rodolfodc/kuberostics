"""Profile `dock` block (spec 012, D-37): keys, validation, derived map numbers. Requirements: 012-R25, R40, R42, R62."""
import math
import os

import pytest
import yaml

from vacuum_sim_bridge.dock_profile import (DOCK_PREFIX, DockProfile, dock_fields, split_dock_keys, world_to_map)
from vacuum_sim_bridge.robot_profile import ProfileError, load_profile, profile_path, validate

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOTS = os.path.join(HERE, '..', 'config', 'robots')
TOPICS = os.path.join(HERE, '..', '..', '..', 'specs', '000-system', 'contracts', 'topics.yaml')


def block(name):
    with open(os.path.join(ROBOTS, f'{name}.yaml')) as f:
        return dict(yaml.safe_load(f)['/**']['ros__parameters'])


def test_012_R25_world_to_map_puts_the_docked_base_at_the_origin_and_the_beam_origin_ahead():
    start = (4.100, 5.216, math.pi / 2)                    # measured start pose, docked base in the world
    base = world_to_map(start, start)
    assert base == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    beam = world_to_map((4.100, 5.386, -math.pi / 2), start)   # beam origin, beam pointing world -y
    assert beam[0] == pytest.approx(0.170) and beam[1] == pytest.approx(0.0, abs=1e-9)
    assert abs(beam[2]) == pytest.approx(math.pi)


def test_012_R25_world_to_map_rotates_and_wraps():
    x, y, yaw = world_to_map((1.0, 2.0, 0.0), (0.0, 0.0, math.pi / 2))
    assert (x, y) == pytest.approx((2.0, -1.0)) and yaw == pytest.approx(-math.pi / 2)


def test_012_R25_shipped_numbers_equal_the_derivation_from_the_world_numbers():
    d = DockProfile.from_params(block('myrobot'))
    start = (d.world_base_x, d.world_base_y, d.world_base_yaw)
    base = world_to_map(start, start)
    beam_world_yaw = d.world_base_yaw + math.pi
    beam = world_to_map((d.world_x, d.world_y, beam_world_yaw), start)
    assert (d.docked_base_x, d.docked_base_y, d.docked_base_yaw) == pytest.approx(base, abs=1e-9)
    assert (d.x, d.y) == pytest.approx(beam[:2], abs=1e-9)
    assert math.cos(d.yaw - beam[2]) == pytest.approx(1.0)


def test_012_R25_database_entry_staging_offset_and_contact_strength():
    d = DockProfile.from_params(block('myrobot'))
    assert d.database_entry() == {'type': 'beacon_dock', 'frame': 'my_robot_odom',
                                  'pose': [d.docked_base_x, d.docked_base_y, d.docked_base_yaw]}
    assert d.staging_offset() == -1.0
    assert d.contact_strength() == pytest.approx(0.95)
    assert d.undock_distance_m == d.staging_distance_m and d.pocket_width_m == 0.59


def test_012_R25_dock_block_is_optional_but_all_or_nothing():
    for name in ('myrobot', 'p3dx'):
        validate(block(name))                               # p3dx has no scene dock: no dock.* keys is valid
    assert split_dock_keys(block('p3dx'))[1] == {}
    params = block('myrobot')
    del params['dock.rate_hz']
    with pytest.raises(ProfileError, match=r'dock\.\* keys: missing \[.dock.rate_hz.\]'):
        validate(params)
    params = block('myrobot')
    params['dock.bogus'] = 1.0
    with pytest.raises(ProfileError, match='unknown'):
        validate(params)


@pytest.mark.parametrize('key, value, message', [
    ('dock.beam_range_m', 0.0, 'beam_range_m must be > 0'),
    ('dock.staging_distance_m', -1.0, 'staging_distance_m must be > 0'),
    ('dock.contact_distance_m', 5.0, 'contact_distance_m must be inside'),
    ('dock.scene_path', 7, 'scene_path must be str'),
    ('dock.rate_hz', 'fast', 'rate_hz must be float'),
    ('dock.frame_id', '', 'frame_id must not be empty'),
])
def test_012_R25_dock_block_validation_names_the_key(key, value, message):
    params = block('myrobot')
    params[key] = value
    with pytest.raises(ProfileError, match=message):
        validate(params)


def test_012_R25_loaded_profile_exposes_the_dock_block():
    loaded = load_profile(profile_path('myrobot', ROBOTS))
    assert loaded.dock is not None and loaded.dock.frame_id == 'my_robot_odom'
    assert load_profile(profile_path('p3dx', ROBOTS)).dock is None


def test_012_R25_dock_keys_match_the_dock_profile_group_of_topics_yaml():
    if not os.path.exists(TOPICS):
        pytest.skip('specs/ not available in this tree')
    with open(TOPICS) as f:
        group = yaml.safe_load(f)['parameters']['dock_profile']
    assert set(group) == {k for k, _ in dock_fields()}
    assert all(k.startswith(DOCK_PREFIX) for k in group)
    for key, default in dock_fields():
        assert group[key]['default'] == pytest.approx(default) if not isinstance(default, str) else True
