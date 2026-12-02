"""Rules of mapping.launch.py (pure): mode, managed nodes, slow-simulator timing, recorded start pose."""
import os

import pytest
import yaml

from vacuum_mapping.core.mapping_plan import (MappingMode, managed_nodes, mapping_mode, recorded_start_pose,
                                              resolve_map_name, resolve_maps_dir, slam_timing,
                                              static_transform_arguments)
from vacuum_mapping.rooms_io import RoomsFile, write_rooms


def test_003_R06_map_file_selects_map_server_instead_of_slam_toolbox():
    assert mapping_mode('') is MappingMode.SLAM and mapping_mode('/m/house.yaml') is MappingMode.MAP_FILE
    slam, saved = managed_nodes(MappingMode.SLAM), managed_nodes(MappingMode.MAP_FILE)
    assert 'slam_toolbox' in slam and 'map_server' not in slam
    assert 'map_server' in saved and 'slam_toolbox' not in saved and 'map_saver' not in saved
    assert 'room_segmenter' in slam and 'room_segmenter' in saved


def test_003_R07_map_name_and_directory(tmp_path, monkeypatch):
    assert resolve_map_name('', '') == 'house'
    assert resolve_map_name('', '/a/flat.yaml') == 'flat'
    assert resolve_map_name('x', '/a/flat.yaml') == 'x'
    assert resolve_maps_dir('', '/a/flat.yaml') == '/a'
    assert resolve_maps_dir('/b', '/a/flat.yaml') == '/b'
    monkeypatch.chdir(tmp_path)
    assert resolve_maps_dir('', '') == str(tmp_path / 'maps')


def test_003_R05_timing_waits_longer_than_the_odometry_period_and_grows_with_the_slowdown():
    one, five, eleven = slam_timing(1.0), slam_timing(5.0), slam_timing(11.0)
    assert one['transform_timeout'] == five['transform_timeout'] == 1.0     # floor: 2 periods of the 2 Hz odometry
    assert eleven['transform_timeout'] == pytest.approx(2.2)
    assert five['minimum_time_interval'] == pytest.approx(0.5)
    assert five['map_update_interval'] == pytest.approx(10.0)


@pytest.mark.parametrize('factor', [0.0, -1.0, float('nan'), float('inf')])
def test_003_R05_timing_rejects_an_invalid_factor(factor):
    with pytest.raises(ValueError):
        slam_timing(factor)


def test_003_R30_recorded_start_pose_and_static_transform(tmp_path):
    path = tmp_path / 'house_rooms.yaml'
    assert recorded_start_pose(str(path)) is None
    write_rooms(str(path), RoomsFile('house', None, 1, ()))
    assert recorded_start_pose(str(path)) is None
    write_rooms(str(path), RoomsFile('house', (1.0, -0.5, 0.3), 1, ()))
    pose = recorded_start_pose(str(path))
    assert pose == (1.0, -0.5, 0.3)
    args = static_transform_arguments(pose)
    flags = dict(zip(args[::2], args[1::2]))
    assert (flags['--frame-id'], flags['--child-frame-id']) == ('map', 'my_robot_odom')
    assert (float(flags['--x']), float(flags['--y']), float(flags['--yaw'])) == pose


CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'slam_toolbox.yaml')
COARSE_SEARCH_ANGLE = 0.349      # coarse_search_angle_offset: one scan may not turn the robot this far
FAST_TURN_RATE = 1.5             # rad/s, above the teleop and coverage turn rates, and 2.5 times the simulator driver


@pytest.mark.parametrize('factor', [1.0, 5.0, 6.0, 11.0])
def test_003_R05_scans_are_spaced_in_robot_time_so_a_fast_turn_stays_inside_the_search_window(factor):
    # the bridges stamp with wall time, a robot `factor` times slower: wall seconds / factor = robot seconds
    robot_seconds = slam_timing(factor)['minimum_time_interval'] / factor
    assert robot_seconds * FAST_TURN_RATE <= COARSE_SEARCH_ANGLE / 2


def test_003_R05_a_scan_is_added_after_a_small_turn_so_the_matcher_always_starts_near_the_truth():
    with open(CONFIG) as f:
        params = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    assert params['minimum_travel_heading'] <= 0.1
    assert params['minimum_travel_heading'] <= COARSE_SEARCH_ANGLE / 3
