"""Rules of mapping.launch.py (pure): mode, managed nodes, slow-simulator timing, recorded start pose."""
import os

import pytest
import yaml

from vacuum_mapping.core.exploration_session import ExplorationConfig
from vacuum_mapping.core.mapping_plan import (EXPLORATION_WALL_CLOCK_PARAMS, MappingMode, exploration_parameters,
                                              exploration_timeouts, managed_nodes, mapping_mode, recorded_start_pose,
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


def _params():
    with open(CONFIG) as f:
        return yaml.safe_load(f)['slam_toolbox']['ros__parameters']


def test_003_R05_scans_are_added_every_5_cm_of_travel():
    # simulator, 3 routes: 0.2 m gives a yaw jump of 0.366 at the first turn (no scan during the turn); 0.02 m and
    # 0.05 m both pass, 0.05 m with the smaller yaw range (0.059 against 0.097) and a closed loop on
    assert _params()['minimum_travel_distance'] == 0.05


def test_003_R05_loop_closing_is_off_until_it_is_validated():
    # the only diverging long run (3.07 m step at t+665 s) had it on
    assert _params()['do_loop_closing'] is False


def test_003_R05_the_correlation_window_exceeds_the_0_25_m_step_seen_in_every_long_run():
    # the step is half of the 0.5 m window: the matcher hit its edge
    assert _params()['correlation_search_space_dimension'] >= 1.0


def test_003_R05_scan_buffer_and_loop_chain_cover_the_same_distance_as_at_a_spacing_of_0_2_m():
    # scans every 0.02 m instead of every 0.2 m: counts of scans must grow 10x or the window shrinks to 0.2 m
    p = _params()
    assert p['scan_buffer_size'] * p['minimum_travel_distance'] >= 2.0
    assert p['loop_match_minimum_chain_size'] * p['minimum_travel_distance'] >= 1.0


def test_003_R05_loop_closure_needs_a_strong_match_before_it_moves_the_map():
    p = _params()
    assert p['loop_match_minimum_response_coarse'] >= 0.5 and p['loop_match_minimum_response_fine'] >= 0.6


def test_003_R10_exploration_server_is_listed_after_the_map_owner_only_when_asked():
    for mode in MappingMode:
        assert 'exploration_server' not in managed_nodes(mode)
        with_it = managed_nodes(mode, exploration=True)
        assert with_it[-1] == 'exploration_server' and with_it[:-1] == managed_nodes(mode)


def test_003_R10_exploration_budgets_default_to_those_of_the_session_config():
    config = ExplorationConfig()
    assert EXPLORATION_WALL_CLOCK_PARAMS == {'frontier_timeout_s': config.frontier_timeout_s,
                                             'explore_timeout_s': config.explore_timeout_s}


def test_003_R10_exploration_budgets_grow_with_the_slowdown():
    # bench evidence 2026-12-03: at sim_slowdown 11 (real-time factor 0.17) 60 s is shorter than one frontier trip
    assert exploration_timeouts(1.0) == {'frontier_timeout_s': 60.0, 'explore_timeout_s': 900.0}
    assert exploration_timeouts(11.0) == {'frontier_timeout_s': 660.0, 'explore_timeout_s': 9900.0}


@pytest.mark.parametrize('factor', [0.0, -1.0, float('nan'), float('inf')])
def test_003_R10_exploration_budgets_reject_an_invalid_factor(factor):
    with pytest.raises(ValueError, match='sim_slowdown'):
        exploration_timeouts(factor)


def test_003_R13_exploration_map_loaded_follows_the_mode_and_the_budgets_the_slowdown():
    slam = exploration_parameters(MappingMode.SLAM, 11.0)
    saved = exploration_parameters(MappingMode.MAP_FILE, 1.0)
    assert slam == {'map_loaded': False, 'frontier_timeout_s': 660.0, 'explore_timeout_s': 9900.0}
    assert saved == {'map_loaded': True, 'frontier_timeout_s': 60.0, 'explore_timeout_s': 900.0}
