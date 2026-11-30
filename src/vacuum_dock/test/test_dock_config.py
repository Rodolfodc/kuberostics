"""dock_config: generated opennav_docking parameters, sim_slowdown scaling. Requirements: 012-R24, R25."""
import pytest

from vacuum_dock.core.dock_config import opennav_params, scale_timeouts
from vacuum_sim_bridge.dock_profile import DockProfile

TIMEOUTS = ['dock_approach_timeout', 'initial_perception_timeout', 'wait_charge_timeout', 'rotate_to_dock_timeout']


def test_012_R25_params_come_from_the_profile_not_from_hand_copied_numbers():
    dock = DockProfile(docked_base_x=1.5, docked_base_y=-2.0, docked_base_yaw=0.5, staging_distance_m=1.2, undock_distance_m=1.2,
                       frame_id='map')
    params = opennav_params(dock)['docking_server']['ros__parameters']
    assert params['docks'] == ['home_dock']
    assert params['home_dock'] == {'type': 'simple_charging_dock', 'frame': 'map', 'pose': [1.5, -2.0, 0.5]}
    assert params['simple_charging_dock']['staging_x_offset'] == -1.2


def test_012_R25_undock_distance_equals_staging_distance_in_the_generated_entry():
    # the stock undock target is the staging pose: staging_x_offset is the only distance the server knows
    dock = DockProfile(staging_distance_m=1.0, undock_distance_m=1.0)
    assert opennav_params(dock)['docking_server']['ros__parameters']['simple_charging_dock']['staging_x_offset'] == -1.0


def test_012_R25_a_profile_whose_undock_and_staging_distances_differ_is_refused():
    with pytest.raises(ValueError, match='undock_distance_m'):
        opennav_params(DockProfile(staging_distance_m=1.0, undock_distance_m=0.8))


def test_012_R24_slowdown_scales_only_the_named_timeouts():
    params = {'dock_approach_timeout': 30.0, 'initial_perception_timeout': 5.0, 'wait_charge_timeout': 5.0,
              'rotate_to_dock_timeout': 10.0, 'max_retries': 1, 'external_detection_timeout': 1.0}
    out = scale_timeouts(params, TIMEOUTS, 8.0)
    assert out['dock_approach_timeout'] == 240.0 and out['initial_perception_timeout'] == 40.0
    assert out['wait_charge_timeout'] == 40.0 and out['rotate_to_dock_timeout'] == 80.0
    assert out['max_retries'] == 1 and out['external_detection_timeout'] == 1.0
    assert params['dock_approach_timeout'] == 30.0      # the input is not changed


def test_012_R24_slowdown_one_changes_nothing_and_invalid_factors_are_refused():
    params = {'dock_approach_timeout': 30.0}
    assert scale_timeouts(params, TIMEOUTS, 1.0) == params
    for bad in (0.0, -1.0, 0.5, float('nan')):
        with pytest.raises(ValueError, match='sim_slowdown'):
            scale_timeouts(params, TIMEOUTS, bad)


def test_012_R24_a_timeout_listed_by_the_manifest_but_absent_is_skipped():
    assert scale_timeouts({'dock_approach_timeout': 30.0}, TIMEOUTS, 2.0) == {'dock_approach_timeout': 60.0}
