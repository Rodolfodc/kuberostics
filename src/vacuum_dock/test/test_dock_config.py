"""dock_config: generated opennav_docking parameters, sim_slowdown scaling. Requirements: 012-R24, R25."""
import os

import pytest
import yaml

from vacuum_dock.core.dock_config import opennav_params, scale_timeouts
from vacuum_sim_bridge.dock_profile import DockProfile

TIMEOUTS = ['dock_approach_timeout', 'initial_perception_timeout', 'wait_charge_timeout', 'rotate_to_dock_timeout']


def test_012_R25_params_come_from_the_profile_not_from_hand_copied_numbers():
    dock = DockProfile(docked_base_x=1.5, docked_base_y=-2.0, docked_base_yaw=0.5, staging_distance_m=1.2, undock_distance_m=1.2,
                       frame_id='map')
    params = opennav_params(dock)['docking_server']['ros__parameters']
    assert params['docks'] == ['home_dock']
    assert params['home_dock'] == {'type': 'beacon_dock', 'frame': 'map', 'pose': [1.5, -2.0, 0.5]}
    assert params['beacon_dock']['staging_x_offset'] == -1.2


def test_012_R25_undock_distance_equals_staging_distance_in_the_generated_entry():
    # the stock undock target is the staging pose: staging_x_offset is the only distance the server knows
    dock = DockProfile(staging_distance_m=1.0, undock_distance_m=1.0)
    assert opennav_params(dock)['docking_server']['ros__parameters']['beacon_dock']['staging_x_offset'] == -1.0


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
    assert scale_timeouts(params, ['dock_approach_timeout'], 1.0) == params
    for bad in (0.0, -1.0, 0.5, float('nan')):
        with pytest.raises(ValueError, match='sim_slowdown'):
            scale_timeouts(params, ['dock_approach_timeout'], bad)


def test_012_R24_a_dotted_name_scales_a_nested_parameter_without_touching_the_input():
    params = {'controller': {'transform_tolerance': 0.1, 'v_linear_max': 0.25}}
    out = scale_timeouts(params, ['controller.transform_tolerance'], 11.0)
    assert out['controller'] == {'transform_tolerance': pytest.approx(1.1), 'v_linear_max': 0.25}
    assert params['controller']['transform_tolerance'] == 0.1


@pytest.mark.parametrize('name', ['absent_timeout', 'controller.absent', 'no_block.transform_tolerance'])
def test_012_R24_a_timeout_listed_by_the_manifest_but_absent_is_an_error_not_silently_unscaled(name):
    with pytest.raises(ValueError, match='not in the parameters'):
        scale_timeouts({'controller': {'transform_tolerance': 0.1}}, [name], 2.0)


def test_012_R24_the_opennav_manifest_scales_the_detection_and_transform_timeouts_too():
    from vacuum_dock.core.dock_config import server_parameters
    from vacuum_dock.core.strategy import resolve_strategy
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    with open(os.path.join(here, 'config', 'opennav_docking.yaml')) as handle:
        static = yaml.safe_load(handle)
    manifest = resolve_strategy('opennav', os.path.join(here, 'strategies'))
    out = server_parameters(static, DockProfile(), manifest.timeout_params, 11.0)['docking_server']['ros__parameters']
    assert out['controller']['transform_tolerance'] == pytest.approx(1.1)
    assert out['beacon_dock']['external_detection_timeout'] == pytest.approx(11.0)
    assert out['dock_approach_timeout'] == pytest.approx(330.0)


def test_012_R24_R25_server_parameters_merge_the_static_file_the_profile_and_the_scaled_timeouts():
    import os
    import yaml
    from vacuum_dock.core.dock_config import server_parameters
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'opennav_docking.yaml')
    static = yaml.safe_load(open(path))
    out = server_parameters(static, DockProfile(), TIMEOUTS, 8.0)['docking_server']['ros__parameters']
    assert out['dock_approach_timeout'] == 240.0 and out['beacon_dock']['staging_x_offset'] == -1.0
    assert out['beacon_dock']['use_external_detection_pose'] is True      # the static part survives the merge
    assert out['home_dock']['frame'] == 'my_robot_odom'      # 012-R27: the default dock frame
    assert static['docking_server']['ros__parameters']['dock_approach_timeout'] == 30.0      # input untouched


def test_012_R25_Art_X_the_static_file_sets_the_distro_dependent_defaults_explicitly():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'opennav_docking.yaml')
    p = yaml.safe_load(open(path))['docking_server']['ros__parameters']
    assert p['enable_stamped_cmd_vel'] is False and p['fixed_frame'] == 'my_robot_odom' and p['odom_topic']


def test_012_R09_R63_the_dock_plugin_does_not_depend_on_charging_state_so_a_fresh_server_can_undock():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'opennav_docking.yaml')
    with open(path) as handle:
        params = yaml.safe_load(handle)['docking_server']['ros__parameters']
    assert params['beacon_dock']['plugin'] == 'opennav_docking::SimpleNonChargingDock'
    assert params['dock_plugins'] == ['beacon_dock'] and 'use_battery_status' not in params['beacon_dock']
    assert params['enable_stamped_cmd_vel'] is False                                     # D-13


def test_012_R09_R11_the_approach_controller_keeps_collision_detection_on_and_aligns_the_heading_sooner():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'opennav_docking.yaml')
    with open(path) as handle:
        controller = yaml.safe_load(handle)['docking_server']['ros__parameters']['controller']
    assert controller['use_collision_detection'] is True
    assert controller['k_delta'] == 3.0 and controller['v_linear_max'] == 0.25
    assert controller['dock_collision_threshold'] == 0.4


def test_012_R83_the_server_has_no_retry_of_its_own_because_it_would_resend_a_stale_staging_stamp():
    import pathlib
    import yaml
    path = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'opennav_docking.yaml'
    assert yaml.safe_load(path.read_text())['docking_server']['ros__parameters']['max_retries'] == 0
