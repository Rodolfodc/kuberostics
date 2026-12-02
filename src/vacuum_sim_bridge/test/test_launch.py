"""The launch file replaces the stock bridges by name (Art. II, D-06): same executables, cmd_vel remapped.
Requirement: 001-R23."""
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def load():
    spec = importlib.util.spec_from_file_location('sim_bridges', os.path.join(HERE, '..', 'launch',
                                                                              'sim_bridges.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def _context(**configs):
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    context = LaunchContext()
    context.launch_configurations.update(configs)
    for e in load().entities:                      # declared defaults, applied by hand (the description is not included)
        if hasattr(e, 'default_value') and e.name not in configs:
            context.launch_configurations[e.name] = perform_substitutions(context, e.default_value)
    return context


def _module():
    spec = importlib.util.spec_from_file_location('sim_bridges', os.path.join(HERE, '..', 'launch',
                                                                              'sim_bridges.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _bridge_nodes(**configs):
    from launch_ros.actions import Node
    desc = load()
    opaque = [e for e in desc.entities if type(e).__name__ == 'OpaqueFunction'][0]
    return [e for e in opaque.execute(_context(**configs)) if isinstance(e, Node)]


def test_launch_starts_the_four_same_name_bridges():
    nodes = _bridge_nodes(beacon='ia368ii')
    assert sorted(n.node_executable for n in nodes) == [
        'my_robot_cmd_vel_node', 'my_robot_odometry_node', 'my_robot_scan_node', 'my_robot_vision_node']


def test_012_R22_beacon_sim_adds_the_charging_base_node_when_the_profile_has_a_dock_block():
    assert 'my_robot_charging_base_node' in [n.node_executable for n in _bridge_nodes()]      # default: sim
    assert len(_bridge_nodes(beacon='sim')) == 5
    assert len(_bridge_nodes(beacon='ia368ii')) == 4


def test_012_R22_a_profile_without_a_dock_block_starts_no_beacon_instead_of_failing():
    assert len(_bridge_nodes(robot='p3dx', beacon='sim')) == 4


def test_011_R01_robot_resolves_to_its_profile_file():
    mod = _module()
    assert mod.resolve_params(_context()).endswith(os.path.join('robots', 'myrobot.yaml'))     # the default
    for name in ('myrobot', 'p3dx'):
        assert mod.resolve_params(_context(robot=name)).endswith(os.path.join('robots', f'{name}.yaml'))
        assert len(_bridge_nodes(robot=name, beacon='ia368ii')) == 4


def test_011_R01_unknown_robot_fails_at_startup_listing_the_available_names():
    import pytest
    from vacuum_sim_bridge.robot_profile import ProfileError
    with pytest.raises(ProfileError, match=r'unknown robot .nope.; available: myrobot, p3dx'):
        _bridge_nodes(robot='nope')


def test_011_R01_a_params_file_overrides_the_profile_and_robot_only_names_it():
    assert _module().resolve_params(_context(robot='nope', params_file='/tmp/custom.yaml')) == '/tmp/custom.yaml'


@pytest.mark.parametrize('configs, expected', [({}, 0.5), ({'sim_slowdown': '11'}, 5.5)])
def test_012_R34_the_beacon_node_gets_the_hold_time_scaled_by_sim_slowdown(configs, expected):
    from launch.utilities import perform_substitutions
    node, = [n for n in _bridge_nodes(**configs) if n.node_executable == 'my_robot_charging_base_node']
    context = _context(**configs)
    values = {perform_substitutions(context, key): value for entry in node._Node__parameters
              if isinstance(entry, dict) for key, value in entry.items()}
    assert values['beam_hold_s'] == pytest.approx(expected)
