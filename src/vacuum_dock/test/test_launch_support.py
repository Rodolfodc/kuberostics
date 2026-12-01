"""Launch helpers (012-R20, R23, R24, R71) and dock.launch.py."""
import importlib.util
import os

import pytest

pytest.importorskip('launch_ros')

from vacuum_dock import launch_support
from vacuum_dock.core.strategy import resolve_strategy

HERE = os.path.dirname(os.path.abspath(__file__))
STRATEGIES = os.path.join(HERE, '..', 'strategies')


def test_012_R23_manager_names_per_manager_and_dock_monitor_is_core():
    nav = resolve_strategy('opennav', STRATEGIES)
    assert launch_support.manager_names(nav, 'nav') == ['docking_server']
    assert launch_support.manager_names(nav, 'core') == ['dock_pose_estimator', 'dock_monitor']
    stub = resolve_strategy('stub', STRATEGIES)
    assert launch_support.manager_names(stub, 'core') == ['docking_server', 'dock_monitor']
    legacy = resolve_strategy('ia368ii', STRATEGIES)
    assert launch_support.manager_names(legacy, 'core') == []


def test_012_R20_decide_logs_an_error_for_a_fallback_and_raises_for_an_explicit_unknown_name():
    from vacuum_dock.core.strategy import StrategyError

    class Log:
        def __init__(self):
            self.errors, self.infos = [], []
            self.error, self.info = self.errors.append, self.infos.append
    log = Log()
    with pytest.raises(StrategyError, match='available'):
        launch_support.decide('nope', 'sim', True, log)
    decision = launch_support.decide('', '', False, log)            # implicit default, no nav: fallback
    assert decision.strategy.name == 'ia368ii' and log.errors and 'DOCK_STRATEGY_FALLBACK' in log.errors[0]


def installed() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('vacuum_dock')
        return True
    except Exception:               # noqa: B902
        return False


def node_names(nodes):
    """`Node.node_name` raises before the action runs, so this reads the declared name."""
    from launch import LaunchContext
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    return [perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(n._Node__node_name))
            for n in nodes]


@pytest.mark.skipif(not installed(), reason='vacuum_dock is not installed (run through colcon)')
def test_012_R26_dock_launch_description_declares_its_arguments_and_starts_the_stub_by_default():
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    spec = importlib.util.spec_from_file_location('dock_launch', os.path.join(HERE, '..', 'launch', 'dock.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    desc = mod.generate_launch_description()
    context = LaunchContext()
    names = {}
    for e in desc.entities:
        if hasattr(e, 'default_value'):
            names[e.name] = perform_substitutions(context, e.default_value)
            context.launch_configurations[e.name] = names[e.name]
    assert names == {'dock_strategy': 'stub', 'robot': 'myrobot', 'sim_slowdown': '1.0'}
    from launch_ros.actions import Node
    nodes = [n for n in mod._start(context) if isinstance(n, Node)]
    assert sorted(node_names(nodes)) == ['dock_monitor', 'docking_server', 'lifecycle_manager_core']
    context.launch_configurations['dock_strategy'] = 'opennav'
    nodes = [n for n in mod._start(context) if isinstance(n, Node)]
    assert sorted(node_names(nodes)) == ['dock_monitor', 'dock_pose_estimator', 'docking_server',
                                         'lifecycle_manager_core', 'lifecycle_manager_nav']


def test_012_R23_R26_each_manager_the_manifest_references_gets_its_own_node_list():
    nav = resolve_strategy('opennav', STRATEGIES)
    assert launch_support.manager_groups(nav) == [('core', ['dock_pose_estimator', 'dock_monitor']),
                                                  ('nav', ['docking_server'])]
    stub = resolve_strategy('stub', STRATEGIES)
    assert launch_support.manager_groups(stub) == [('core', ['docking_server', 'dock_monitor'])]
    assert launch_support.manager_groups(resolve_strategy('ia368ii', STRATEGIES)) == []


@pytest.mark.skipif(not installed(), reason='vacuum_dock is not installed (run through colcon)')
@pytest.mark.parametrize('strategy, node', [('opennav', 'dock_pose_estimator'), ('stub', 'docking_server')])
def test_012_R24_the_beacon_signal_timeout_of_the_nodes_is_scaled_by_sim_slowdown(strategy, node):
    from launch import LaunchContext
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from vacuum_dock.core.detection_policy import SIGNAL_TIMEOUT_S
    from vacuum_sim_bridge.dock_profile import DockProfile
    from vacuum_sim_bridge.robot_profile import profile_path
    manifest = resolve_strategy(strategy, STRATEGIES)
    nodes = launch_support.strategy_nodes(manifest, DockProfile(), profile_path('myrobot'), 11.0)
    context = LaunchContext()
    found = dict(zip(node_names(nodes), nodes))[node]
    values = {}
    for entry in found._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                values[perform_substitutions(context, normalize_to_list_of_substitutions(key))] = value
    assert values['signal_timeout_s'] == pytest.approx(SIGNAL_TIMEOUT_S * 11.0)
    with pytest.raises(ValueError, match='sim_slowdown'):
        launch_support.strategy_nodes(manifest, DockProfile(), profile_path('myrobot'), 0.5)
