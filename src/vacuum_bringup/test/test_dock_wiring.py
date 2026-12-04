"""Wiring of the dock strategy in skeleton.launch.py: remaps, manager names, supervisor parameters, fallback.
Requirements: 012-R20 to R23, R25, R71 (conformance C15, C16, C19)."""
import importlib.util
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch.conditions import IfCondition
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

from vacuum_bringup import dock_wiring

PKG = pathlib.Path(__file__).resolve().parent.parent


def skeleton():
    spec = importlib.util.spec_from_file_location('skeleton_launch', PKG / 'launch' / 'skeleton.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(**overrides):
    module = skeleton()
    ctx = LaunchContext()
    for entity in module.launch_arguments():
        ctx.launch_configurations[entity.name] = perform_substitutions(ctx, entity.default_value)
    ctx.launch_configurations.update({k: str(v) for k, v in overrides.items()})
    dock_wiring._cache.clear()
    return module, ctx


def perform(ctx, sub):
    from launch.utilities import normalize_to_list_of_substitutions
    return perform_substitutions(ctx, normalize_to_list_of_substitutions(sub))


def remaps(ctx, module):
    out = dock_wiring.ia368ii_remaps(module.IA368II_REMAPS)
    return {name: [(a, perform(ctx, b)) for a, b in pairs] for name, pairs in out.items()}


def test_012_R20_implicit_default_without_nav_falls_back_to_ia368ii_and_keeps_D05():
    module, ctx = context()
    r = remaps(ctx, module)
    assert r['autodocking_server'] == [('/myRobot/cmd_vel', '/myRobot/mux/docking')]
    assert all(a == b for a, b in r['myrobot_server'])                         # beacon:=ia368ii after the fallback
    assert dock_wiring.DockGoalEnabled().perform(ctx) == 'false'
    assert dock_wiring.StartDocked().perform(ctx) == 'false'


def test_012_R21_R22_stub_strategy_sends_autodocking_to_the_sink_and_scopes_the_beacon_remaps_to_myrobot():
    module, ctx = context(dock_strategy='stub', beacon='sim')
    r = remaps(ctx, module)
    assert r['autodocking_server'] == [('/myRobot/cmd_vel', dock_wiring.LEGACY_DOCKING)]
    assert r['myrobot_server'] == [(dock_wiring.STRENGTH, dock_wiring.LEGACY_STRENGTH),
                            (dock_wiring.ANGLE, dock_wiring.LEGACY_ANGLE)]
    assert 'behaviour_server' not in r or r['behaviour_server'] == module.IA368II_REMAPS.get('behaviour_server', [])
    assert dock_wiring.DockGoalEnabled().perform(ctx) == 'true' and dock_wiring.StartDocked().perform(ctx) == 'true'


def test_012_R22_opennav_refuses_the_ia368ii_beacon_and_an_unknown_name_fails_with_the_list():
    from vacuum_dock.core.strategy import StrategyError
    module, ctx = context(dock_strategy='opennav', beacon='ia368ii', nav='true', with_sequencer='true')
    with pytest.raises(StrategyError, match='beacon:=sim'):
        remaps(ctx, module)
    module, ctx = context(dock_strategy='nope')
    with pytest.raises(StrategyError, match='available: ia368ii, opennav, stub'):
        remaps(ctx, module)


def test_012_R23_R71_the_manager_lists_get_the_strategy_names_appended():
    module, ctx = context(dock_strategy='stub', beacon='sim')
    core = perform(ctx, dock_wiring.ManagerNames(module._core_node_names(), 'core'))
    assert core.endswith('supervisor, docking_server, dock_monitor]') and core.startswith('[stop_guard')
    assert perform(ctx, dock_wiring.ManagerNames(module._nav_node_names(), 'nav')) == '[controller_server, planner_server, bt_navigator]'
    module, ctx = context(dock_strategy='ia368ii')
    assert perform(ctx, dock_wiring.ManagerNames(['a'], 'core')) == '[a]'


def test_012_R71_explicit_opennav_needs_nav_with_the_sequencer_and_then_goes_to_the_nav_manager():
    from vacuum_dock.core.strategy import StrategyError
    module, ctx = context(dock_strategy='opennav')
    with pytest.raises(StrategyError, match='nav:=true'):
        dock_wiring.decision(ctx)
    module, ctx = context(dock_strategy='opennav', nav='true', with_sequencer='true')
    assert perform(ctx, dock_wiring.ManagerNames(module._nav_node_names(), 'nav')).endswith('bt_navigator, docking_server]')


def test_012_R24_slowdown_scales_the_supervisor_dock_bounds():
    module, ctx = context(sim_slowdown='8.0')
    assert perform(ctx, module.SupervisorTimeouts('dock_server_wait_s')) == '80.0'
    assert perform(ctx, module.SupervisorTimeouts('undock_timeout_s')) == '480.0'
    assert perform(ctx, module.SupervisorTimeouts('dock_feedback_stale_s')) == '80.0'
    assert perform(ctx, module.SupervisorTimeouts('undock_retry_delay_s')) == '24.0'                  # 012-R82
    assert 'undock_retry_delay_s' in module.supervisor_parameters()[0]
    assert perform(ctx, module.SupervisorTimeouts('dock_redock_cooldown_s')) == '480.0'              # 012-R84
    assert 'dock_redock_cooldown_s' in module.supervisor_parameters()[0]
    assert perform(ctx, module.SupervisorTimeouts('explore_client_recreate_s')) == '80.0'            # 005-R34
    assert 'explore_client_recreate_s' in module.supervisor_parameters()[0]
    module, ctx = context()
    assert perform(ctx, module.SupervisorTimeouts('undock_timeout_s')) == '60.0'
    assert perform(ctx, module.SupervisorTimeouts('dock_redock_cooldown_s')) == '60.0'
    assert [p for p in module.supervisor_parameters()[0] if p == 'dock_feedback_stale_s']


def test_012_R80_the_launch_passes_the_pocket_exit_timeout_scaled_by_the_slowdown():
    module, ctx = context(sim_slowdown='11.0')
    assert 'pocket_exit_timeout_s' in module.supervisor_parameters()[0]       # without it the node default 30 s is used
    assert perform(ctx, module.SupervisorTimeouts('pocket_exit_timeout_s')) == '330.0'


def test_012_R20_a_robot_without_a_dock_block_cannot_start_a_strategy_but_ia368ii_still_runs():
    module, ctx = context(dock_strategy='stub', beacon='sim', robot='p3dx')
    with pytest.raises(RuntimeError, match='no dock.\\* block'):
        dock_wiring.strategy_actions(ctx)
    module, ctx = context(dock_strategy='ia368ii', robot='p3dx')
    assert dock_wiring.strategy_actions(ctx) == []


def launched_remaps(ctx, module):
    """The remappings of the IA368II Node actions the skeleton launches, by executable."""
    out = {}
    for node in module.ia368ii_nodes(IfCondition('true')):
        pairs = node._Node__remappings or []
        out[node._Node__node_executable] = [(perform(ctx, a), perform(ctx, b)) for a, b in pairs]
    return out


@pytest.mark.parametrize('overrides, sunk', [
    ({'dock_strategy': 'stub'}, True),
    ({'dock_strategy': 'opennav', 'nav': 'true', 'with_sequencer': 'true'}, True),
    ({'dock_strategy': 'ia368ii', 'beacon': 'sim'}, True),
    ({}, False),                                            # implicit default without nav: beacon ia368ii
])
def test_012_R22_the_launched_myrobot_server_node_sinks_its_beacon_outputs(overrides, sunk):
    module, ctx = context(**overrides)
    nodes = launched_remaps(ctx, module)
    legacy = (dock_wiring.LEGACY_STRENGTH, dock_wiring.LEGACY_ANGLE) if sunk else (dock_wiring.STRENGTH,
                                                                                   dock_wiring.ANGLE)
    assert nodes['myrobot_server'] == [(dock_wiring.STRENGTH, legacy[0]), (dock_wiring.ANGLE, legacy[1])]
    charging = {dock_wiring.STRENGTH, dock_wiring.ANGLE}
    for executable, pairs in nodes.items():                 # node-scoped: nobody else is remapped off the beacon
        if executable != 'myrobot_server':
            assert not charging & {a for a, _ in pairs}, executable


def beacon_nodes(ctx):
    """The charging-base beacon nodes among the actions the dock wiring adds."""
    actions = dock_wiring.strategy_actions(ctx)
    return [a for a in actions if isinstance(a, Node) and a._Node__node_executable == 'my_robot_charging_base_node']


@pytest.mark.parametrize('overrides', [
    {'dock_strategy': 'stub'},
    {'dock_strategy': 'stub', 'beacon': 'sim'},
    {'dock_strategy': 'opennav', 'nav': 'true', 'with_sequencer': 'true'},
    {'dock_strategy': 'ia368ii', 'beacon': 'sim'},
])
def test_012_R22_beacon_sim_starts_exactly_one_charging_base_node_with_the_robot_profile(overrides):
    module, ctx = context(**overrides)
    found = beacon_nodes(ctx)
    assert len(found) == 1
    node = found[0]
    assert node.node_package == 'vacuum_sim_bridge'
    assert perform(ctx, node._Node__node_name) == 'my_robot_charging_base_node'
    assert str(node._Node__parameters[0].param_file[0].text).endswith('config/robots/myrobot.yaml')
    static = [e for e in module.generate_launch_description().entities if isinstance(e, Node)
              and e._Node__node_executable == 'my_robot_charging_base_node']
    assert static == []                                     # the wiring is the only place that adds it


@pytest.mark.parametrize('overrides', [
    {},                                                     # implicit default without nav: falls back, beacon ia368ii
    {'dock_strategy': 'ia368ii', 'beacon': 'ia368ii'},
    {'dock_strategy': 'stub', 'beacon': 'ia368ii'},
])
def test_012_R22_beacon_ia368ii_starts_no_charging_base_node(overrides):
    if overrides.get('dock_strategy') == 'stub':
        from vacuum_dock.core.strategy import StrategyError
        _, ctx = context(**overrides)
        with pytest.raises(StrategyError):
            dock_wiring.strategy_actions(ctx)
    else:
        _, ctx = context(**overrides)
        assert beacon_nodes(ctx) == []


def test_012_R22_a_robot_without_a_dock_block_gets_no_beacon_node():
    _, ctx = context(dock_strategy='ia368ii', beacon='sim', robot='p3dx')
    assert beacon_nodes(ctx) == []


@pytest.mark.parametrize('overrides, expected', [
    ({}, ('localhost', 23000)),
    ({'beacon_zmq_host': '10.0.0.7', 'beacon_zmq_port': '23010'}, ('10.0.0.7', 23010)),
])
def test_012_R22_the_beacon_node_gets_the_zmq_endpoint_of_the_launch_arguments(overrides, expected):
    _, ctx = context(dock_strategy='ia368ii', beacon='sim', **overrides)
    node, = beacon_nodes(ctx)
    values = {}
    for entry in node._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                values[perform(ctx, key)] = value
    host = yaml.safe_load(perform(ctx, values['zmq_host']))          # launch_ros keeps strings YAML-encoded
    assert (host, values['zmq_port']) == expected


@pytest.mark.parametrize('slowdown', [1.0, 11.0])
def test_012_R34_the_beacon_hold_stays_below_the_estimator_signal_timeout(slowdown):
    from vacuum_dock.core.detection_policy import SIGNAL_TIMEOUT_S
    from vacuum_sim_bridge.beacon_core import beam_hold_for
    _, ctx = context(dock_strategy='ia368ii', beacon='sim', sim_slowdown=slowdown)
    node, = beacon_nodes(ctx)
    values = {perform(ctx, key): value for entry in node._Node__parameters if isinstance(entry, dict)
              for key, value in entry.items()}
    assert values['beam_hold_s'] == pytest.approx(beam_hold_for(slowdown))
    assert values['beam_hold_s'] < SIGNAL_TIMEOUT_S * slowdown
