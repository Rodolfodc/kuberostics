"""Wiring of the dock strategy in skeleton.launch.py: remaps, manager names, supervisor parameters, fallback.
Requirements: 012-R20 to R23, R25, R71 (conformance C15, C16, C19)."""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.utilities import perform_substitutions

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
    assert all(a == b for a, b in r['myrobot'])                         # beacon:=ia368ii after the fallback
    assert dock_wiring.DockGoalEnabled().perform(ctx) == 'false'
    assert dock_wiring.StartDocked().perform(ctx) == 'false'


def test_012_R21_R22_stub_strategy_sends_autodocking_to_the_sink_and_scopes_the_beacon_remaps_to_myrobot():
    module, ctx = context(dock_strategy='stub', beacon='sim')
    r = remaps(ctx, module)
    assert r['autodocking_server'] == [('/myRobot/cmd_vel', dock_wiring.LEGACY_DOCKING)]
    assert r['myrobot'] == [(dock_wiring.STRENGTH, dock_wiring.LEGACY_STRENGTH),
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
    module, ctx = context()
    assert perform(ctx, module.SupervisorTimeouts('undock_timeout_s')) == '60.0'


def test_012_R20_a_robot_without_a_dock_block_cannot_start_a_strategy_but_ia368ii_still_runs():
    module, ctx = context(dock_strategy='stub', beacon='sim', robot='p3dx')
    with pytest.raises(RuntimeError, match='no dock.\\* block'):
        dock_wiring.strategy_actions(ctx)
    module, ctx = context(dock_strategy='ia368ii', robot='p3dx')
    assert dock_wiring.strategy_actions(ctx) == []
