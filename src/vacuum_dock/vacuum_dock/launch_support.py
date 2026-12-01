"""Launch helpers of spec 012 shared by `dock.launch.py` and `skeleton.launch.py` (D-44): the decision, the strategy
nodes with their remaps, the manager node lists. Imports launch_ros lazily so the pure parts stay importable."""
import os
import tempfile
from typing import List, Optional

import yaml

from vacuum_dock.core.dock_config import check_slowdown, server_parameters
from vacuum_dock.core.strategy import LaunchDecision, Manifest, decide_launch

DOCKING_REMAPS = [('cmd_vel', '/myRobot/mux/docking'), ('dock_robot', '/myRobot/dock'),
                  ('undock_robot', '/myRobot/undock'), ('battery_state', '/myRobot/battery_state'),
                  ('detected_dock_pose', '/myRobot/dock/detected_pose')]


def package_exists(name: str) -> bool:
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        get_package_prefix(name)
        return True
    except PackageNotFoundError:
        return False


def decide(strategy: str, beacon: str, nav: bool, log) -> LaunchDecision:
    """012-R20: the launch decision; an unusable implicit default logs an ERROR and falls back to ia368ii (D-45)."""
    decision = decide_launch(strategy, beacon, nav, None, package_exists)
    if decision.fallback_reason:
        log.error(f'DOCK_STRATEGY_FALLBACK: {decision.fallback_reason}')
    log.info(f'dock strategy {decision.strategy.name!r}, beacon {decision.beacon!r}, '
             f'dock_goal_enabled {decision.strategy.dock_goal_enabled}')
    return decision


def static_params_path(name: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('vacuum_dock'), 'config', name)


def write_server_params(manifest: Manifest, dock, sim_slowdown: float) -> str:
    """The merged `docking_server` parameters (012-R24, R25) as a temporary params file; returns its path."""
    static = {}
    for node in manifest.nodes:
        for params in node.params:
            with open(static_params_path(params)) as handle:
                static = yaml.safe_load(handle)
    merged = server_parameters(static, dock, manifest.timeout_params, sim_slowdown)
    handle, path = tempfile.mkstemp(prefix='docking_server_', suffix='.yaml')
    with os.fdopen(handle, 'w') as out:
        yaml.safe_dump(merged, out)
    return path


def strategy_nodes(manifest: Manifest, dock, profile_path: str, sim_slowdown: float,
                   extra_remaps: Optional[list] = None) -> List:
    """The `launch_ros` Nodes of the manifest, `docking_server` with the remaps (012-R71)."""
    from launch_ros.actions import Node
    check_slowdown(sim_slowdown)
    nodes = []
    for spec in manifest.nodes:
        parameters = []
        if spec.name == 'docking_server' and spec.params:
            parameters.append(write_server_params(manifest, dock, sim_slowdown))
        if spec.uses_profile:
            parameters.append(profile_path)
        if spec.timeouts:                                  # after the files: the scaled value wins
            parameters.append({name: value * sim_slowdown for name, value in spec.timeouts})
        remaps = DOCKING_REMAPS if spec.name == 'docking_server' and spec.package == 'opennav_docking' else []
        nodes.append(Node(package=spec.package, executable=spec.executable, name=spec.name, output='screen',
                          parameters=parameters, remappings=remaps + (extra_remaps or [])))
    nodes.append(Node(package='vacuum_dock', executable='dock_monitor', name='dock_monitor', output='screen',
                      parameters=[{'strategy': manifest.name}]))
    return nodes


def manager_names(manifest: Manifest, manager: str) -> List[str]:
    """Names appended to the `node_names` of `manager` (a list append, 012-R71, R23); dock_monitor is core's."""
    names = manifest.node_names_for(manager)
    if manager == 'core' and manifest.dock_goal_enabled:
        names.append('dock_monitor')
    return names


def manager_groups(manifest: Manifest) -> List[tuple]:
    """(manager, node names) for every manager that has nodes of this strategy; core first (005-R35 order)."""
    groups = [(manager, manager_names(manifest, manager)) for manager in ('core', 'nav')]
    return [(manager, names) for manager, names in groups if names]
