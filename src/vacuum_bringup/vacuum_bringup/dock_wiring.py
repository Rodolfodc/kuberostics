"""Wiring of the dock strategy into skeleton.launch.py (spec 012-R20 to R25, R71, D-45).

The decision (`dock_strategy`, `beacon`, `nav`, `with_sequencer`) is only known when the launch runs, while the Node
actions are built before, so the pieces that depend on it are Substitutions evaluated at that time: the remaps of
`myrobot_server` and `autodocking_server` (a remap to the same topic is a no-op), the extra names of the managers, the
supervisor parameters. The strategy nodes themselves come from an OpaqueFunction.
"""
from typing import Dict, List

from launch.logging import get_logger
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration

STRENGTH = '/myRobot/charging_base/strengthSignal'
ANGLE = '/myRobot/charging_base/relativeAngle'
LEGACY_STRENGTH = '/myRobot/legacy/strengthSignal'
LEGACY_ANGLE = '/myRobot/legacy/relativeAngle'
LEGACY_DOCKING = '/myRobot/legacy/docking_cmd_vel'
MUX_DOCKING = '/myRobot/mux/docking'
_cache: Dict[tuple, object] = {}


def decision(context):
    """The launch decision for this context (012-R20); logged once per distinct set of arguments."""
    from vacuum_dock import launch_support
    get = lambda name: LaunchConfiguration(name).perform(context)    # noqa: E731
    nav = get('nav') == 'true' and get('with_sequencer') == 'true'    # docking_server needs the nav manager started
    key = (get('dock_strategy'), get('beacon'), nav)
    if key not in _cache:
        _cache[key] = launch_support.decide(key[0], key[1], nav, get_logger('vacuum_bringup.dock'))
    return _cache[key]


class _Dock(Substitution):
    def __init__(self, pick):
        self._pick = pick

    def describe(self):
        return 'Dock(' + getattr(self._pick, '__name__', 'decision') + ')'

    def perform(self, context):
        return str(self._pick(decision(context)))


def remap(real: str, legacy: str, sink_when) -> _Dock:
    """`real`, or the legacy sink `legacy` when `sink_when(decision)` holds."""
    return _Dock(lambda d: legacy if sink_when(d) else real)


def ia368ii_remaps(base: Dict[str, list]) -> Dict[str, list]:
    """IA368II_REMAPS extended with the strategy-dependent remaps (node-scoped, 012-R21, R22). Keys are executable
    names, which is how `skeleton.launch.py` looks them up (the node of `myrobot_server` is named `myrobot`)."""
    out = {k: list(v) for k, v in base.items()}
    out['autodocking_server'] = [(base['autodocking_server'][0][0],
                                  remap(MUX_DOCKING, LEGACY_DOCKING, lambda d: d.strategy.dock_goal_enabled))]
    out['myrobot_server'] = [(STRENGTH, remap(STRENGTH, LEGACY_STRENGTH, lambda d: d.beacon == 'sim')),
                      (ANGLE, remap(ANGLE, LEGACY_ANGLE, lambda d: d.beacon == 'sim'))]
    return out


class ManagerNames(Substitution):
    """The `node_names` of a manager: the YAML list plus the names the strategy appends (012-R71)."""

    def __init__(self, base, manager: str):
        """`base`: a list of names, or a function of the launch context that returns it (names known at launch)."""
        self._base, self._manager = base, manager

    def describe(self):
        return f'ManagerNames({self._manager})'

    def perform(self, context):
        from vacuum_dock import launch_support
        base = self._base(context) if callable(self._base) else self._base
        names = list(base) + launch_support.manager_names(decision(context).strategy, self._manager)
        return '[' + ', '.join(names) + ']'


class DockGoalEnabled(Substitution):
    def describe(self):
        return 'DockGoalEnabled'

    def perform(self, context):
        return 'true' if decision(context).strategy.dock_goal_enabled else 'false'


class StartDocked(Substitution):
    """`start_docked` of the supervisor: the argument when given, else the robot starts docked whenever docking is on."""

    def describe(self):
        return 'StartDocked'

    def perform(self, context):
        given = LaunchConfiguration('start_docked').perform(context)
        return given if given else DockGoalEnabled().perform(context)


def beacon_actions(context) -> list:
    """The charging-base beacon node when the beacon is the simulated one (012-R22): the same condition that sinks the
    `myrobot_server` outputs, so each charging-base topic keeps exactly one publisher. A profile without a `dock.*` block has
    no beacon (as in vacuum_sim_bridge/sim_bridges.launch.py)."""
    from launch_ros.actions import Node
    from vacuum_sim_bridge.beacon_core import beam_hold_for
    from vacuum_sim_bridge.robot_profile import load_profile, profile_path
    actions = []
    if decision(context).beacon == 'sim':
        robot = LaunchConfiguration('robot').perform(context)
        path = profile_path(robot)
        if load_profile(path).dock is None:
            get_logger('vacuum_bringup.dock').warning(
                f'beacon:=sim but the profile of robot {robot!r} has no dock.* block: the beacon node is not started')
        else:
            endpoint = {'zmq_host': LaunchConfiguration('beacon_zmq_host').perform(context),
                        'zmq_port': int(LaunchConfiguration('beacon_zmq_port').perform(context))}
            hold = {'beam_hold_s': beam_hold_for(float(LaunchConfiguration('sim_slowdown').perform(context)))}
            actions.append(Node(package='vacuum_sim_bridge', executable='my_robot_charging_base_node',
                                name='my_robot_charging_base_node', output='screen', parameters=[path, endpoint, hold]))
    return actions


def strategy_actions(context):
    """OpaqueFunction body: the beacon node, the nodes of the strategy and dock_monitor (no strategy nodes for
    ia368ii)."""
    from vacuum_dock import launch_support
    from vacuum_sim_bridge.robot_profile import load_profile, profile_path
    manifest = decision(context).strategy
    actions = []
    if manifest.dock_goal_enabled:
        robot = LaunchConfiguration('robot').perform(context)
        loaded = load_profile(profile_path(robot))
        if loaded.dock is None:
            raise RuntimeError(f'robot {robot!r} has no dock.* block in its profile: it cannot dock (spec 012); '
                               f'use dock_strategy:=ia368ii')
        actions = launch_support.strategy_nodes(manifest, loaded.dock, profile_path(robot),
                                                float(LaunchConfiguration('sim_slowdown').perform(context)))
    return beacon_actions(context) + actions
