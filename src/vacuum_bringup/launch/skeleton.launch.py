"""skeleton.launch.py (spec 001): brings up the whole skeleton with one command (001-R01).

    ros2 launch vacuum_bringup skeleton.launch.py [with_ia368ii:=false] [with_wheel_bridge:=false]
                                                  [with_teleop:=true] [with_sequencer:=true]
                                                  [nav:=true] [real_coverage:=true] [real_nodes:=true] [sim_slowdown:=11]
                                                  [wheel_bridge:=vacuum] [robot:=p3dx] [map_tf:=true] [map_source:=static]
                                                  [cloud:=true] [cloud_params_file:=<yaml>] [policy_path:=<file>]
                                                  [mapping:=true] [map_file:=<map.yaml>] [maps_dir:=<dir>]
                                                  [strategy:=policy] [rviz:=true]

Blocks, each built by its own function:
  - IA368II nodes + their lifecycle manager   (with_ia368ii, default true: 001-R01 asks for them)
  - our nodes + lifecycle_manager_core        (always)
  - twist_mux                                 (always; the ONLY publisher of /myRobot/cmd_vel, Art. VI)
  - wheel bridge                              (needs CoppeliaSim): wheel_bridge:=stock (default) is the 2025S2 node
                                                of my_robot_pkg (D-06; with_ia368ii and with_wheel_bridge), wheel_bridge:=vacuum
                                                is the same-name replacement of vacuum_sim_bridge for the combined model
                                                (D-27; with_wheel_bridge only, it does not need the IA368II checkout)
  - nav.launch.py                            (nav, default false): Nav2 under lifecycle_manager_nav; sim_slowdown is
                                                forwarded to it, to the real coverage launch (real_coverage), to the
                                                real stuck/escape launch (real_nodes) and to the supervisor's escape_timeout_s
  - map_tf.launch.py                         (map_tf, default false): static map -> my_robot_odom (dead reckoning only);
                                                map_source:=slam fails and points to mapping:=true
  - vacuum_mapping mapping.launch.py         (mapping, default false, spec 003): slam_toolbox (map_file empty) or
                                                map_server on map_file; its nodes join lifecycle_manager_core before the
                                                supervisor, so the map exists before the sequencer starts Nav2. It owns
                                                map -> my_robot_odom, so it excludes map_tf
  - cloud_sync.launch.py + lifecycle_manager_optional (cloud, default false, 009b-R01): the optional cloud sync node
                                                under its own manager (autostart true; with the sequencer autostart false and
                                                the manager joins the sequencer's list); policy_path is resolved once to an
                                                absolute path (009b-R07), the same string given to the real escape_server
                                                (real_nodes), which also gets strategy (scripted default, 008-R14)
  - rviz.launch.py                            (rviz, default false): RViz2 view, display only; needs DISPLAY and rviz2
  - teleop_twist_keyboard                     (with_teleop, default false; needs a terminal on stdin)
  - lifecycle_sequencer + nav manager (with_sequencer, default false): the managers that have nodes start in
    order core -> nav (005-R35; optional is not launched while it has no nodes, see sequencer_nodes()); lifecycle_manager_core then runs with autostart false

The IA368II packages are not in rosdep (they come from `vcs import`, Art. II), so everything that references
them is conditional and resolved lazily: this file imports and builds without them, and the launch_testing
the live-graph tests run with `with_ia368ii:=false` or against the installed checkout.
"""
import os
from typing import List

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.logging import get_logger
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from vacuum_bringup import dock_wiring

CMD_VEL = '/myRobot/cmd_vel'

# (executable, node name). The IA368II launch names the myrobot_server node `myrobot`, and that is the
# name its lifecycle_manager.yaml lists in node_names.
IA368II_NODES = (
    ('myrobot_server', 'myrobot'),
    ('behaviour_server', 'behaviour_server'),
    ('cleaning_server', 'cleaning_server'),
    ('autodocking_server', 'autodocking_server'),
    ('charging_server', 'charging_server'),
    ('charged_server', 'charged_server'),
)

# Remappings that adapt IA368II without touching it (Art. II). Both nodes publish /myRobot/cmd_vel by default.
IA368II_REMAPS = {
    'cleaning_server': [(CMD_VEL, '/myRobot/legacy/cleaning_cmd_vel')],    # D-04: sink, nobody subscribes
    'autodocking_server': [(CMD_VEL, '/myRobot/mux/docking')],             # D-05
}

# (package, executable): our nodes, all LifecycleNodes under lifecycle_manager_core.
CORE_NODES = (
    ('vacuum_safety', 'stop_guard'),
    ('vacuum_stubs', 'coverage_server'),
    ('vacuum_stubs', 'escape_server'),
    ('vacuum_stubs', 'stuck_detector'),
    ('vacuum_supervisor', 'supervisor'),
)


def launch_arguments():
    return [
        DeclareLaunchArgument('with_ia368ii', default_value='true',
                              description='Start the IA368II nodes and their lifecycle manager'),
        DeclareLaunchArgument('with_wheel_bridge', default_value='true',
                              description='Start the 2025S2 wheel bridge (needs CoppeliaSim); '
                                          'ignored when with_ia368ii is false'),
        DeclareLaunchArgument('wheel_bridge', default_value='stock', choices=['stock', 'vacuum'],
                              description='Which wheel bridge with_wheel_bridge starts: the 2025S2 one (stock) or '
                                          'vacuum_sim_bridge (vacuum, D-27); only one runs, they share the node name'),
        DeclareLaunchArgument('with_teleop', default_value='false',
                              description='Start teleop_twist_keyboard (needs a terminal); off by default: the robot is autonomous'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='Include nav.launch.py (Nav2 under lifecycle_manager_nav, 005-R35); needs '
                                          '/map and the map -> odom TF from outside'),
        DeclareLaunchArgument('map_tf', default_value='false',
                              description='Include map_tf.launch.py (map -> my_robot_odom, what nav needs)'),
        DeclareLaunchArgument('map_source', default_value='static', choices=['static', 'slam'],
                              description='Source of map -> my_robot_odom when map_tf is true (slam: use mapping:=true)'),
        DeclareLaunchArgument('mapping', default_value='false', choices=['true', 'false'],
                              description='Include vacuum_mapping mapping.launch.py: /map and map -> my_robot_odom '
                                          '(spec 003); excludes map_tf'),
        DeclareLaunchArgument('explore_on_start', default_value='false', choices=['true', 'false'],
                              description='Supervisor explore_on_start (003-R14): explore the map with the '
                                          'exploration_server (started by mapping:=true) at the first CLEANING while '
                                          'it is not explored; needs mapping:=true and nav:=true'),
        DeclareLaunchArgument('map_file', default_value='',
                              description='With mapping:=true: saved map YAML (map_server); empty = SLAM'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='With mapping:=true: name of the map files; empty = stem of map_file, else house'),
        DeclareLaunchArgument('maps_dir', default_value='',
                              description='With mapping:=true: directory of the map files; empty = that of map_file, '
                                          'else ./maps'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='With mapping:=true: slam_toolbox parameters file; empty = the packaged '
                                          'vacuum_mapping/config/slam_toolbox.yaml'),
        DeclareLaunchArgument('real_coverage', default_value='false',
                              description='Run the real coverage_server of vacuum_coverage instead of the stub'),
        DeclareLaunchArgument('real_nodes', default_value='false',
                              description='Run the real escape_server and stuck_detector of vacuum_coverage instead '
                                          'of the stubs (same node names); implies real_coverage'),
        DeclareLaunchArgument('sim_slowdown', default_value='1.0',
                              description='Factor > 0 forwarded to mapping, nav and coverage launches: scales their '
                                          'wall-clock timeouts for a slow simulator (1.0 = real time); also the '
                                          'real escape/stuck nodes and the supervisor escape_timeout_s'),
        DeclareLaunchArgument('cloud', default_value='false',
                              description='Include cloud_sync.launch.py (with_manager:=false) and start '
                                          'lifecycle_manager_optional with node_names [cloud_sync] (009b-R01)'),
        DeclareLaunchArgument('cloud_params_file', default_value='',
                              description='Parameters file forwarded to cloud_sync (mqtt_host, weights_url, robot_id)'),
        DeclareLaunchArgument('policy_path', default_value='',
                              description='Escape policy file shared by cloud_sync and the real escape_server '
                                          '(real_nodes); empty = $ROS_HOME/vacuum/escape_policy.json '
                                          '(else ~/.ros/vacuum/escape_policy.json); resolved to an absolute path'),
        DeclareLaunchArgument('strategy', default_value='scripted', choices=['scripted', 'policy'],
                              description='Escape strategy of the real escape_server (real_nodes, 008-R14); '
                                          'policy reads policy_path only in mode CHARGED'),
        DeclareLaunchArgument('robot', default_value='myrobot',
                              description='Robot profile (spec 011): vacuum_sim_bridge config/robots/<robot>.yaml '
                                          '(myrobot, p3dx) for the vacuum wheel bridge; its robot_radius_m goes to '
                                          'coverage_server and the Nav2 costmaps; unknown name fails the launch'),
        DeclareLaunchArgument('dock_strategy', default_value='',
                              description='Dock strategy (spec 012, vacuum_dock/strategies): opennav, stub, ia368ii. '
                                          'Empty = the default opennav (needs nav:=true with_sequencer:=true, else '
                                          'an ERROR is logged and ia368ii starts); a name given here must be able '
                                          'to start or the launch fails with the reason'),
        DeclareLaunchArgument('beacon', default_value='',
                              description='Charging-base beacon: sim (default; this launch starts '
                                          'my_robot_charging_base_node and myrobot_server outputs go to legacy sinks) '
                                          'or ia368ii (random values of the IA368II server). When '
                                          'sim_bridges.launch.py also runs, give THAT one beacon:=ia368ii, or two '
                                          'beacon nodes publish'),
        DeclareLaunchArgument('beacon_zmq_host', default_value='localhost',
                              description='CoppeliaSim ZeroMQ host of the beacon node'),
        DeclareLaunchArgument('beacon_zmq_port', default_value='23000',
                              description='CoppeliaSim ZeroMQ port of the beacon node'),
        DeclareLaunchArgument('start_docked', default_value='',
                              description='Supervisor start_docked: empty = true whenever a dock strategy is active '
                                          '(the simulator starts the robot on the dock)'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Include rviz.launch.py (RViz2 view; needs DISPLAY and rviz2)'),
        DeclareLaunchArgument('with_sequencer', default_value='false',
                              description='Start lifecycle_sequencer (plus lifecycle_manager_nav with nav:=true) '
                                          'and let the sequencer (not autostart) start the managers'),
    ]


def ia368ii_nodes(condition):
    nodes = []
    remaps = dock_wiring.ia368ii_remaps(IA368II_REMAPS)
    for executable, name in IA368II_NODES:
        nodes.append(Node(package='myrobot_bringup', executable=executable, name=name, output='screen',
                          remappings=remaps.get(executable, []), condition=condition))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager',
        output='screen', condition=condition,
        parameters=[PathJoinSubstitution([FindPackageShare('myrobot_bringup'), 'config',
                                          'lifecycle_manager.yaml'])]))
    return nodes


STUB_CONDITION = {'coverage_server': 'coverage', 'escape_server': 'nodes', 'stuck_detector': 'nodes'}


class SupervisorTimeouts(Substitution):
    """The supervisor's wall-clock timeouts scaled by `sim_slowdown` (vacuum_supervisor.slowdown): evaluates to the
    number of one parameter, or fails the launch with a clear message for an invalid factor."""

    def __init__(self, name):
        self._name = name

    def describe(self):
        return f'SupervisorTimeouts({self._name})'

    def perform(self, context):
        from vacuum_supervisor.slowdown import (DOCK_WALL_CLOCK_PARAMS, WALL_CLOCK_PARAMS, scaled_dock_params,
                                                scaled_timeout_params)
        factor = LaunchConfiguration('sim_slowdown').perform(context)
        scaled = {**scaled_timeout_params(factor), **scaled_dock_params(factor)}
        return repr(scaled.get(self._name, {**WALL_CLOCK_PARAMS, **DOCK_WALL_CLOCK_PARAMS}[self._name]))


class RobotProfileFile(Substitution):
    """Path of the profile file of `robot` (011-R01): the parameters of the vacuum wheel bridge. An unknown name
    raises ProfileError with the list of names, which fails the launch."""

    def describe(self):
        return 'RobotProfileFile(robot)'

    def perform(self, context):
        from vacuum_sim_bridge.robot_profile import profile_path
        return profile_path(LaunchConfiguration('robot').perform(context))


class RobotRadius(Substitution):
    """robot_radius_m of the profile of `robot` (011-R06), handed to coverage_launch and nav_launch."""

    def describe(self):
        return 'RobotRadius(robot)'

    def perform(self, context):
        from vacuum_sim_bridge.robot_profile import robot_radius_m
        return repr(robot_radius_m(LaunchConfiguration('robot').perform(context)))


def check_robot(context, *args, **kwargs):
    """Resolves the profile at startup so an unknown robot fails the launch whatever else is started (011-R01)."""
    from vacuum_sim_bridge.robot_profile import load_profile, profile_path
    robot = LaunchConfiguration('robot').perform(context)
    loaded = load_profile(profile_path(robot), get_logger('vacuum_bringup.skeleton').info)
    get_logger('vacuum_bringup.skeleton').info(f'robot {robot}: robot_radius_m {loaded.robot_radius_m}')
    return []


def supervisor_parameters():
    """escape_timeout_s grows with sim_slowdown, like the escape budgets it must stay above (001-R09)."""
    return [{'escape_timeout_s': ParameterValue(SupervisorTimeouts('escape_timeout_s'), value_type=float),
             'explore_on_start': ParameterValue(LaunchConfiguration('explore_on_start'), value_type=bool),
             'dock_goal_enabled': ParameterValue(dock_wiring.DockGoalEnabled(), value_type=bool),
             'start_docked': ParameterValue(dock_wiring.StartDocked(), value_type=bool),
             'dock_server_wait_s': ParameterValue(SupervisorTimeouts('dock_server_wait_s'), value_type=float),
             'undock_timeout_s': ParameterValue(SupervisorTimeouts('undock_timeout_s'), value_type=float),
             'dock_feedback_stale_s': ParameterValue(SupervisorTimeouts('dock_feedback_stale_s'), value_type=float),
             'pocket_exit_timeout_s': ParameterValue(SupervisorTimeouts('pocket_exit_timeout_s'), value_type=float),
             'undock_retry_delay_s': ParameterValue(SupervisorTimeouts('undock_retry_delay_s'), value_type=float),
             'dock_redock_cooldown_s': ParameterValue(SupervisorTimeouts('dock_redock_cooldown_s'),
                                                      value_type=float),     # 012-R84
             'explore_client_recreate_s': ParameterValue(SupervisorTimeouts('explore_client_recreate_s'),
                                                         value_type=float)}]


def _core_node_names():
    import yaml
    path = os.path.join(get_package_share_directory('vacuum_bringup'), 'config', 'lifecycle_core.yaml')
    with open(path) as handle:
        return list(yaml.safe_load(handle)['lifecycle_manager_core']['ros__parameters']['node_names'])


def _nav_node_names():
    import yaml
    path = os.path.join(get_package_share_directory('vacuum_bringup'), 'config', 'lifecycle_nav.yaml')
    with open(path) as handle:
        return list(yaml.safe_load(handle)['lifecycle_manager_nav']['ros__parameters']['node_names'])


class CoreNodeNames(Substitution):
    """node_names of lifecycle_manager_core: config/lifecycle_core.yaml and, with mapping:=true, the mapping nodes of
    the selected mode just before the supervisor (003-R26)."""

    def describe(self):
        return 'CoreNodeNames'

    def names(self, context):
        path = os.path.join(get_package_share_directory('vacuum_bringup'), 'config', 'lifecycle_core.yaml')
        with open(path, encoding='utf-8') as handle:
            names = yaml.safe_load(handle)['lifecycle_manager_core']['ros__parameters']['node_names']
        if LaunchConfiguration('mapping').perform(context) == 'true':
            from vacuum_mapping.core.mapping_plan import managed_nodes, mapping_mode
            at = names.index('supervisor')
            names[at:at] = managed_nodes(mapping_mode(LaunchConfiguration('map_file').perform(context)),
                                         exploration=True)
        return names

    def perform(self, context):
        return yaml.safe_dump(self.names(context), default_flow_style=True)


def check_mapping(context, *args, **kwargs):
    """One broadcaster of map -> my_robot_odom, and no silently ignored map_file."""
    mapping = LaunchConfiguration('mapping').perform(context) == 'true'
    # the same evaluation as the condition of the map_tf include ('1' includes it too)
    if mapping and IfCondition(LaunchConfiguration('map_tf')).evaluate(context):
        raise RuntimeError('mapping:=true already publishes map -> my_robot_odom: drop map_tf:=true')
    if not mapping and LaunchConfiguration('map_file').perform(context):
        raise RuntimeError('map_file needs mapping:=true')
    explore = LaunchConfiguration('explore_on_start').perform(context).lower() == 'true'
    if explore and not mapping:
        raise RuntimeError('explore_on_start needs mapping:=true (the exploration_server starts with the mapping)')
    if explore and LaunchConfiguration('nav').perform(context).lower() != 'true':
        raise RuntimeError('explore_on_start needs nav:=true (frontier goals are Nav2 NavigateToPose goals)')
    return []


def mapping_include(condition):
    """Spec 003: the nodes only; lifecycle_manager_core of this file starts them (CoreNodeNames)."""
    arguments = {name: LaunchConfiguration(name) for name in ('map_file', 'map_name', 'maps_dir', 'sim_slowdown',
                                                          'slam_params_file')}
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('vacuum_mapping'), 'launch',
                                                            'mapping.launch.py'])),
        launch_arguments={**arguments, 'with_manager': 'false', 'with_exploration': 'true'}.items(), condition=condition)


def core_nodes(stub_coverage, stub_nodes):
    """Our core nodes. Stubs of coverage_server (real_coverage or real_nodes) and of escape_server and
    stuck_detector (real_nodes) run only when their real replacement does not; the node names, and so
    config/lifecycle_core.yaml, are the same for both variants."""
    conditions = {'coverage': stub_coverage, 'nodes': stub_nodes}
    nodes = [Node(package=package, executable=executable, name=executable, output='screen',
                  parameters=supervisor_parameters() if executable == 'supervisor' else [],
                  condition=conditions.get(STUB_CONDITION.get(executable)))
             for package, executable in CORE_NODES]
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_core',
        output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('vacuum_bringup'), 'config',
                                          'lifecycle_core.yaml']),
                    # the YAML says autostart true (stand-alone use); with the sequencer it must be false
                    {'autostart': ParameterValue(PythonExpression(
                        ["'", LaunchConfiguration('with_sequencer'), "' != 'true'"]), value_type=bool),
                     # the YAML list with the mapping nodes before the supervisor (003-R26), then the names the dock
                     # strategy appends (012-R71, R23)
                     'node_names': ParameterValue(dock_wiring.ManagerNames(CoreNodeNames().names, 'core'),
                                                  value_type=List[str])}]))
    return nodes


class ResolvedPolicyPath(Substitution):
    """The `policy_path` argument resolved to ONE absolute path (009b-R07), evaluated lazily so that this file still
    imports without vacuum_cloud_sync (it is only needed when cloud:=true)."""

    def describe(self):
        return 'ResolvedPolicyPath'

    def perform(self, context):
        from vacuum_cloud_sync.paths import resolve_policy_path
        return resolve_policy_path(LaunchConfiguration('policy_path').perform(context))


def sequencer_nodes(nav_manager_condition, seq_nav, seq_no_nav, seq_cloud_nav, seq_cloud_no_nav):
    """The sequencer and the managers it starts (autostart false, in their YAML).

    A Nav2 lifecycle_manager with `node_names: []` ABORTS at startup (exit -6: the empty YAML array has no
    type), so a manager without nodes is never launched and never listed: lifecycle_manager_optional is launched
    (and listed) only with cloud:=true (009b-R01), where it has the node cloud_sync, and lifecycle_manager_nav only
    with nav:=true. The sequencer's `managers` parameter is overridden to match (ManagerSequencer also skips a live
    manager that reports no nodes, but that cannot happen with a Nav2 manager). One sequencer per combination of
    nav and cloud; exactly one has its condition true."""
    def config(name):
        return PathJoinSubstitution([FindPackageShare('vacuum_bringup'), 'config', name])

    def sequencer(managers, cond):
        return Node(package='vacuum_bringup', executable='lifecycle_sequencer', name='lifecycle_sequencer',
                    output='screen', parameters=[config('lifecycle_sequencer.yaml'), {'managers': managers}],
                    condition=cond)
    nodes = [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav',
                  output='screen', parameters=[config('lifecycle_nav.yaml'),
                              # the names the dock strategy appends to the YAML list (012-R71, R23)
                              {'node_names': ParameterValue(dock_wiring.ManagerNames(_nav_node_names(), 'nav'),
                                                            value_type=List[str])}],
                  condition=nav_manager_condition),
             sequencer(['lifecycle_manager_core', 'lifecycle_manager_nav'], seq_nav),
             sequencer(['lifecycle_manager_core'], seq_no_nav),
             sequencer(['lifecycle_manager_core', 'lifecycle_manager_nav', 'lifecycle_manager_optional'],
                       seq_cloud_nav),
             sequencer(['lifecycle_manager_core', 'lifecycle_manager_optional'], seq_cloud_no_nav)]
    return nodes


def cloud_actions(condition):
    """cloud_sync under lifecycle_manager_optional (009b-R01). The node comes from cloud_sync.launch.py with
    with_manager:=false; this file owns the manager (it must know about the sequencer): autostart true without the
    sequencer, false with it (the sequencer then starts it after core and nav)."""
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('vacuum_cloud_sync'), 'launch',
                                                            'cloud_sync.launch.py'])),
        launch_arguments={'with_manager': 'false', 'params_file': LaunchConfiguration('cloud_params_file'),
                          'policy_path': ResolvedPolicyPath()}.items())
    # scoped: the include sets `params_file` (the cloud YAML) and launch arguments of an include are visible to every
    # later action, so with nav:=true they replaced the Nav2 params_file (cloud:=true with nav:=true broke Nav2).
    scoped_include = GroupAction([include], scoped=True, condition=condition)
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_optional',
        output='screen', condition=condition,
        # bond_timeout 0: our nodes create no bonds (as lifecycle_core.yaml); a failure here never reaches the core
        parameters=[{'autostart': ParameterValue(PythonExpression(
                        ["'", LaunchConfiguration('with_sequencer'), "' != 'true'"]), value_type=bool),
                     'bond_timeout': 0.0, 'service_timeout': 60.0, 'node_names': ['cloud_sync']}])
    return [scoped_include, manager]


def nav_include(condition):
    """Nav2 (005-R35): controller/planner/bt_navigator from nav.launch.py. With the sequencer the nav manager of
    sequencer_nodes() (config/lifecycle_nav.yaml, same node list) starts them, so the include starts none."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('vacuum_bringup'), 'launch',
                                                            'nav.launch.py'])),
        launch_arguments={
            'with_manager': PythonExpression(["'", LaunchConfiguration('with_sequencer'), "' != 'true'"]),
            'autostart': 'true',
            'sim_slowdown': LaunchConfiguration('sim_slowdown'),
            'robot_radius_m': RobotRadius(),
        }.items(), condition=condition)


def coverage_include(condition):
    """The real coverage_server in place of the stub (same node name, so lifecycle_manager_core starts it)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('vacuum_coverage'), 'launch',
                                                            'coverage.launch.py'])),
        launch_arguments={'autostart': 'false', 'sim_slowdown': LaunchConfiguration('sim_slowdown'),
                          'robot_radius_m': RobotRadius()}.items(),
        condition=condition)


def stuck_escape_include(condition):
    """The real stuck_detector and escape_server in place of the stubs (same node names, so
    lifecycle_manager_core, or the sequencer through it, starts them: autostart false)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('vacuum_coverage'), 'launch',
                                                            'stuck_escape.launch.py'])),
        launch_arguments={'autostart': 'false', 'sim_slowdown': LaunchConfiguration('sim_slowdown'),
                          'strategy': LaunchConfiguration('strategy'), 'policy_path': ResolvedPolicyPath()}.items(),
        condition=condition)


def map_tf_include(condition):
    source = os.path.join(get_package_share_directory('vacuum_bringup'), 'launch', 'map_tf.launch.py')
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(source),
                                    launch_arguments={'map_source': LaunchConfiguration('map_source')}.items(),
                                    condition=condition)


def rviz_include(condition):
    source = os.path.join(get_package_share_directory('vacuum_bringup'), 'launch', 'rviz.launch.py')
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(source), condition=condition)


def twist_mux_node():
    # use_stamped: false lives in twist_mux.yaml (D-13). While lock_stop is on the mux publishes nothing,
    # stop_guard feeds the `stop` input instead (D-22).
    return Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('vacuum_bringup'), 'config', 'twist_mux.yaml'])],
        remappings=[('cmd_vel_out', CMD_VEL)])


def wheel_bridge_node(condition):
    # D-06: reused unchanged; it subscribes to /cmd_vel, remapped to the mux output.
    return Node(package='my_robot_pkg', executable='my_robot_cmd_vel_node', name='my_robot_cmd_vel_node',
                output='screen', remappings=[('/cmd_vel', CMD_VEL)], condition=condition)


def vacuum_wheel_bridge_node(condition):
    # D-27: same executable and node name as the stock bridge, so only one of the two may run.
    return Node(package='vacuum_sim_bridge', executable='my_robot_cmd_vel_node', name='my_robot_cmd_vel_node',
                output='screen', remappings=[('/cmd_vel', CMD_VEL)], condition=condition,
                parameters=[RobotProfileFile()])


def teleop_node(condition):
    # D-13: stamped is set explicitly; its default has changed between teleop_twist_keyboard releases.
    return Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard', name='teleop_keyboard',
                output='screen', parameters=[{'stamped': False}],
                remappings=[('cmd_vel', '/myRobot/mux/teleop')], condition=condition)


def generate_launch_description():
    with_ia368ii = IfCondition(LaunchConfiguration('with_ia368ii'))
    # IfCondition has no `and`: evaluate both flags in one expression
    with_bridge = IfCondition(PythonExpression(
        ["'", LaunchConfiguration('with_ia368ii'), "' == 'true' and '",
         LaunchConfiguration('with_wheel_bridge'), "' == 'true' and '",
         LaunchConfiguration('wheel_bridge'), "' == 'stock'"]))
    with_vacuum_bridge = IfCondition(PythonExpression(
        ["'", LaunchConfiguration('with_wheel_bridge'), "' == 'true' and '",
         LaunchConfiguration('wheel_bridge'), "' == 'vacuum'"]))
    with_teleop = IfCondition(LaunchConfiguration('with_teleop'))
    with_sequencer = IfCondition(LaunchConfiguration('with_sequencer'))
    with_nav = IfCondition(LaunchConfiguration('nav'))
    def seq_when(nav, cloud):
        """with_sequencer true and nav/cloud equal to the given booleans."""
        return IfCondition(PythonExpression(
            ["'", LaunchConfiguration('with_sequencer'), "' == 'true' and ('", LaunchConfiguration('nav'),
             "' == 'true') == ", str(nav), " and ('", LaunchConfiguration('cloud'), "' == 'true') == ", str(cloud)]))
    with_cloud = IfCondition(LaunchConfiguration('cloud'))
    # real_nodes implies real_coverage
    real_coverage = IfCondition(PythonExpression(
        ["'", LaunchConfiguration('real_coverage'), "' == 'true' or '", LaunchConfiguration('real_nodes'),
         "' == 'true'"]))
    stub_coverage = UnlessCondition(PythonExpression(
        ["'", LaunchConfiguration('real_coverage'), "' == 'true' or '", LaunchConfiguration('real_nodes'),
         "' == 'true'"]))
    real_nodes = IfCondition(LaunchConfiguration('real_nodes'))
    stub_nodes = UnlessCondition(LaunchConfiguration('real_nodes'))
    return LaunchDescription([
        *launch_arguments(),
        OpaqueFunction(function=check_robot),
        OpaqueFunction(function=check_mapping),
        OpaqueFunction(function=dock_wiring.strategy_actions),
        *ia368ii_nodes(with_ia368ii),
        *core_nodes(stub_coverage, stub_nodes),
        *sequencer_nodes(
            # the nav manager runs with nav:=true whatever cloud is
            IfCondition(PythonExpression(["'", LaunchConfiguration('with_sequencer'), "' == 'true' and '",
                                          LaunchConfiguration('nav'), "' == 'true'"])),
            seq_when(True, False), seq_when(False, False), seq_when(True, True), seq_when(False, True)),
        *cloud_actions(with_cloud),
        mapping_include(IfCondition(LaunchConfiguration('mapping'))),
        nav_include(with_nav),
        coverage_include(real_coverage),
        stuck_escape_include(real_nodes),
        map_tf_include(IfCondition(LaunchConfiguration('map_tf'))),
        rviz_include(IfCondition(LaunchConfiguration('rviz'))),
        twist_mux_node(),
        wheel_bridge_node(with_bridge),
        vacuum_wheel_bridge_node(with_vacuum_bridge),
        teleop_node(with_teleop),
    ])
