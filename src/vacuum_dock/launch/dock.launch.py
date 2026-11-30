"""dock.launch.py (spec 012-R26, D-44): the dock strategy alone, without the rest of the skeleton.

    ros2 launch vacuum_dock dock.launch.py [dock_strategy:=stub|opennav|ia368ii] [robot:=myrobot] [sim_slowdown:=1.0]

Starts the nodes of the strategy manifest, `dock_monitor`, and one Nav2 lifecycle manager (named for the manifest's
manager, `lifecycle_manager_nav` or `lifecycle_manager_core`) that activates them. The beacon, the mux and the
simulator are not started: feed `/myRobot/charging_base/strengthSignal` (a bag, the fake world of the conformance
tests, or `ros2 topic pub`). `opennav` needs Nav2 (`NavigateToPose`) from elsewhere; the default here is `stub`.
An unknown name fails the launch with the list of available names."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vacuum_dock import launch_support
from vacuum_sim_bridge.robot_profile import load_profile, profile_path


def _start(context, *args, **kwargs):
    log = get_logger('vacuum_dock.launch')
    robot = LaunchConfiguration('robot').perform(context)
    loaded = load_profile(profile_path(robot), log.info)
    if loaded.dock is None:
        raise RuntimeError(f'robot profile {robot!r} has no dock.* block: it cannot dock (spec 012)')
    decision = launch_support.decide(LaunchConfiguration('dock_strategy').perform(context), 'sim', True, log)
    manifest = decision.strategy
    if not manifest.dock_goal_enabled:
        log.info('strategy ia368ii has no nodes: nothing to start')
        return []
    slowdown = float(LaunchConfiguration('sim_slowdown').perform(context))
    nodes = launch_support.strategy_nodes(manifest, loaded.dock, profile_path(robot), slowdown)
    manager = f'lifecycle_manager_{manifest.manager}'
    names = launch_support.manager_names(manifest, manifest.manager)
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=manager,
                      output='screen', parameters=[{'autostart': True, 'bond_timeout': 0.0, 'service_timeout': 60.0,
                                                    'node_names': names}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dock_strategy', default_value='stub',
                              description='strategy manifest in vacuum_dock/strategies (stub, opennav, ia368ii)'),
        DeclareLaunchArgument('robot', default_value='myrobot', description='robot profile with a dock.* block'),
        DeclareLaunchArgument('sim_slowdown', default_value='1.0', description='scales the wall-clock timeouts'),
        OpaqueFunction(function=_start),
    ])
