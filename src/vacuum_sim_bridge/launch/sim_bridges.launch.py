"""Starts the four CoppeliaSim bridges for the combined model. Same executable and node names as the stock
IA368II bridges (my_robot_pkg), so start either this launch or the stock nodes, never both. Needs the simulator
running with the GUI (the wheel signals are consumed by a script that needs it) and ZMQ on port 23000.

Arguments: beacon (sim|ia368ii, default sim: also start my_robot_charging_base_node, the simulated charging-base
beacon of spec 012 (D-41); needs the `dock.*` block of the robot profile, a profile without it logs a warning and
starts no beacon); sim_slowdown (default 1.0: only scales the beacon's beam_hold_s, 012-R34); odom_source (ground_truth|wheels); robot (default myrobot: the profile
<share>/vacuum_sim_bridge/config/robots/<robot>.yaml, 011-R01; an unknown name fails the launch at startup and lists
the available ones); params_file (default empty = the profile of robot; a non-empty file is used instead and robot
only names the robot in the logs)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vacuum_sim_bridge.beacon_core import beam_hold_for
from vacuum_sim_bridge.robot_profile import DEFAULT_ROBOT, load_profile, resolve_params_file


def resolve_params(context):
    """The parameters file of the bridges for this launch context (011-R01); raises for an unknown robot."""
    return resolve_params_file(LaunchConfiguration('robot').perform(context),
                               LaunchConfiguration('params_file').perform(context),
                               log=get_logger('vacuum_sim_bridge.launch').info)


def _bridges(context, *args, **kwargs):
    odom_source = LaunchConfiguration('odom_source')
    params = resolve_params(context)

    def bridge(executable, extra=None, remappings=None):
        return Node(package='vacuum_sim_bridge', executable=executable, name=executable, output='screen',
                    parameters=[params] + (extra or []), remappings=remappings or [])

    nodes = [
        bridge('my_robot_scan_node'),
        bridge('my_robot_vision_node'),
        bridge('my_robot_cmd_vel_node', remappings=[('/cmd_vel', '/myRobot/cmd_vel')]),
        bridge('my_robot_odometry_node', extra=[{'odom_source': odom_source}]),
    ]
    if _wants_beacon(context, params):
        hold = beam_hold_for(float(LaunchConfiguration('sim_slowdown').perform(context)))
        nodes.append(bridge('my_robot_charging_base_node', extra=[{'beam_hold_s': hold}]))
    return nodes


def _wants_beacon(context, params) -> bool:
    log = get_logger('vacuum_sim_bridge.launch')
    beacon = LaunchConfiguration('beacon').perform(context)
    if beacon not in ('sim', 'ia368ii'):
        raise ValueError(f"beacon must be 'sim' or 'ia368ii', got {beacon!r}")
    if beacon != 'sim':
        return False
    if load_profile(params).dock is None:
        log.warning(f'beacon:=sim but {params} has no dock.* block (spec 012): the beacon node is not started')
        return False
    return True


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('beacon', default_value='sim', choices=['sim', 'ia368ii'],
                              description='sim: start the simulated charging-base beacon (012, D-41); ia368ii: not'),
        DeclareLaunchArgument('sim_slowdown', default_value='1.0',
                              description='simulator slowdown factor (>= 1); scales the beacon beam_hold_s'),
        DeclareLaunchArgument('odom_source', default_value='ground_truth'),
        DeclareLaunchArgument('robot', default_value=DEFAULT_ROBOT,
                              description='robot profile config/robots/<robot>.yaml (myrobot, p3dx)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML with the robot profile; empty = the profile of robot'),
        OpaqueFunction(function=_bridges),
    ])
