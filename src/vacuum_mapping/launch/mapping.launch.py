"""Mapping (spec 003) with the native ROS 2 packages. Exactly one node owns /map and one owns map -> my_robot_odom.

    ros2 launch vacuum_mapping mapping.launch.py [map_file:=<map.yaml>] [sim_slowdown:=5] [maps_dir:=<dir>]

  - SLAM mode (map_file empty): slam_toolbox (async, mapping) publishes /map and the TF; nav2 map_saver writes the
    map when /myRobot/map/save is called.
  - map_file mode: nav2 map_server publishes /map; tf2 static_transform_publisher publishes map -> my_robot_odom
    from the start pose recorded in <map_name>_rooms.yaml. slam_toolbox is not started.
room_segmenter runs in both modes; with_exploration:=true adds exploration_server. The sensor TFs and my_robot_odom -> base_footprint come from vacuum_sim_bridge.

Every node except the static publisher is a LifecycleNode. with_manager:=true (default) starts
lifecycle_manager_core with these nodes, to run the module alone; skeleton.launch.py passes false and lists them in
its own lifecycle_manager_core.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare

from vacuum_mapping.core.mapping_plan import (MappingMode, exploration_parameters, managed_nodes, mapping_mode,
                                              recorded_start_pose, resolve_map_name, resolve_maps_dir,
                                              slam_timing, static_transform_arguments)

NEUTRAL_POSE = (0.0, 0.0, 0.0)


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def slam_actions(context, use_sim_time, maps_dir):
    params = LaunchConfiguration('slam_params_file').perform(context) or PathJoinSubstitution(
        [FindPackageShare('vacuum_mapping'), 'config', 'slam_toolbox.yaml'])
    timing = slam_timing(float(LaunchConfiguration('sim_slowdown').perform(context)))
    get_logger('vacuum_mapping').info(f'SLAM mode, maps saved to {maps_dir}, slam_toolbox timing {timing}')
    return [
        LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                      namespace='', output='screen',
                      parameters=[params, timing, {'use_sim_time': use_sim_time}]),
        # free_thresh 0.196: the unknown grey of the PGM (205) must not load back as free.
        LifecycleNode(package='nav2_map_server', executable='map_saver_server', name='map_saver', namespace='',
                      output='screen',
                      parameters=[{'save_map_timeout': 10.0, 'free_thresh_default': 0.196,
                                   'occupied_thresh_default': 0.65, 'map_subscribe_transient_local': True,
                                   'use_sim_time': use_sim_time}]),
    ]


def map_file_actions(map_file, use_sim_time, rooms_path, log):
    if not os.path.isfile(map_file):
        raise RuntimeError(f'map_file {map_file} does not exist')
    pose = recorded_start_pose(rooms_path, log.info)
    # 003-R30: the odometry restarts at zero wherever the robot is, so its consistency cannot be checked.
    log.warning(f'static map -> my_robot_odom = {pose or NEUTRAL_POSE} '
                f'({"recorded with the map" if pose else "NOT recorded, identity assumed"}): valid only if the robot '
                f'and its odometry start at the recorded start pose')
    return pose or NEUTRAL_POSE, [
        LifecycleNode(package='nav2_map_server', executable='map_server', name='map_server', namespace='',
                      output='screen',
                      parameters=[{'yaml_filename': map_file, 'topic_name': 'map', 'frame_id': 'map',
                                   'use_sim_time': use_sim_time}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_tf_static', output='screen',
             arguments=list(static_transform_arguments(pose or NEUTRAL_POSE)),
             parameters=[{'use_sim_time': use_sim_time}]),
    ]


def exploration_actions(context, mode, use_sim_time):
    """The exploration_server (003-R10), idle until an Explore goal arrives. With a saved map the map is already
    complete: `explored` starts true (003-R06, 003-R13)."""
    params = exploration_parameters(mode, float(LaunchConfiguration('sim_slowdown').perform(context)))
    get_logger('vacuum_mapping').info(f'exploration_server enabled, parameters {params}')
    return [LifecycleNode(
        package='vacuum_mapping', executable='exploration_server', name='exploration_server', namespace='',
        output='screen',
        parameters=[params, {'use_sim_time': use_sim_time}])]


def _setup(context, *args, **kwargs):
    log = get_logger('vacuum_mapping')
    source = LaunchConfiguration('odom_source').perform(context)
    if source != 'sim':
        raise RuntimeError(f"odom_source '{source}' is not implemented: only 'sim' (the bridge odometry, D-23)")
    map_file = LaunchConfiguration('map_file').perform(context)
    map_file = os.path.abspath(os.path.expanduser(map_file)) if map_file else ''
    maps_dir = resolve_maps_dir(LaunchConfiguration('maps_dir').perform(context), map_file)
    map_name = resolve_map_name(LaunchConfiguration('map_name').perform(context), map_file)
    use_sim_time = _flag(context, 'use_sim_time')
    mode = mapping_mode(map_file)
    pose = NEUTRAL_POSE      # SLAM: the map frame starts on the odometry origin
    match mode:
        case MappingMode.SLAM:
            actions = slam_actions(context, use_sim_time, maps_dir)
        case MappingMode.MAP_FILE:
            rooms_path = os.path.join(maps_dir, f'{map_name}_rooms.yaml')
            pose, actions = map_file_actions(map_file, use_sim_time, rooms_path, log)
    actions.append(LifecycleNode(
        package='vacuum_mapping', executable='room_segmenter', name='room_segmenter', namespace='', output='screen',
        parameters=[{'map_file': map_file, 'maps_dir': maps_dir, 'map_name': map_name,
                     'start_pose_xyyaw': [float(v) for v in pose], 'use_sim_time': use_sim_time}]))
    exploration = _flag(context, 'with_exploration')
    if exploration:
        actions += exploration_actions(context, mode, use_sim_time)
    if _flag(context, 'with_manager'):
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_core',
            output='screen',
            parameters=[{'autostart': True, 'bond_timeout': 0.0, 'service_timeout': 60.0,
                         'node_names': list(managed_nodes(mode, exploration))}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value='',
                              description='Saved map YAML; empty = SLAM mode (003-R06)'),
        DeclareLaunchArgument('map_name', default_value='',
                              description='Name of the saved files; empty = stem of map_file, else house'),
        DeclareLaunchArgument('maps_dir', default_value='',
                              description='Directory of the map files; empty = that of map_file, else ./maps'),
        DeclareLaunchArgument('odom_source', default_value='sim', description='Only sim is implemented (003-R01)'),
        DeclareLaunchArgument('sim_slowdown', default_value='1.0',
                              description='How many times slower than real time the simulator runs (> 0)'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Only with a /clock publisher (e.g. rosbag play --clock)'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='slam_toolbox parameters; empty = config/slam_toolbox.yaml'),
        DeclareLaunchArgument('with_exploration', default_value='false',
                              description='Also start exploration_server with its timeouts scaled by sim_slowdown '
                                          '(skeleton.launch.py passes true)'),
        DeclareLaunchArgument('with_manager', default_value='true',
                              description='Start lifecycle_manager_core for these nodes (stand-alone use)'),
        OpaqueFunction(function=_setup),
    ])
