"""rviz.launch.py: RViz2 view of the running robot (map, TF, scan, costmaps, plan, dock pose, coverage).

    ros2 launch vacuum_bringup rviz.launch.py [rviz_config:=<file.rviz>] [use_sim_time:=true]

Display only: it publishes nothing and adds no contract topic. skeleton.launch.py includes it with rviz:=true.
rviz2 is not an exec_depend of the package (it would pull Qt into every headless test image); the Jazzy
desktop-full image ships it, and scripts/rviz.sh runs this launch from that image.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_config():
    return os.path.join(get_package_share_directory('vacuum_bringup'), 'rviz', 'vacuum.rviz')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=default_config(),
                              description='RViz2 configuration file'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock (the simulator bridge publishes it when sim time is on)'),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
