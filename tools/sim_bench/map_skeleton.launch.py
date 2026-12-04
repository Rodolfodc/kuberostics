"""Local-only bench launch (Art. V): skeleton.launch.py unchanged, plus supervisor parameters that the skeleton does not expose.
  explore_on_start (003-R14): read when the supervisor node is constructed, so `ros2 param set` after start is too late.
  battery_dock_threshold (default here 0.0 = off): the supervisor's own battery rule sends the IA368II `stop` command, which ends in
    CHARGED and never resumes (see MAPPING_SIM_VALIDATION.md); with 0.0 only the IA368II rule (BATTERY_LOW 0.25: AUTODOCKING, CHARGING,
    CLEANING by itself) is left, and the supervisor resumes exploring when the mode returns to CLEANING.
Both are set with SetParametersFromFile (public launch API; a params file keyed on the node name /supervisor, so no other node gets them:
a global SetParameter reached lifecycle_manager_core and made its bring-up fail 3 of 3 times) before including the skeleton.
Nothing under src/ is edited. Environment: BATTERY_DOCK_THRESHOLD (default 0.0).
    ros2 launch /repo/tools/sim_bench/map_skeleton.launch.py nav:=true mapping:=true ...   (every skeleton argument is accepted)
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParametersFromFile


def generate_launch_description():
    skeleton = os.path.join(get_package_share_directory('vacuum_bringup'), 'launch', 'skeleton.launch.py')
    handle, path = tempfile.mkstemp(prefix='map_supervisor_params_', suffix='.yaml')
    with os.fdopen(handle, 'w') as f:
        f.write('/supervisor:\n  ros__parameters:\n    explore_on_start: true\n'
                f'    battery_dock_threshold: {float(os.environ.get("BATTERY_DOCK_THRESHOLD", "0.0"))}\n')
    return LaunchDescription([
        SetParametersFromFile(path),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(skeleton)),
    ])
