"""cloud_sync.launch.py (spec 009b-R01, R07): the robot-side cloud sync node, optionally with its own manager.

    ros2 launch vacuum_cloud_sync cloud_sync.launch.py [with_manager:=true] [params_file:=<yaml>] [policy_path:=<file>]

`cloud_sync` is a lifecycle node under `lifecycle_manager_optional` (D-09): its failure never touches the core
managers (Art. VII). `with_manager:=true` (default) starts a manager of that NAME listing only `cloud_sync`; the
detection launch uses the same name, so a launch that runs both passes `with_manager:=false` to both and runs ONE
manager listing both chains. `params_file` carries the broker host, `weights_url` and `robot_id` (all default to
empty or robot1: with an empty `mqtt_host` the node records the spool and never connects).

`policy_path` is resolved ONCE here to an absolute path (empty: `$ROS_HOME/vacuum/escape_policy.json`, else
`~/.ros/vacuum/escape_policy.json`) and is the same string a launch must give `escape_server.policy_path` (D-32).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def cloud_sync_actions(with_manager: bool, params_file: str, policy_path: str):
    """The actions for one set of resolved arguments (a pure function of its inputs, testable)."""
    from vacuum_cloud_sync.paths import resolve_policy_path
    parameters = [params_file] if params_file else []
    parameters.append({'policy_path': resolve_policy_path(policy_path)})      # last: the launch argument wins
    actions = [Node(package='vacuum_cloud_sync', executable='cloud_sync', name='cloud_sync', output='screen',
                    parameters=parameters)]
    if with_manager:
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_optional',
            output='screen',
            # autostart true: stand-alone use. bond_timeout 0: our nodes create no bonds (as lifecycle_core.yaml).
            parameters=[{'autostart': True, 'bond_timeout': 0.0, 'service_timeout': 60.0,
                         'node_names': ['cloud_sync']}]))
    return actions


def _build(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    with_manager = arg('with_manager').lower()
    if with_manager not in ('true', 'false'):
        raise RuntimeError(f"with_manager must be 'true' or 'false', got {with_manager!r}")
    return cloud_sync_actions(with_manager == 'true', arg('params_file'), arg('policy_path'))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('with_manager', default_value='true',
                              description='start lifecycle_manager_optional for cloud_sync (false when the caller '
                                          'runs one manager for several optional chains)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='extra parameters file for cloud_sync (mqtt_host, weights_url, robot_id)'),
        DeclareLaunchArgument('policy_path', default_value='',
                              description='escape policy file; empty = $ROS_HOME/vacuum/escape_policy.json '
                                          '(else ~/.ros/vacuum/escape_policy.json), resolved to an absolute path'),
        OpaqueFunction(function=_build),
    ])
