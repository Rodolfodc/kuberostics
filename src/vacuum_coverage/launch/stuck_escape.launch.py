"""Runs the real stuck_detector and escape_server alone (Art. III.1, 005-R28, R33): the two nodes and nothing else.

Their inputs come from elsewhere: /myRobot/cmd_vel (twist_mux), /myrobot/odom and /scan (the sim bridge) and TF
map -> base_link, or the fakes of the launch test. `escape_server` runs with `outcome: auto` (the script; the stub
uses `succeed`, 005-R33). `autostart:=true` (default here) does configure + activate so the pair runs alone; with
`autostart:=false` the nodes stay unconfigured for `lifecycle_manager_core` (skeleton-compatible: same node names,
same actions, topics and services as the stubs of vacuum_stubs).

`strategy:=policy` (default `scripted`) and `policy_path:=<weights json>` (default empty) go to escape_server
unchanged: the learned escape policy of spec 008, loaded only while the mode is CHARGED.

`sim_slowdown:=<factor>` (default 1.0, real time: no parameter is overridden) multiplies the wall-clock budgets of
escape_server (primary_budget_s, fallback_budget_s, default_timeout_s)
and the window and sample limits of stuck_detector (window_s, cooldown_s, max_sample_gap_s, scan_max_age_s) for a
slow simulator (use_sim_time stays false, so every limit is wall clock). Example: at 0.19x real time use
`sim_slowdown:=6`. The supervisor's escape_timeout_s scales with the same factor in skeleton.launch.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition

from vacuum_coverage.core.slowdown import (
    escape_defaults, scaled_escape_params, scaled_stuck_params, stuck_defaults)


def _autostart(node, autostart):
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node), transition_id=Transition.TRANSITION_CONFIGURE),
        condition=IfCondition(autostart))
    activate = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node), transition_id=Transition.TRANSITION_ACTIVATE),
        condition=IfCondition(autostart))
    return [
        RegisterEventHandler(OnProcessStart(target_action=node, on_start=[configure])),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, start_state='configuring', goal_state='inactive', entities=[activate])),
    ]


class ScaledDefault(Substitution):
    """One wall-clock parameter of a node, its default times `sim_slowdown` (a plain number at factor 1.0).
    The nodes stay statically in the description (the launch tests list them); an invalid factor fails here."""

    def __init__(self, defaults, scaled, name):
        self._defaults, self._scaled, self._name = defaults, scaled, name

    def describe(self):
        return f'ScaledDefault({self._name})'

    def perform(self, context):
        factor = LaunchConfiguration('sim_slowdown').perform(context)
        values = {**self._defaults(), **self._scaled(factor)}
        return repr(values[self._name])


def _parameters(defaults, scaled, extra=None):
    scaled_params = {name: ParameterValue(ScaledDefault(defaults, scaled, name), value_type=float)
                     for name in defaults()}
    return [{**(extra or {}), **scaled_params}]


def generate_launch_description():
    autostart = LaunchConfiguration('autostart')
    stuck = LifecycleNode(package='vacuum_coverage', executable='stuck_detector', name='stuck_detector',
                          namespace='', output='screen', parameters=_parameters(stuck_defaults, scaled_stuck_params))
    escape = LifecycleNode(package='vacuum_coverage', executable='escape_server', name='escape_server',
                           namespace='', output='screen',
                           parameters=_parameters(escape_defaults, scaled_escape_params, {
                               'outcome': 'auto',
                               'strategy': ParameterValue(LaunchConfiguration('strategy'), value_type=str),
                               'policy_path': ParameterValue(LaunchConfiguration('policy_path'), value_type=str)}))
    return LaunchDescription([
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('sim_slowdown', default_value='1.0',
                              description='factor > 0 that scales the wall-clock budgets (1.0 = real time)'),
        DeclareLaunchArgument('strategy', default_value='scripted'),       # scripted | policy (008-R14)
        DeclareLaunchArgument('policy_path', default_value=''),
        stuck, escape,
        *_autostart(stuck, autostart), *_autostart(escape, autostart),
    ])
