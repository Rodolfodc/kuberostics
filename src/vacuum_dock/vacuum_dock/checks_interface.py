"""Conformance rows about the node's interface: lifecycle (C01), goal acceptance (C03), topics (C04, C17), policy
(C14)."""
from action_msgs.msg import GoalStatus
from nav2_msgs.action import DockRobot
from rclpy.action import get_action_names_and_types

from vacuum_dock import check_graph as graph
from vacuum_dock.check_result import CheckResult

TWIST_TYPES = ('geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped')
MUX_DOCKING = '/myRobot/mux/docking'


def lifecycle_cycles(h) -> CheckResult:
    ok_cycles = 0
    for _ in range(3):
        moved = graph.transitions(h, graph.SERVER, graph.DOWN + graph.UP)
        ok_cycles += 1 if moved and graph.state_of(h, graph.SERVER) == 'active' else 0
    wanted = {'/myRobot/dock', '/myRobot/undock'}
    served = h.spin_for(20.0, lambda: wanted <= set(dict(get_action_names_and_types(h.node))))
    return CheckResult('C01', '012-R01, R13', 'three deactivate/cleanup/configure/activate cycles',
                       '3 cycles, actions served', f'{ok_cycles} cycles, actions served {served}',
                       ok_cycles == 3 and served)


def only_twist_is_mux_docking(h) -> CheckResult:
    published = h.node.get_publisher_names_and_types_by_node(graph.SERVER, '/')
    found = sorted((name, t) for name, types in published for t in types if t in TWIST_TYPES)
    wanted = [(MUX_DOCKING, 'geometry_msgs/msg/Twist')]
    return CheckResult('C04', '012-R03', 'docking_server publishes no Twist topic but mux/docking, unstamped',
                       f'nothing outside {wanted}', str(found), set(found) <= set(wanted))


def explicit_parameters_and_unstamped(h) -> CheckResult:
    values = graph.parameter_values(h, graph.SERVER, ['enable_stamped_cmd_vel', 'fixed_frame', 'odom_topic'])
    types = [p.topic_type for p in h.node.get_publishers_info_by_topic(MUX_DOCKING)]
    ok = (types == ['geometry_msgs/msg/Twist'] and values['fixed_frame'] == 'my_robot_odom'
          and values['enable_stamped_cmd_vel'] is False
          and values['odom_topic'] in ('/myrobot/odom', None))           # Lyrical only
    return CheckResult('C17', '012-R25, Art. X.3, D-13', 'explicit parameters and unstamped cmd_vel',
                       'Twist, fixed_frame my_robot_odom, stamped false, odom_topic /myrobot/odom (Lyrical only)',
                       f'{types}, {values}', ok)


def owns_no_policy(h) -> CheckResult:
    published = [n for n, _ in h.node.get_publisher_names_and_types_by_node(graph.SERVER, '/')]
    clients = [n for n, _ in h.node.get_client_names_and_types_by_node(graph.SERVER, '/')]
    policy = [n for n in published if 'behaviour' in n or 'lock' in n] + [n for n in clients if 'start_stop' in n]
    return CheckResult('C14', '012-R14', 'no mode or stop-lock publisher and no start_stop client', 'none',
                       str(policy or 'none'), bool(published) and not policy)


def goal_rejected_while_inactive(h) -> CheckResult:
    graph.transition(h, graph.SERVER, graph.DOWN[0])
    goal = graph.Goal(h, DockRobot, '/myRobot/dock', DockRobot.Goal(use_dock_id=True, dock_id='home_dock'))
    outcome = goal.wait(15.0)
    graph.transition(h, graph.SERVER, graph.UP[1])
    refused = not goal.accepted or bool(outcome and outcome.status != GoalStatus.STATUS_SUCCEEDED)
    return CheckResult('C03', '012-R02', 'a goal sent while inactive is refused', 'rejected',
                       f'accepted {goal.accepted}, outcome {outcome.status if outcome else None}', refused)
