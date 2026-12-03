"""Conformance rows of the staging phase, with the fake `NavigateToPose` (C06, C07) and the fake world."""
import time

from nav2_msgs.action import DockRobot

from vacuum_dock import check_graph as graph
from vacuum_dock.check_result import CheckResult
from vacuum_dock.fake_nav import ARRIVE, HANG

CANCEL_BOUND_S = 1.0
FAR_FROM_STAGING = (-1.9, 0.5, 0.0)


def staging_goal():
    return DockRobot.Goal(use_dock_id=True, dock_id='home_dock', navigate_to_staging_pose=True)


def _start_staging(h, world, nav, behaviour: str):
    nav.reset(behaviour)
    world.pose = FAR_FROM_STAGING
    h.spin_for(2.0)
    goal = graph.Goal(h, DockRobot, '/myRobot/dock', staging_goal())
    h.spin_for(20.0, lambda: nav.active)
    return goal


def _cancel_row(h, nav, how: str, ask) -> CheckResult:
    """`ask` ends the dock goal; the fake navigation must be asked to cancel within the bound."""
    started = nav.active
    asked = time.monotonic()
    ask()
    h.spin_for(5.0, lambda: bool(nav.cancel_requests))
    took = nav.cancel_requests[0] - asked if nav.cancel_requests else None
    h.spin_for(5.0, lambda: not nav.active)
    return CheckResult('C06', '012-R05', f'{how} during staging cancels the NavigateToPose goal',
                       f'cancel within {CANCEL_BOUND_S} s',
                       f'staging started {started}, cancel after {"never" if took is None else f"{took:.2f} s"}',
                       started and took is not None and took <= CANCEL_BOUND_S)


def cancel_during_staging(h, world, nav) -> CheckResult:
    goal = _start_staging(h, world, nav, HANG)
    result = _cancel_row(h, nav, 'cancel', goal.cancel)
    goal.wait(15.0)
    return result


def deactivate_during_staging(h, world, nav) -> CheckResult:
    goal = _start_staging(h, world, nav, HANG)
    client_done = []

    def ask():
        client_done.append(_deactivate_async(h))
    result = _cancel_row(h, nav, 'deactivate', ask)
    _release(h, world, nav, goal, client_done[0])
    return result


def _release(h, world, nav, goal, deactivation) -> None:
    """Leaves the server active and idle for the next row, whatever the deactivation did: lets a navigation that was
    not cancelled arrive, waits for the transition to end and activates again."""
    nav.behaviour = ARRIVE
    h.spin_for(30.0, lambda: deactivation.done() and not nav.active)
    goal.wait(30.0)
    if graph.state_of(h, graph.SERVER) != 'active':
        graph.transition(h, graph.SERVER, graph.UP[1])


def _deactivate_async(h):
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    client = h.node.create_client(ChangeState, f'/{graph.SERVER}/change_state')
    client.wait_for_service(timeout_sec=10.0)
    return client.call_async(ChangeState.Request(transition=Transition(id=graph.DOWN[0])))


def staging_and_approach_never_overlap(h, world, nav, staging) -> CheckResult:
    """The fake navigation takes a while, then arrives (the robot is put at the staging pose): no motion command
    may appear on mux/docking while it runs, and the approach follows."""
    nav.reset(ARRIVE)
    world.pose = FAR_FROM_STAGING
    h.spin_for(2.0)
    during, after = [], []

    def count(msg):
        moving = msg.linear.x != 0.0 or msg.angular.z != 0.0
        if moving:
            (during if nav.active else after).append(time.monotonic())
    from geometry_msgs.msg import Twist
    sub = h.node.create_subscription(Twist, '/myRobot/mux/docking', count, 50)
    h.spin_for(1.0)
    goal = graph.Goal(h, DockRobot, '/myRobot/dock', staging_goal())
    outcome = goal.wait(60.0)
    h.node.destroy_subscription(sub)
    return CheckResult('C07', '012-R06', 'staging navigation and final approach never run together',
                       'no command while navigating, commands after, success',
                       f'navigations {len(nav.started)}, commands during {len(during)}, after {len(after)}, '
                       f'success {bool(outcome and outcome.result.success)}',
                       len(nav.started) >= 1 and not during and bool(after)
                       and bool(outcome and outcome.result.success))
