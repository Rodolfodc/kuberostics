"""Conformance rows about bounded runs: no beam or hanging navigation (C09, C11), a blocked undock (C13b), feedback
rate (C08)."""
import time

from nav2_msgs.action import DockRobot, UndockRobot

from vacuum_dock import check_graph as graph
from vacuum_dock.check_result import CheckResult
from vacuum_dock.checks_staging import FAR_FROM_STAGING, staging_goal
from vacuum_dock.fake_nav import HANG

ESTIMATOR = 'dock_pose_estimator'
FAILED_TO_STAGE = 903
FAILED_TO_DETECT_DOCK = 904
SILENCE_S = 0.5


def hanging_navigation_is_bounded(h, world, nav) -> CheckResult:
    nav.reset(HANG)
    world.pose = FAR_FROM_STAGING
    h.spin_for(2.0)
    request = staging_goal()
    request.max_staging_time = 4.0
    begun = time.monotonic()
    outcome = graph.Goal(h, DockRobot, '/myRobot/dock', request).wait(40.0)
    took = time.monotonic() - begun
    code = graph.error_code(outcome)
    h.spin_for(5.0, lambda: not nav.active)
    return CheckResult('C09', '012-R08', 'a hanging Nav2 ends the goal with an error within max_staging_time',
                       'error code within 15 s (max_staging_time 4 s)', f'error_code {code} after {took:.1f} s',
                       outcome is not None and not outcome.result.success and code != 0 and took <= 15.0)


def no_beam_and_no_prior(h, world, staging) -> CheckResult:
    """The estimator in `silent` mode and the beacon off: FAILED_TO_DETECT_DOCK within the perception timeout."""
    _estimator_policy(h, 'silent')
    world.pose = staging
    world.beacon_on = False
    h.spin_for(3.0)                      # the last detection becomes older than external_detection_timeout
    begun = time.monotonic()
    outcome = graph.Goal(h, DockRobot, '/myRobot/dock',
                         DockRobot.Goal(use_dock_id=True, dock_id='home_dock',
                                        navigate_to_staging_pose=False)).wait(60.0)
    took = time.monotonic() - begun
    world.beacon_on = True
    _estimator_policy(h, 'prior')
    code = graph.error_code(outcome)
    return CheckResult('C11', '012-R10', 'no beam and no_beam_policy silent ends with FAILED_TO_DETECT_DOCK',
                       f'error_code {FAILED_TO_DETECT_DOCK} within 30 s', f'error_code {code} after {took:.1f} s',
                       code == FAILED_TO_DETECT_DOCK and took <= 30.0)


def _estimator_policy(h, policy: str) -> None:
    graph.transitions(h, ESTIMATOR, graph.DOWN)
    graph.set_string_parameter(h, ESTIMATOR, 'no_beam_policy', policy)
    graph.transitions(h, ESTIMATOR, graph.UP)


def blocked_undock_is_bounded(h, world, docked) -> CheckResult:
    world.pose = docked
    world.blocked = True
    h.spin_for(2.0)
    begun = time.monotonic()
    outcome = graph.Goal(h, UndockRobot, '/myRobot/undock',
                         UndockRobot.Goal(max_undocking_time=5.0)).wait(40.0)
    took = time.monotonic() - begun
    h.spin_for(SILENCE_S)
    late = []
    from geometry_msgs.msg import Twist
    sub = h.node.create_subscription(
        Twist, '/myRobot/mux/docking',
        lambda m: late.append(m) if (m.linear.x != 0.0 or m.angular.z != 0.0) else None, 10)
    h.spin_for(1.5)
    h.node.destroy_subscription(sub)
    world.blocked = False
    code = graph.error_code(outcome)
    return CheckResult('C13b', '012-R12', 'a blocked robot ends the undock with an error, silent after',
                       'error within 15 s (max_undocking_time 5 s), no motion command after',
                       f'error_code {code} after {took:.1f} s, {len(late)} commands after',
                       outcome is not None and not outcome.result.success and took <= 15.0 and not late)


def return_goal_at_the_dock(h, world, docked) -> CheckResult:
    """The goal the supervisor sends after an unfinished undock, with the robot still in the pocket: no navigation to
    the staging pose (012-R63), and at the docked pose success without driving away."""
    world.pose = docked
    h.spin_for(2.0)
    outcome = graph.Goal(h, DockRobot, '/myRobot/dock',
                         DockRobot.Goal(use_dock_id=True, dock_id='home_dock',
                                        navigate_to_staging_pose=False)).wait(60.0)
    error = world.distance_to(docked)
    return CheckResult('C10b', '012-R63', 'DockRobot without staging navigation at the docked pose succeeds in place',
                       'success true, moved <= 0.05 m',
                       f'success {bool(outcome and outcome.result.success)}, {error:.3f} m',
                       bool(outcome and outcome.result.success) and error <= 0.05)


def feedback_rate(h, world, staging) -> CheckResult:
    world.pose = staging
    h.spin_for(2.0)
    seen = []
    outcome = graph.Goal(h, DockRobot, '/myRobot/dock',
                         DockRobot.Goal(use_dock_id=True, dock_id='home_dock', navigate_to_staging_pose=False),
                         feedback=lambda m: seen.append((time.monotonic(), m.feedback.state))).wait(60.0)
    known = {getattr(DockRobot.Feedback, n) for n in ('NONE', 'NAV_TO_STAGING_POSE', 'INITIAL_PERCEPTION',
                                                       'CONTROLLING', 'WAIT_FOR_CHARGE', 'RETRY')}
    controlling = [t for t, state in seen if state == DockRobot.Feedback.CONTROLLING]
    gaps = [b - a for a, b in zip(controlling, controlling[1:])]
    worst = max(gaps) if gaps else None
    return CheckResult('C08', '012-R07', 'feedback states are DockRobot states, 1 Hz or faster while CONTROLLING',
                       'known states, gap <= 1.0 s',
                       f'states {sorted({s for _, s in seen})}, worst gap {worst}, '
                       f'success {bool(outcome and outcome.result.success)}',
                       bool(seen) and {s for _, s in seen} <= known and worst is not None and worst <= 1.0)
