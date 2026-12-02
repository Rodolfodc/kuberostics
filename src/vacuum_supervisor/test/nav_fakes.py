"""Shared fakes of the supervisor node tests: a fake Nav2 (its cancel service and the velocity on `mux/nav`) and waits.

Not a test module (no `test_` prefix); imported by test_supervisor_watchdog.py and test_supervisor_explore.py.
"""
import os
import threading
import time

import pytest


def _need(module):
    """importorskip locally; under CI or the docker runner (DISTRO is set) a missing module is a failure."""
    if os.environ.get('CI') or os.environ.get('DISTRO'):
        return __import__(module)
    return pytest.importorskip(module)


rclpy = _need('rclpy')

from action_msgs.msg import GoalInfo  # noqa: E402
from action_msgs.srv import CancelGoal  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from vacuum_interfaces.msg import Notification, Submode  # noqa: E402

QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
BUDGET_S = 2.5 + 1.0 + 0.5          # feedback_stale_s + nav_cancel_s + margin (005-R34)


def wait_for(predicate, timeout=30.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def spin_apart(supervisor, fake):
    """Spins the supervisor and the fake on one executor and thread each (two processes in production); returns the
    stop function. Sharing one `MultiThreadedExecutor`, or giving the fake one, left the Lyrical executor spinning
    without work for seconds (thousands of wait sets per second) with the GIL, which delayed the supervisor under
    test far beyond its budget. The fake has no blocking callback, so a single thread serves it."""
    spinning = []
    for node, executor in ((supervisor, MultiThreadedExecutor(num_threads=4)), (fake, SingleThreadedExecutor())):
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        spinning.append((executor, thread))

    def stop():
        for executor, _ in spinning:
            executor.shutdown()
        for _, thread in spinning:
            thread.join(timeout=2)
    return stop


def _moving():
    msg = Twist()
    msg.linear.x = 0.2
    return msg


class FakeNav2(Node):
    """What the supervisor sees of Nav2 (the cancel service of `NavigateToPose`) and the velocity of controller_server:
    non-zero on mux/nav from `drive()` until a cancel-all arrives.

    Not an `ActionServer` on purpose: with one executing a goal, the Lyrical executor spun without work for seconds
    (measured, thousands of wait sets per second) holding the GIL, which delayed the supervisor under test in the same
    process far beyond its budget.
    """

    def __init__(self):
        super().__init__('fake_nav2')
        self.active = False
        self.cancelled = False
        self.last_nonzero = None           # monotonic time of the last non-zero command received on mux/nav
        self.submode = None
        self.notifications = []
        self.pub_mode = self.create_publisher(String, '/myRobot/behaviour/mode', QOS)
        self.pub_vel = self.create_publisher(Twist, '/myRobot/mux/nav', 10)
        self.create_subscription(Twist, '/myRobot/mux/nav', self._on_vel, 10)
        self.create_subscription(Submode, '/myRobot/behaviour/submode', self._on_submode, QOS)
        self.create_subscription(Notification, '/myRobot/notifications', self.notifications.append, 10)
        self.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', self._on_cancel)
        self.create_timer(0.05, self._drive_tick)

    def drive(self) -> None:
        """A navigation goal is being executed (what coverage_server or exploration_server asked for)."""
        self.active = True

    def _drive_tick(self) -> None:
        if self.active:
            self.pub_vel.publish(_moving())

    def _on_cancel(self, request, response):
        goal = request.goal_info
        # only a cancel-all (zero goal id and zero stamp) stops the robot: the supervisor does not know the goal ids
        if self.active and not any(goal.goal_id.uuid) and goal.stamp.sec == 0 and goal.stamp.nanosec == 0:
            self.active = False
            self.cancelled = True
            response.goals_canceling = [GoalInfo()]
        return response

    def _on_vel(self, msg):
        if msg.linear.x != 0.0 or msg.angular.z != 0.0:
            self.last_nonzero = time.monotonic()

    def _on_submode(self, msg):
        self.submode = msg

    def codes(self):
        return [(n.severity, n.code) for n in self.notifications]
