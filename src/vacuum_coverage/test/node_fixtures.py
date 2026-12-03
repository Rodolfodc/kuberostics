"""Fakes shared by the node and launch tests: a NavigateToPose server that moves a fake robot (TF map ->
base_link) and a latched /map publisher. No Nav2, no simulator."""
import math
import sys
import threading
import time

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

from trace_helpers import step

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

REACH, ABORT, HANG = 'reach', 'abort', 'hang'


def wait_for(predicate, timeout=10.0, label=None):
    label = label or 'line %d' % sys._getframe(1).f_lineno       # DEBUG trace: which wait the test was in
    end = time.monotonic() + timeout
    step('wait_for begin', where=label, timeout_s=timeout)
    next_report = time.monotonic() + 5.0
    while time.monotonic() < end:
        if predicate():
            step('wait_for satisfied', where=label, remaining_s=round(end - time.monotonic(), 2))
            return True
        if time.monotonic() >= next_report:
            next_report += 5.0
            step('wait_for still waiting', where=label, remaining_s=round(end - time.monotonic(), 2))
        time.sleep(0.01)
    step('wait_for TIMED OUT', where=label, timeout_s=timeout)
    return False


def raster_to_grid(raster, stamp=None) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = raster.resolution
    msg.info.width, msg.info.height = raster.width, raster.height
    msg.info.origin.position.x, msg.info.origin.position.y = raster.origin_x, raster.origin_y
    msg.info.origin.orientation.w = 1.0
    msg.data = [int(v) for v in raster.cells.reshape(-1)]
    return msg


class FakeNav(Node):
    """`script(index, x, y)` returns REACH, ABORT or HANG for the index-th goal received (0-based).
    REACH moves the fake robot in 0.05 m steps (`step_m` per `step_period_s`, 5 m/s by default) and succeeds; HANG waits for a cancel."""

    def __init__(self, script, start=(1.0, 1.0), name='fake_nav2', context=None, step_m=0.05, step_period_s=0.01):
        super().__init__(name, context=context)
        self.script = script
        self.step_m, self.step_period_s = step_m, step_period_s
        self.pose = list(start)
        self.goals = []              # (x, y) of every goal received
        self.cancel_times = []       # time.monotonic() of every cancel request
        self.active = False
        self.stopped = False
        self._lock = threading.Lock()
        self._tf = TransformBroadcaster(self)
        self.create_timer(0.01, self._publish_tf)
        self.create_timer(1.0, lambda: step('fake_nav beat', goals=len(self.goals), pose=[round(v, 3) for v in self.pose], active=self.active))
        self.server = ActionServer(
            self, NavigateToPose, '/navigate_to_pose', execute_callback=self._execute,
            goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=self._on_cancel,
            callback_group=ReentrantCallbackGroup())

    def destroy_node(self):
        self.stopped = True          # a HANG goal must not keep an executor thread alive after the test
        return super().destroy_node()

    def _publish_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = self.pose
        tf.transform.rotation.w = 1.0
        self._tf.sendTransform(tf)

    def _on_cancel(self, _):
        self.cancel_times.append(time.monotonic())
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        p = goal_handle.request.pose.pose.position
        with self._lock:
            index = len(self.goals)
            self.goals.append((p.x, p.y))
        outcome = self.script(index, p.x, p.y)
        self.active = True
        if index < 3 or index % 25 == 0:
            step('fake_nav goal', index=index, x=round(p.x, 3), y=round(p.y, 3), outcome=outcome)
        try:
            if outcome == HANG:
                while not goal_handle.is_cancel_requested and not self.stopped:
                    time.sleep(0.005)
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                return NavigateToPose.Result()
            if outcome == ABORT:
                goal_handle.abort()
                return NavigateToPose.Result()
            sx, sy = self.pose
            n = max(1, int(math.hypot(p.x - sx, p.y - sy) / self.step_m))
            for i in range(1, n + 1):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                self.pose[:] = [sx + (p.x - sx) * i / n, sy + (p.y - sy) * i / n]
                time.sleep(self.step_period_s)
            goal_handle.succeed()
            return NavigateToPose.Result()
        finally:
            self.active = False


class MapPublisher(Node):
    def __init__(self, raster, name='map_publisher', context=None):
        super().__init__(name, context=context)
        self.pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.pub.publish(raster_to_grid(raster))
