"""`dock_pose_estimator` LifecycleNode (spec 012-R30 to R33, D-40): the course beacon as a `PoseStamped` for the stock
`opennav_docking` plugin (external detection). Thin glue: the decisions are in `DetectionPolicy` (pure)."""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener

from vacuum_dock.core.beacon_pose import BeaconPoseEstimator
from vacuum_dock.core.detection_policy import SIGNAL_TIMEOUT_S, DetectionPolicy
from vacuum_dock.core.stale_anchor import StaleAnchorWatch
from vacuum_dock.node_support import QOS_IA368II, diagnostic, spin
from vacuum_sim_bridge.dock_profile import DockProfile, dock_fields

DETECTED_TOPIC = '/myRobot/dock/detected_pose'
TELEMETRY_TOPIC = '/myRobot/telemetry/dock_pose_estimator'


def yaw_of(q) -> float:
    import math
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DockPoseEstimatorNode(LifecycleNode):
    def __init__(self, node_name: str = 'dock_pose_estimator', **kwargs):
        super().__init__(node_name, **kwargs)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('signal_timeout_s', SIGNAL_TIMEOUT_S)
        self.declare_parameter('no_beam_policy', 'prior')
        self.declare_parameter('strength_topic', '/myRobot/charging_base/strengthSignal')
        self.declare_parameter('angle_topic', '/myRobot/charging_base/relativeAngle')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('telemetry_rate_hz', 1.0)
        self.declare_parameter('stale_anchor_warn_m', 15.0)
        for key, default in dock_fields():
            self.declare_parameter(key, default)
        self._strength = None
        self._angle = None
        self._timers = []

    def on_configure(self, state) -> TransitionCallbackReturn:
        get = lambda name: self.get_parameter(name).value          # noqa: E731
        try:
            dock = DockProfile.from_dock_keys({key: get(key) for key, _ in dock_fields()})
            self._policy = DetectionPolicy(BeaconPoseEstimator(dock, self.get_logger().info), dock,
                                           float(get('signal_timeout_s')), str(get('no_beam_policy')),
                                           self.get_logger().info)
        except ValueError as exc:
            self.get_logger().error(f'invalid configuration (dock.* keys or no_beam_policy): {exc}')
            return TransitionCallbackReturn.FAILURE
        # The dock is a fixed object in the start frame: the robot pose and the published pose are in the frame of the
        # profile (`dock.frame_id`, the odometry frame), not in `map`, whose `map -> odom` correction drifts under SLAM.
        self._stale = StaleAnchorWatch(float(get('stale_anchor_warn_m')), self.get_logger().warning)
        self._frame, self._base = dock.frame_id, str(get('base_frame'))
        self.get_logger().info(f'dock pose frame {self._frame!r} (profile dock.frame_id), robot pose {self._frame} -> '
                               f'{self._base}')
        self._pub = self.create_lifecycle_publisher(PoseStamped, DETECTED_TOPIC, 10)
        self._pub_tel = self.create_lifecycle_publisher(DiagnosticArray,
                                                        TELEMETRY_TOPIC, 10)
        self._sub_s = self.create_subscription(Float32, str(get('strength_topic')), self._on_strength, QOS_IA368II)
        self._sub_a = self.create_subscription(Float32, str(get('angle_topic')), self._on_angle, QOS_IA368II)
        self._tf_buffer = Buffer()
        self._tf = TransformListener(self._tf_buffer, self)
        self._rate, self._tel_rate = float(get('rate_hz')), float(get('telemetry_rate_hz'))
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._timers = [self.create_timer(1.0 / self._rate, self._tick),
                        self.create_timer(1.0 / self._tel_rate, self._telemetry)]
        self.get_logger().info('activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        for timer in self._timers:
            self.destroy_timer(timer)
        self._timers = []
        super().on_deactivate(state)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        for sub in (self._sub_s, self._sub_a):
            self.destroy_subscription(sub)
        for pub in (self._pub, self._pub_tel):
            self.destroy_publisher(pub)
        self._strength = self._angle = None
        return TransitionCallbackReturn.SUCCESS

    def _on_strength(self, msg: Float32) -> None:
        self._strength = (float(msg.data), time.monotonic())

    def _on_angle(self, msg: Float32) -> None:
        self._angle = (float(msg.data), time.monotonic())

    def _robot_pose(self):
        try:
            t = self._tf_buffer.lookup_transform(self._frame, self._base, rclpy.time.Time())
        except Exception:                      # noqa: B902 - no TF yet: reported by the policy as NO_TF
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def _tick(self) -> None:
        robot = self._robot_pose()
        self._stale.update(robot[:2] if robot is not None else None)
        pose = self._policy.decide(time.monotonic(), self._strength, self._angle, robot)
        if pose is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        msg.pose.orientation.z = math.sin(pose[2] / 2.0)
        msg.pose.orientation.w = math.cos(pose[2] / 2.0)
        self._pub.publish(msg)

    def _telemetry(self) -> None:
        self._pub_tel.publish(diagnostic(self, self.get_name(), self._policy.state()))


def main(args=None) -> None:
    # Nothing here blocks (TF is read without a timeout). With the multi-threaded executor the TF and beacon rates took
    # a whole CPU and the 10 Hz timer stalled for seconds on Lyrical (012-R30).
    spin(DockPoseEstimatorNode, args, SingleThreadedExecutor)


if __name__ == '__main__':
    main()
