"""ROS side of `DependencyWatch` (spec 012-R76): sees the dock server, the beacon, TF and odometry on the graph."""
import time
from typing import Optional

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

from vacuum_dock.core.dependency_watch import Dependency, DependencyError, DependencyWatch
from vacuum_dock.node_support import QOS_IA368II

DEFAULTS = (('strength_topic', '/myRobot/charging_base/strengthSignal'), ('odom_topic', '/myrobot/odom'),
            ('map_frame', 'map'), ('base_frame', 'base_link'), ('beacon_timeout_s', 5.0), ('odom_timeout_s', 5.0),
            ('tf_timeout_s', 5.0), ('dock_server_wait_s', 10.0))


class DependencyProbe:
    @staticmethod
    def declare(node) -> None:
        for name, default in DEFAULTS:
            node.declare_parameter(name, default)

    def __init__(self, node, dock_action: str):
        get = lambda name: node.get_parameter(name).value                # noqa: E731
        self._node = node
        self._status_topic = f'{dock_action.rstrip("/")}/_action/status'
        self._map, self._base = str(get('map_frame')), str(get('base_frame'))
        strength, odom = str(get('strength_topic')), str(get('odom_topic'))
        self._watch = DependencyWatch([
            Dependency('docking_server', 'DOCK_SERVER_ABSENT', f'the action {dock_action}', 'dock_server_wait_s',
                       float(get('dock_server_wait_s'))),
            Dependency('beacon', 'NO_BEACON', f'a message on {strength}', 'beacon_timeout_s',
                       float(get('beacon_timeout_s'))),
            Dependency('tf', 'NO_TF', f'the transform {self._map} -> {self._base}', 'tf_timeout_s',
                       float(get('tf_timeout_s'))),
            Dependency('odometry', 'NO_ODOM', f'a message on {odom}', 'odom_timeout_s',
                       float(get('odom_timeout_s')))], node.get_logger().error)
        self._subs = [
            node.create_subscription(Float32, strength,
                                     lambda _: self._watch.seen('beacon', time.monotonic()), QOS_IA368II),
            node.create_subscription(Odometry, odom,
                                     lambda _: self._watch.seen('odometry', time.monotonic()), 10)]
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)
        self._last_stamp = None

    def start(self) -> None:
        self._last_stamp = None
        self._watch.start(time.monotonic())

    def missing(self, now: float) -> Optional[DependencyError]:
        if self._node.count_publishers(self._status_topic) > 0:
            self._watch.seen('docking_server', now)
        stamp = self._transform_stamp()
        if stamp is not None and stamp != self._last_stamp:          # a new transform, not the buffered old one
            self._last_stamp = stamp
            self._watch.seen('tf', now)
        return self._watch.missing(now)

    def _transform_stamp(self):
        try:
            found = self._buffer.lookup_transform(self._map, self._base, Time())
        except Exception:                      # noqa: B902 - no transform: reported by the watch as NO_TF
            return None
        return (found.header.stamp.sec, found.header.stamp.nanosec)

    def close(self) -> None:
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._listener.unregister()
