"""Synthetic robot for mapping.launch.py: what vacuum_sim_bridge publishes, in a rectangular room, no simulator.

Same scan layout (452 beams from -pi/2 in steps of pi/450, frame laser_link) and same TF chain; the rates default to
those observed at about 0.2x real time (scan 5 Hz, odometry 2 Hz of wall time). The robot drives to and fro on x.
"""
import math
import os
import pathlib
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC_QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEAMS, ANGLE_MIN, INCREMENT = 452, -math.pi / 2, math.pi / 450
ROOM = (-2.0, 2.0, -1.5, 1.5)       # x_min, x_max, y_min, y_max; the robot starts at (0, 0)
SPEED, SPAN = 0.15, 0.8             # m/s of wall time, half length of the drive


def robot_x(elapsed):
    phase = (SPEED * elapsed) % (4 * SPAN)
    return phase if phase <= SPAN else (2 * SPAN - phase if phase <= 3 * SPAN else phase - 4 * SPAN)


def ranges_at(x):
    angles = ANGLE_MIN + INCREMENT * np.arange(BEAMS)
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        along_x = np.where(c > 1e-9, (ROOM[1] - x) / c, np.where(c < -1e-9, (ROOM[0] - x) / c, np.inf))
        along_y = np.where(s > 1e-9, ROOM[3] / s, np.where(s < -1e-9, ROOM[2] / s, np.inf))
    return np.minimum(along_x, along_y)


def transform(stamp, parent, child, x=0.0, z=0.0):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.z = float(x), float(z)
    t.transform.rotation.w = 1.0
    return t


class FakeRobot(Node):
    def __init__(self, scan_hz=5.0, odom_hz=2.0, **kwargs):
        super().__init__('fake_robot', **kwargs)
        self._start = time.monotonic()
        # 1 cm of range noise: exact ranges put a wall on the edge of the map's bounding box, where Karto drops it
        self._noise = np.random.default_rng(1)
        self._scan = self.create_publisher(LaserScan, '/scan', 10)
        self._tf = TransformBroadcaster(self)
        self._static = StaticTransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        self._static.sendTransform([transform(stamp, 'base_footprint', 'base_link', z=0.08),
                                    transform(stamp, 'base_link', 'laser_link', z=0.16)])
        self.create_timer(1.0 / odom_hz, self._odom)
        self.create_timer(1.0 / scan_hz, self._publish_scan)

    def _odom(self):
        x = robot_x(time.monotonic() - self._start)
        self._tf.sendTransform(transform(self.get_clock().now().to_msg(), 'my_robot_odom', 'base_footprint', x=x))

    def _publish_scan(self):
        msg = LaserScan()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'laser_link'
        msg.angle_min, msg.angle_increment = ANGLE_MIN, INCREMENT
        msg.angle_max = ANGLE_MIN + INCREMENT * (BEAMS - 1)
        msg.range_min, msg.range_max = 0.055, 10.0
        ranges = ranges_at(robot_x(time.monotonic() - self._start)) + self._noise.normal(0.0, 0.01, BEAMS)
        msg.ranges = ranges.astype(np.float32).tolist()
        self._scan.publish(msg)


def wait_for(predicate, timeout_s, period_s=0.1):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not predicate():
        time.sleep(period_s)
    return predicate()


def isolation():
    """Environment of the launched processes: the domain conftest.py chose for this test."""
    return {'ROS_DOMAIN_ID': os.environ['ROS_DOMAIN_ID'], 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'ROS_LOCALHOST_ONLY': '0'}


def launch_file():
    from ament_index_python.packages import get_package_share_directory
    return str(pathlib.Path(get_package_share_directory('vacuum_mapping')) / 'launch' / 'mapping.launch.py')


class Probe:
    """A probe node (and optional extra nodes) spun in a thread, in the domain of the test."""

    def __init__(self, *node_factories):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=int(os.environ['ROS_DOMAIN_ID']))
        self.node = rclpy.create_node('mapping_probe', context=self.context)
        self.extra = [factory(context=self.context) for factory in node_factories]
        self.maps, self.static, self.dynamic = [], [], []
        self.node.create_subscription(OccupancyGrid, '/map', self.maps.append, LATCHED)
        self.node.create_subscription(TFMessage, '/tf_static', lambda m: self.static.extend(m.transforms),
                                      STATIC_QOS)
        self.node.create_subscription(TFMessage, '/tf', lambda m: self.dynamic.extend(m.transforms), 100)
        self._clients = {}
        self.executor = MultiThreadedExecutor(num_threads=4, context=self.context)
        for node in (self.node, *self.extra):
            self.executor.add_node(node)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()

    def call(self, srv_type, name, request, timeout_s=30.0):
        client = self._clients.get(name) or self._clients.setdefault(name, self.node.create_client(srv_type, name))
        assert client.wait_for_service(timeout_sec=timeout_s), name
        future = client.call_async(request)
        assert wait_for(future.done, timeout_s), f'{name} did not answer'
        return future.result()

    def is_active(self, node_name, timeout_s=60.0):
        def active():
            state = self.call(GetState, f'/{node_name}/get_state', GetState.Request()).current_state
            return state.id == State.PRIMARY_STATE_ACTIVE
        return wait_for(active, timeout_s, 0.5)

    def publishers_of(self, topic):
        return sorted(info.node_name for info in self.node.get_publishers_info_by_topic(topic))

    def close(self):
        self.executor.shutdown()
        for node in (self.node, *self.extra):
            node.destroy_node()
        rclpy.shutdown(context=self.context)
