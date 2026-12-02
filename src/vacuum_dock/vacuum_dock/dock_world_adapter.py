"""ROS side of `DockWorld`: plays the robot and the charging base on the graph (spec 012-R73), on its own node and
thread, so a checker that blocks (waiting for an action server, a parameter or a transition) does not stop the TF the
stock server waits for.

Publishes TF (`map` -> `my_robot_odom` -> `base_link`), `/myrobot/odom`, the course beacon and the battery state, and
moves the robot with the `Twist` read from `/myRobot/mux/docking`. It also stands in for the Nav2 local costmap that the
stock server reads for its collision check: an empty (all free) costmap and the robot footprint. Thin glue over the
pure class.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from vacuum_dock.core.dock_world import DockWorld
from vacuum_dock.node_support import QOS_IA368II

PERIOD_S = 0.05
COSTMAP_PERIOD_S = 0.2
COSTMAP_CELLS = 200
COSTMAP_RESOLUTION_M = 0.05
ROBOT_RADIUS_M = 0.18


class DockWorldAdapter:
    def __init__(self, world: DockWorld):
        """Needs `rclpy.init()`; call `close()` before `rclpy.shutdown()`."""
        self.world = world
        node = self._node = rclpy.create_node('dock_fake_world')
        self._last = time.monotonic()
        self._twist = Twist()
        self.muted = set()                # of 'beacon', 'tf', 'odometry': stop publishing it
        self._tf = TransformBroadcaster(node)
        self._static_tf = StaticTransformBroadcaster(node)
        self._static_tf.sendTransform(self._transform('map', 'my_robot_odom', (0.0, 0.0, 0.0)))
        self._odom = node.create_publisher(Odometry, '/myrobot/odom', 10)
        self._strength = node.create_publisher(Float32, '/myRobot/charging_base/strengthSignal', QOS_IA368II)
        self._angle = node.create_publisher(Float32, '/myRobot/charging_base/relativeAngle', QOS_IA368II)
        self._battery = node.create_publisher(BatteryState, '/myRobot/battery_state', QOS_IA368II)
        node.create_subscription(Twist, '/myRobot/mux/docking', self._on_twist, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._costmap = node.create_publisher(Costmap, '/local_costmap/costmap_raw', latched)
        self._footprint = node.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)
        node.create_timer(PERIOD_S, self._tick)
        node.create_timer(COSTMAP_PERIOD_S, self._publish_costmap)
        self._costmap_msg = self._empty_costmap()           # built once: filling it each time would delay the TF
        self._executor = SingleThreadedExecutor()           # no blocking callback: one thread
        self._executor.add_node(node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._executor.shutdown(timeout_sec=5.0)
        self._thread.join(timeout=5.0)
        self._node.destroy_node()

    def _on_twist(self, msg: Twist) -> None:
        self._twist = msg
        self.world.command(msg.linear.x, msg.angular.z, time.monotonic())

    def _transform(self, parent: str, child: str, pose) -> TransformStamped:
        msg = TransformStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.translation.x, msg.transform.translation.y = pose[0], pose[1]
        msg.transform.rotation.z = math.sin(pose[2] / 2.0)
        msg.transform.rotation.w = math.cos(pose[2] / 2.0)
        return msg

    def _tick(self) -> None:
        now = time.monotonic()
        self.world.step(now - self._last, now)
        self._last = now
        transform = self._transform('my_robot_odom', 'base_link', self.world.pose)
        if 'tf' not in self.muted:
            self._tf.sendTransform(transform)
        odom = Odometry()
        odom.header = transform.header
        odom.child_frame_id = transform.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.world.pose[0], self.world.pose[1]
        odom.pose.pose.orientation = transform.transform.rotation
        odom.twist.twist = self._twist
        if 'odometry' not in self.muted:
            self._odom.publish(odom)
        if 'beacon' not in self.muted:
            strength, angle = self.world.beam()
            self._strength.publish(Float32(data=float(strength)))
            self._angle.publish(Float32(data=float(angle)))
        charging = self.world.charging()
        self._battery.publish(BatteryState(
            percentage=0.5, current=1.0 if charging else -1.0,
            power_supply_status=BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
            else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING))

    @staticmethod
    def _empty_costmap() -> Costmap:
        costmap = Costmap()
        costmap.header.frame_id = 'my_robot_odom'
        meta = costmap.metadata
        meta.size_x = meta.size_y = COSTMAP_CELLS
        meta.resolution = COSTMAP_RESOLUTION_M
        meta.origin.position.x = meta.origin.position.y = -COSTMAP_CELLS * COSTMAP_RESOLUTION_M / 2.0
        costmap.data = [0] * (COSTMAP_CELLS * COSTMAP_CELLS)
        return costmap

    def _publish_costmap(self) -> None:
        costmap = self._costmap_msg
        costmap.header.stamp = self._node.get_clock().now().to_msg()
        self._costmap.publish(costmap)
        x, y, _ = self.world.pose
        footprint = PolygonStamped()
        footprint.header = costmap.header
        corners = [2.0 * math.pi * i / 8 for i in range(8)]
        footprint.polygon.points = [Point32(x=x + ROBOT_RADIUS_M * math.cos(a), y=y + ROBOT_RADIUS_M * math.sin(a))
                                    for a in corners]
        self._footprint.publish(footprint)
