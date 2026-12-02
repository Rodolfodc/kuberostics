"""my_robot_charging_base_node (plain Node on purpose, D-27 exception approved 2026-11-29): the simulated beacon.

Publishes `/myRobot/charging_base/strengthSignal` and `relativeAngle` (Float32) continuously at `dock.rate_hz`, with
0.0 meaning "no beam" (D-41). A missing scene signal repeats the last valid pair for up to `beam_hold_s` (see
`beacon_core`), so "no beam" and a lost beam are reported that much later; the launches scale it by
`sim_slowdown`, like the estimator's signal timeout, which it stays below. With `beacon:=sim` the launch remaps the same outputs of `myrobot_server` to sinks, so
this node is their only publisher. Needs the `dock.*` block of the robot profile (it fails at startup with the
missing keys otherwise: a robot without a dock has no beacon)."""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from vacuum_sim_bridge.beacon_core import BEAM_HOLD_S, BeaconBridge
from vacuum_sim_bridge.dock_profile import DockProfile, dock_fields
from vacuum_sim_bridge.node_support import declare_connection, make_client

STRENGTH_TOPIC = '/myRobot/charging_base/strengthSignal'
ANGLE_TOPIC = '/myRobot/charging_base/relativeAngle'
RATE_REPORT_S = 30.0


class ChargingBaseNode(Node):
    def __init__(self, client=None, **kwargs):
        super().__init__('my_robot_charging_base_node', **kwargs)
        declare_connection(self)
        self.declare_parameter('robot_path', '/myRobot')
        self.declare_parameter('beam_hold_s', BEAM_HOLD_S)
        for key, default in dock_fields():
            self.declare_parameter(key, default)
        values = {key: self.get_parameter(key).value for key, _ in dock_fields()}
        self._dock = DockProfile.from_dock_keys(values)
        self._client = client if client is not None else make_client(self)
        self._core = BeaconBridge(self._client, self._dock, self.get_parameter('robot_path').value,
                                  logger=self.get_logger().info,
                                  hold_s=float(self.get_parameter('beam_hold_s').value))
        self._pub_strength = self.create_publisher(Float32, STRENGTH_TOPIC, _qos())
        self._pub_angle = self.create_publisher(Float32, ANGLE_TOPIC, _qos())
        self._polls, self._since = 0, time.monotonic()
        self.create_timer(1.0 / self._dock.rate_hz, self.tick)
        self.get_logger().info(f'beacon bridge at {self._dock.rate_hz} Hz, signals <handle>{self._dock.strength_signal} '
                               f'and <handle>{self._dock.angle_signal}')

    def _report_rate(self):
        """Each Remote API call can wait a simulation step, so a slow simulator caps the rate below dock.rate_hz."""
        self._polls += 1
        elapsed = time.monotonic() - self._since
        if elapsed >= RATE_REPORT_S:
            self.get_logger().info(f'beacon rate {self._polls / elapsed:.1f} Hz of {self._dock.rate_hz} Hz '
                                   f'configured, {self._core.torn} torn readings skipped, '
                                   f'{self._core.held} missing readings held')
            self._polls, self._since = 0, time.monotonic()

    def tick(self):
        try:
            reading = self._core.poll()
        except Exception as exc:
            self.get_logger().warning(f'simulator not ready: {exc}', throttle_duration_sec=5.0)
            return
        self._report_rate()
        if reading is None:                    # torn: the listeners keep their last value until it ages out
            return
        strength, angle = reading
        self._pub_strength.publish(Float32(data=float(strength)))
        self._pub_angle.publish(Float32(data=float(angle)))


def _qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def main(args=None):
    rclpy.init(args=args)
    node = ChargingBaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
