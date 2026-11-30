"""`dock_monitor` LifecycleNode (spec 012-R72, R75, R77): the common telemetry of whatever strategy serves the actions,
derived from the action status and feedback topics. Thin glue over `DockMonitorCore`."""
import importlib

from action_msgs.msg import GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from vacuum_dock.core.monitor_core import DockMonitorCore
from vacuum_dock.node_support import diagnostic, spin

TELEMETRY_TOPIC = '/myRobot/telemetry/docking_server'


def _uuid_text(goal_id) -> str:
    return ''.join(f'{b:02x}' for b in goal_id.uuid)


class DockMonitorNode(LifecycleNode):
    def __init__(self, node_name: str = 'dock_monitor', **kwargs):
        super().__init__(node_name, **kwargs)
        self.declare_parameter('strategy', 'opennav')
        self.declare_parameter('dock_action', '/myRobot/dock')
        self.declare_parameter('undock_action', '/myRobot/undock')
        self.declare_parameter('telemetry_rate_hz', 1.0)
        self._timer = None
        self._active = False

    def on_configure(self, state) -> TransitionCallbackReturn:
        self._core = DockMonitorCore(str(self.get_parameter('strategy').value), self.get_logger().info)
        self._pub = self.create_lifecycle_publisher(DiagnosticArray, TELEMETRY_TOPIC, 10)
        self._subs = []
        for name, param in (('dock', 'dock_action'), ('undock', 'undock_action')):
            base = str(self.get_parameter(param).value).rstrip('/')
            self._subs.append(self.create_subscription(
                GoalStatusArray, f'{base}/_action/status', lambda m, n=name: self._on_status(n, m), 10))
        self._subs.append(self.create_subscription(
            self._feedback_type(), f'{str(self.get_parameter("dock_action").value).rstrip("/")}/_action/feedback',
            lambda m: self._core.on_feedback('dock', int(m.feedback.state)), 10))
        return TransitionCallbackReturn.SUCCESS

    @staticmethod
    def _feedback_type():
        return importlib.import_module('nav2_msgs.action').DockRobot.Impl.FeedbackMessage

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._active = True
        self._timer = self.create_timer(1.0 / float(self.get_parameter('telemetry_rate_hz').value), self._telemetry)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._core.on_deactivate()
        self._active = False
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        super().on_deactivate(state)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        for sub in self._subs:
            self.destroy_subscription(sub)
        self.destroy_publisher(self._pub)
        return TransitionCallbackReturn.SUCCESS

    def _on_status(self, action: str, msg: GoalStatusArray) -> None:
        self._core.on_status(action, {_uuid_text(s.goal_info.goal_id): int(s.status) for s in msg.status_list})

    def _telemetry(self) -> None:
        self._pub.publish(diagnostic(self, 'docking_server', self._core.telemetry(self._active)))


def main(args=None) -> None:
    spin(DockMonitorNode, args)


if __name__ == '__main__':
    main()
