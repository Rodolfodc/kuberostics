"""`dock_monitor` LifecycleNode (spec 012-R72, R75, R77): the common telemetry of whatever strategy serves the actions,
derived from the action status, feedback and result of both actions, and the explicit error of a missing dependency
(012-R76). Thin glue over `DockMonitorCore` and `DependencyWatch`."""
import importlib
import time

from action_msgs.msg import GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from vacuum_dock.core.monitor_core import TERMINAL_STATUSES, DockMonitorCore
from vacuum_dock.dependency_probe import DependencyProbe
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
        DependencyProbe.declare(self)
        self._timer = None
        self._active = False

    def on_configure(self, state) -> TransitionCallbackReturn:
        self._core = DockMonitorCore(str(self.get_parameter('strategy').value), self.get_logger().info,
                                     code_names=self._code_names())
        self._pub = self.create_lifecycle_publisher(DiagnosticArray, TELEMETRY_TOPIC, 10)
        self._subs, self._results, self._asked, self._to_ask = [], {}, set(), {}
        for name, param in (('dock', 'dock_action'), ('undock', 'undock_action')):
            base = str(self.get_parameter(param).value).rstrip('/')
            self._subs.append(self.create_subscription(
                GoalStatusArray, f'{base}/_action/status', lambda m, n=name: self._on_status(n, m), 10))
            action = importlib.import_module('nav2_msgs.action').DockRobot if name == 'dock' else \
                importlib.import_module('nav2_msgs.action').UndockRobot
            self._results[name] = self.create_client(action.Impl.GetResultService, f'{base}/_action/get_result')
        self._subs.append(self.create_subscription(
            self._feedback_type(), f'{str(self.get_parameter("dock_action").value).rstrip("/")}/_action/feedback',
            lambda m: self._core.on_feedback('dock', int(m.feedback.state)), 10))
        self._probe = DependencyProbe(self, str(self.get_parameter('dock_action').value))
        return TransitionCallbackReturn.SUCCESS

    @staticmethod
    def _code_names() -> dict:
        """Result error code to its constant name, from both actions (NONE is success)."""
        actions = importlib.import_module('nav2_msgs.action')
        names = {}
        for result in (actions.DockRobot.Result, actions.UndockRobot.Result):
            for constant in dir(result):
                value = getattr(result, constant)
                if constant.isupper() and isinstance(value, int) and value > 0:
                    names.setdefault(value, constant)
        return names

    @staticmethod
    def _feedback_type():
        return importlib.import_module('nav2_msgs.action').DockRobot.Impl.FeedbackMessage

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._active = True
        self._probe.start()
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
        for client in self._results.values():
            self.destroy_client(client)
        self._probe.close()
        self.destroy_publisher(self._pub)
        return TransitionCallbackReturn.SUCCESS

    def _on_status(self, action: str, msg: GoalStatusArray) -> None:
        self._core.on_status(action, {_uuid_text(s.goal_info.goal_id): int(s.status) for s in msg.status_list})
        ended = [s for s in msg.status_list if int(s.status) in TERMINAL_STATUSES]
        for status in ended:
            key = f'{action}:{_uuid_text(status.goal_info.goal_id)}'
            if key not in self._asked:
                self._to_ask[key] = (action, status.goal_info.goal_id)
        self._ask_results()

    def _ask_results(self) -> None:
        """Reads the result of each ended goal once; one whose result service is not discovered yet stays pending and
        is asked again at the next tick."""
        ready = [(key, a, g) for key, (a, g) in self._to_ask.items() if self._results[a].service_is_ready()]
        for key, action, goal_id in ready:
            del self._to_ask[key]
            self._asked.add(key)
            client = self._results[action]
            client.call_async(client.srv_type.Request(goal_id=goal_id)).add_done_callback(
                lambda f, a=action, g=_uuid_text(goal_id): self._on_result(a, g, f.result()))

    def _on_result(self, action: str, goal_id: str, response) -> None:
        if response is not None and int(response.status) in TERMINAL_STATUSES:
            result = response.result
            self._core.on_result(action, goal_id, int(result.error_code), getattr(result, 'error_msg', ''))

    def _telemetry(self) -> None:
        self._ask_results()
        self._core.on_dependency(self._probe.missing(time.monotonic()))
        self._pub.publish(diagnostic(self, 'docking_server', self._core.telemetry(self._active)))


def main(args=None) -> None:
    spin(DockMonitorNode, args, SingleThreadedExecutor)


if __name__ == '__main__':
    main()
