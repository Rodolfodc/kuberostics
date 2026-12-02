"""`dock_stub`: the stub strategy, the worked example of the minimum a strategy implements (spec 012-R74, D-44).

One LifecycleNode named `docking_server` that serves `DockRobot` and `UndockRobot` without moving the robot and
publishes no motion at all (so `mux/docking` is never used). A dock goal succeeds when the beam reports contact
strength (fresh within `signal_timeout_s`), else it ends with FAILED_TO_DETECT_DOCK (904) after
`initial_perception_timeout`; an undock goal succeeds at once. Goals are rejected while the node is not active."""
import time

from nav2_msgs.action import DockRobot, UndockRobot
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from std_msgs.msg import Float32

from vacuum_dock.node_support import QOS_IA368II, spin
from vacuum_sim_bridge.dock_profile import DockProfile

FAILED_TO_DETECT_DOCK = 904


class DockStubNode(LifecycleNode):
    def __init__(self, node_name: str = 'docking_server', **kwargs):
        super().__init__(node_name, **kwargs)
        self.declare_parameter('strength_topic', '/myRobot/charging_base/strengthSignal')
        self.declare_parameter('contact_strength', DockProfile().contact_strength())
        self.declare_parameter('signal_timeout_s', 0.6)
        self.declare_parameter('initial_perception_timeout', 2.0)
        self.declare_parameter('dock_action', '/myRobot/dock')
        self.declare_parameter('undock_action', '/myRobot/undock')
        self._active = False
        self._strength = None
        self._servers = []

    def on_configure(self, state) -> TransitionCallbackReturn:
        group = ReentrantCallbackGroup()
        self._sub = self.create_subscription(Float32, str(self.get_parameter('strength_topic').value),
                                             self._on_strength, QOS_IA368II)
        self._servers = [
            ActionServer(self, DockRobot, str(self.get_parameter('dock_action').value), self._dock,
                         goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=group),
            ActionServer(self, UndockRobot, str(self.get_parameter('undock_action').value), self._undock,
                         goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=group)]
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        self._active = True
        self.get_logger().info('activated: serving DockRobot and UndockRobot without moving')
        return super().on_activate(state)

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        for server in self._servers:
            server.destroy()
        self._servers = []
        self.destroy_subscription(self._sub)
        return TransitionCallbackReturn.SUCCESS

    def _on_goal(self, request) -> GoalResponse:
        if not self._active:
            self.get_logger().warning('goal rejected: the node is not active')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_strength(self, msg: Float32) -> None:
        self._strength = (float(msg.data), time.monotonic())

    def _in_contact(self) -> bool:
        if self._strength is None:
            return False
        value, at = self._strength
        return (time.monotonic() - at <= float(self.get_parameter('signal_timeout_s').value)
                and value >= float(self.get_parameter('contact_strength').value))

    def _dock(self, goal_handle):
        started = time.monotonic()
        limit = float(self.get_parameter('initial_perception_timeout').value)
        self.get_logger().info(f'DockRobot goal accepted (dock_id {goal_handle.request.dock_id!r})')
        feedback = DockRobot.Feedback(state=DockRobot.Feedback.INITIAL_PERCEPTION)
        while time.monotonic() - started < limit:
            if goal_handle.is_cancel_requested:
                self.get_logger().info('DockRobot goal canceled by the client')
                goal_handle.canceled()
                return DockRobot.Result()
            if self._in_contact():
                self.get_logger().info(f'DockRobot succeeded after {time.monotonic() - started:.1f} s')
                goal_handle.succeed()
                return DockRobot.Result(success=True)
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)
        text = (f'FAILED_TO_DETECT_DOCK: no strength >= {self.get_parameter("contact_strength").value:.2f} on '
                f'{self.get_parameter("strength_topic").value} within {limit:.1f} s')
        self.get_logger().error(text)
        goal_handle.abort()
        return DockRobot.Result(success=False, error_code=FAILED_TO_DETECT_DOCK)

    def _undock(self, goal_handle):
        self.get_logger().info('UndockRobot goal accepted: succeeding without moving')
        goal_handle.succeed()
        return UndockRobot.Result(success=True)


def main(args=None) -> None:
    spin(DockStubNode, args)


if __name__ == '__main__':
    main()
