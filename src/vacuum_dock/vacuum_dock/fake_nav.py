"""Fake `NavigateToPose` of the conformance runs (spec 012-R05, R06, R08): it hangs or arrives, and records when its
goals started, ended and were asked to cancel. Runs on its own node and thread, so a hanging goal blocks nobody.
"""
import threading
import time
from typing import Callable, Optional

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

HANG = 'hang'
ARRIVE = 'arrive'
POLL_S = 0.02


class FakeNavigateToPose:
    def __init__(self, on_arrive: Optional[Callable[[tuple], None]] = None, arrive_after_s: float = 2.0):
        import rclpy
        self.behaviour = HANG
        self.started = []                 # monotonic times
        self.ended = []
        self.cancel_requests = []
        self._on_arrive = on_arrive if on_arrive is not None else (lambda pose: None)
        self._arrive_after_s = arrive_after_s
        self._closing = False
        self.node = rclpy.create_node('dock_fake_navigator')
        self._server = ActionServer(self.node, NavigateToPose, '/navigate_to_pose', self._execute,
                                    goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=self._on_cancel,
                                    callback_group=ReentrantCallbackGroup())
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    @property
    def active(self) -> bool:
        return len(self.started) > len(self.ended)

    def reset(self, behaviour: str) -> None:
        self.behaviour = behaviour
        self.started, self.ended, self.cancel_requests = [], [], []

    def close(self) -> None:
        self._closing = True
        self._executor.shutdown(timeout_sec=5.0)
        self._thread.join(timeout=5.0)
        self.node.destroy_node()

    def _on_cancel(self, _handle) -> CancelResponse:
        self.cancel_requests.append(time.monotonic())
        return CancelResponse.ACCEPT

    def _execute(self, handle):
        begun = time.monotonic()
        self.started.append(begun)
        waiting = True
        while waiting:
            time.sleep(POLL_S)
            arrived = self.behaviour == ARRIVE and time.monotonic() - begun >= self._arrive_after_s
            waiting = not (handle.is_cancel_requested or self._closing or arrived)
        self.ended.append(time.monotonic())
        if handle.is_cancel_requested:
            handle.canceled()
        elif self._closing:
            handle.abort()
        else:
            target = handle.request.pose.pose.position
            self._on_arrive((target.x, target.y))
            handle.succeed()
        return NavigateToPose.Result()
