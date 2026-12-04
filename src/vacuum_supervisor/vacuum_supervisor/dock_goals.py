"""ROS glue of the DOCKING rows (spec 012): the `DockRobot` and `UndockRobot` action clients of the supervisor.

All decisions are in `DockRows` (pure); this class sends and cancels the goals, forwards results, and measures the
wall-clock bounds (server absent, stale feedback, undock timeout) that the machine turns into failed attempts. A
sequence number drops every callback of a goal that was cancelled or replaced.
"""
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from nav2_msgs.action import DockRobot, UndockRobot
from rclpy.action import ActionClient
from vacuum_interfaces.action import Escape
from vacuum_interfaces.msg import StuckEvent

from vacuum_supervisor.dock_rows import DOCK, EXIT, UNDOCK, silence_expected, undock_server_limit
from vacuum_supervisor.feedback_watchdog import FeedbackWatchdog, SERVER_NOT_READY


# Effects of the machine that this class executes (the node routes exactly these here).
DOCK_EFFECTS = ('send_dock', 'send_undock', 'send_pocket_exit', 'cancel_dock', 'start_dock_retry', 'start_redock')

ACTION_PARAMS = {DOCK: 'dock_action', UNDOCK: 'undock_action', EXIT: 'escape_action'}


class DockGoals:
    def __init__(self, node):
        self._node = node
        self._log = node.get_logger()
        self._clients = {}
        self._seq = 0
        self._pending: Optional[str] = None          # kind to send as soon as the server is up
        self._pending_since = 0.0
        self._handle = None
        self._live = False                           # a goal was sent and has no result: its bounds are measured
        self._kind = ''
        self._navigate = True                        # navigate_to_staging_pose of the next dock goal
        self._state: Optional[int] = None            # last DockRobot feedback state of the goal
        self._retry_timer = None
        self._redock_timer = None                    # the cool-down of 012-R84; stale firings are ignored by token
        self._undock_deadline: Optional[float] = None
        self._watchdog = FeedbackWatchdog(float(node.get_parameter('dock_feedback_stale_s').value), logger=self._log)
        self._counts = {'dock_server_absent': 0, 'dock_feedback_stale': 0, 'undock_timeouts': 0}

    # ---------------------------------------------------------------- lifecycle
    def configure(self) -> None:
        p = self._node.get_parameter
        self._clients = {
            DOCK: ActionClient(self._node, DockRobot, p('dock_action').value),
            UNDOCK: ActionClient(self._node, UndockRobot, p('undock_action').value),
            EXIT: ActionClient(self._node, Escape, p('escape_action').value),          # 012-R80
        }

    def cleanup(self) -> None:
        self.cancel()
        for client in self._clients.values():
            client.destroy()
        self._clients = {}

    def snapshot(self) -> dict:
        return {**self._counts, 'dock_watchdog_armed': self._watchdog.armed}

    # ---------------------------------------------------------------- effects
    def execute(self, effect) -> None:
        match effect.kind:
            case 'send_dock':
                self._navigate = bool(effect.value)
                self._request(DOCK)
            case 'send_undock':
                self._request(UNDOCK)
            case 'send_pocket_exit':
                self._request(EXIT)
            case 'cancel_dock':
                self.cancel()
            case 'start_dock_retry':
                self._start_retry(*effect.value)
            case 'start_redock':
                self._start_redock(*effect.value)

    def _request(self, kind: str) -> None:
        self.cancel()
        self._pending, self._pending_since = kind, time.monotonic()
        self._try_send()

    def cancel(self) -> None:
        self._seq += 1                                 # callbacks of the goal below are stale from now on
        self._pending = None
        self._end_bounds()
        self._stop_redock_timer()
        if self._retry_timer is not None:
            self._node.destroy_timer(self._retry_timer)
            self._retry_timer = None
        handle, self._handle = self._handle, None
        if handle is not None:
            why = self._node._machine.reason if self._node._active else 'supervisor deactivated'
            self._log.info(f'supervisor cancels the {self._kind} goal: {why}')
            handle.cancel_goal_async()

    def _begin_bounds(self, kind: str) -> None:
        """From the moment the goal is sent: a server that never answers the request is bounded too (012-R55, R59)."""
        now = time.monotonic()
        self._live = True
        self._watchdog.arm(now)
        if kind == UNDOCK:
            self._undock_deadline = now + float(self._node.get_parameter('undock_timeout_s').value)

    def _end_bounds(self) -> None:
        self._live = False
        self._undock_deadline = None
        self._watchdog.disarm()

    def _start_retry(self, kind: str, delay_s: float) -> None:
        self.cancel()
        self._log.info(f'{kind} goal retry in {delay_s:.1f} s')
        self._retry_timer = self._node.create_timer(delay_s, self._on_retry)

    def _on_retry(self) -> None:
        if self._retry_timer is not None:
            self._node.destroy_timer(self._retry_timer)
            self._retry_timer = None
        self._node._apply(self._node._machine.on_dock_retry_due())

    def _start_redock(self, delay_s: float, token: int) -> None:
        """One-shot cool-down timer (012-R84); the machine decides, by `token`, whether its firing still counts."""
        self._stop_redock_timer()
        self._log.info(f're-dock wait {delay_s:.1f} s (token {token})')
        self._redock_timer = self._node.create_timer(delay_s, lambda: self._on_redock(token))

    def _stop_redock_timer(self) -> None:
        if self._redock_timer is not None:
            self._node.destroy_timer(self._redock_timer)
            self._redock_timer = None

    def _on_redock(self, token: int) -> None:
        self._stop_redock_timer()
        self._node._apply(self._node._machine.on_redock_due(token))

    # ---------------------------------------------------------------- sending
    def tick(self) -> None:
        self._try_send()

    def _try_send(self) -> None:
        kind = self._pending
        if kind is None:
            return
        client = self._clients[kind]
        if not client.server_is_ready():
            waited = time.monotonic() - self._pending_since
            limit = float(self._node.get_parameter('dock_server_wait_s').value)
            if waited >= limit:
                self._pending = None
                self._counts['dock_server_absent'] += 1
                action = self._node.get_parameter(ACTION_PARAMS[kind]).value
                owner = 'escape_server' if kind == EXIT else 'docking_server'
                self._log.error(f'DOCK_SERVER_ABSENT: action {action} not available within {limit:.1f} s '
                                f'(expected {owner} active in lifecycle_manager_nav or core)')
                self._node._apply(self._node._machine.on_dock_unavailable(
                    'DOCK_SERVER_ABSENT', f'action {action} not available within {limit:.1f} s'))
            return
        self._pending = None
        self._seq += 1
        seq, self._kind = self._seq, kind
        self._state = None
        if kind == DOCK:
            goal = DockRobot.Goal(use_dock_id=True, dock_id=str(self._node.get_parameter('dock_id').value),
                                  navigate_to_staging_pose=self._navigate)
        elif kind == EXIT:
            goal = Escape.Goal(event=StuckEvent(cause=StuckEvent.POCKET_EXIT),
                               timeout_s=float(self._node.get_parameter('pocket_exit_timeout_s').value))
        else:
            limit = float(self._node.get_parameter('undock_timeout_s').value)
            goal = UndockRobot.Goal(max_undocking_time=undock_server_limit(limit))    # default: 30 s wall
        self._log.info(f'sending {kind} goal (dock_id {getattr(goal, "dock_id", "-")}, navigate to staging '
                       f'{getattr(goal, "navigate_to_staging_pose", "-")})')
        self._begin_bounds(kind)
        client.send_goal_async(goal, feedback_callback=lambda fb, s=seq: self._on_feedback(s, fb)).add_done_callback(
            lambda fut, s=seq, k=kind: self._on_accepted(fut, s, k))

    def _on_accepted(self, future, seq: int, kind: str) -> None:
        handle = future.result()
        if seq != self._seq:
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._log.error(f'{kind} goal rejected by the server')
            self._end_bounds()
            self._node._apply(self._result_effects(kind, False, 1, 'goal rejected'))
            return
        self._handle = handle
        self._watchdog.feed(time.monotonic())          # the acceptance counts as a sign of life
        handle.get_result_async().add_done_callback(lambda fut, s=seq, k=kind: self._on_result(fut, s, k))

    def _on_feedback(self, seq: int, feedback) -> None:
        if seq == self._seq:
            self._state = getattr(feedback.feedback, 'state', None)
            self._watchdog.feed(time.monotonic())

    def _on_result(self, future, seq: int, kind: str) -> None:
        wrapped = future.result()
        if seq != self._seq:
            self._log.info(f'{kind} result of a cancelled goal dropped (status {wrapped.status})')
            return
        self._handle = None
        self._end_bounds()
        result = wrapped.result
        ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED and bool(result.success)
        if kind == EXIT:
            message = str(getattr(result, 'strategy', ''))
            self._log.info(f'{kind} finished: status {wrapped.status}, success {ok}, '
                           f'duration {float(result.duration_s):.1f} s')
            self._node._apply(self._result_effects(kind, ok, 0, message))
            return
        message = str(getattr(result, 'error_msg', ''))
        code = int(result.error_code)
        self._log.info(f'{kind} finished: status {wrapped.status}, success {ok}, error '
                       f'{code} {dock_error_label(code)} {message!r}')
        self._node._apply(self._result_effects(kind, ok, code, message))

    def _result_effects(self, kind: str, ok: bool, code: int, message: str):
        machine = self._node._machine
        match kind:
            case 'dock':
                return machine.on_dock_result(ok, code, message)
            case 'exit':
                return machine.on_exit_result(ok, message)
            case _:
                return machine.on_undock_result(ok, code, message)

    # ---------------------------------------------------------------- bounds
    def watch(self, now: float) -> None:
        if not self._live:
            return
        client = self._clients[self._kind]
        reason = self._watchdog.check(now, client.server_is_ready(), silence_expected(self._kind, self._state))
        if reason is not None:
            self._counts['dock_feedback_stale'] += 1
            if reason == SERVER_NOT_READY:
                text = f'the {self._kind} action server disappeared while a goal was running'
                name = 'DOCK_SERVER_ABSENT'
            else:
                what = 'answer to the goal request' if self._handle is None else 'feedback or status'
                text = f'no {what} for {self._watchdog.stale_s:.1f} s (dock_feedback_stale_s)'
                name = 'FEEDBACK_STALE'
            self._log.error(f'{name}: {text}')
            self._node._apply(self._node._machine.on_dock_unavailable(name, text))
        elif self._undock_deadline is not None and now >= self._undock_deadline:
            self._counts['undock_timeouts'] += 1
            text = f'no UndockRobot result within {self._node.get_parameter("undock_timeout_s").value:.1f} s'
            self._log.error(f'UNDOCK_TIMEOUT: {text}')
            self._node._apply(self._node._machine.on_dock_unavailable('UNDOCK_TIMEOUT', text))


def dock_error_label(code: int) -> str:
    from vacuum_supervisor.dock_rows import dock_error_name
    return dock_error_name(code)
