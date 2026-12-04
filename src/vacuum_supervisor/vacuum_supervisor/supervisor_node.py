"""`supervisor` LifecycleNode (spec 001): thin glue between ROS and `SubmodeMachine`.

All decisions live in `SubmodeMachine` (pure Python). This node only wires topics, actions and the
service to the machine and executes the `Effect`s it returns (D-18). Logs go through the node logger
and a DiagnosticArray with the machine metrics is published periodically (D-20).
"""
import time
from typing import Callable, Optional

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
# RCLError is not re-exported by a public rclpy module on Jazzy; this path works on Jazzy and Lyrical.
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from vacuum_interfaces.action import CoverRoom, Escape, Explore
from vacuum_interfaces.msg import Notification, StuckEvent, Submode

from vacuum_supervisor.explore_graph_diagnostics import ExploreGraphDiagnostics, build_snapshot
from vacuum_supervisor.explore_client_keeper import GAVE_UP, READY, ExploreClientKeeper
from vacuum_supervisor.feedback_watchdog import CancelWindow, FeedbackWatchdog
from vacuum_supervisor.slowdown import ESCAPE_TIMEOUT_S
from vacuum_supervisor.dock_goals import DOCK_EFFECTS, DockGoals
from vacuum_supervisor.submode_machine import Effect, SubmodeMachine

# QoS of the IA368II contract (specs/000-system/contracts/topics.yaml, profile ia368ii).
QOS_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
EXPLORED_TOPIC = '/myRobot/map/explored'      # 003-R13, latched
QOS_IA368II = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
WATCHDOG_PERIOD_S = 0.1     # detection resolution of 005-R34 (inside the 0.5 s margin of the test)
NAV_CANCEL_RETRY_S = 0.25     # an unanswered cancel request is replaced after this long
SEVERITY = {'INFO': Notification.INFO, 'WARN': Notification.WARN, 'ERROR': Notification.ERROR}


class SupervisorNode(LifecycleNode):
    def __init__(self, node_name: str = 'supervisor', dock_requester: Optional[Callable[[], None]] = None,
                 **kwargs):
        """`dock_requester` is the injected mechanism that asks the IA368II orchestrator for docking (005-R30).

        Default: `/myRobot/start_stop` with the command `dock_command` (see `_request_dock_default`).
        """
        super().__init__(node_name, **kwargs)
        self.declare_parameter('escape_timeout_s', ESCAPE_TIMEOUT_S)      # 001-R09
        # How long a stuck event waits for a not yet discovered escape server before it counts as a failed
        # escape. The escape_timeout_s clock (001-R09) starts at the stuck event, not after this wait.
        self.declare_parameter('escape_server_wait_s', 2.0)
        self.declare_parameter('publish_rate_hz', 5.0)        # submode and lock, plan 001
        self.declare_parameter('telemetry_rate_hz', 1.0)      # D-20
        self.declare_parameter('mode_topic', '/myRobot/behaviour/mode')
        self.declare_parameter('cover_room_action', '/myRobot/cover_room')
        self.declare_parameter('escape_action', '/myRobot/escape')
        # 005-R30 and dock-when-idle (owner decision 2026-11-29): on by default, an idle robot must be on the dock.
        self.declare_parameter('dock_after_coverage', True)
        self.declare_parameter('dock_request_timeout_s', 30.0)
        # The dock request is retried indefinitely: dock_request_timeout_s between attempts 1 to 3, then this period.
        self.declare_parameter('dock_retry_period_s', 30.0)
        # 005-R30: in CLEANING the IA368II behaviour_server answers "stop" with AUTODOCKING (and sets
        # stop_requested, so after charging it ends in CHARGED instead of resuming CLEANING).
        self.declare_parameter('start_stop_service', '/myRobot/start_stop')
        self.declare_parameter('dock_command', 'stop')
        # 005-R40: after a battery-initiated dock, `start` once when the mode reaches CHARGED.
        self.declare_parameter('resume_after_battery_dock', True)
        self.declare_parameter('resume_command', 'start')
        # Fraction 0..1 (0.0 disables): at or below it in CLEANING the supervisor requests docking itself (the IA368II
        # BATTERY_LOW 0.25 is hard-coded and read-only). Same request path as dock-when-idle.
        self.declare_parameter('battery_dock_threshold', 0.5)
        # 003-R14: EXPLORING rows; off by default (spec 001 holds unchanged until amendment A1).
        self.declare_parameter('explore_on_start', False)
        self.declare_parameter('explore_action', '/myRobot/explore')
        # 005-R45: a pending Explore goal whose server stays "not ready" recreates the client every
        # explore_client_recreate_s (scaled by sim_slowdown), then gives up after explore_client_max_recreates.
        self.declare_parameter('explore_client_recreate_s', 10.0)
        self.declare_parameter('explore_client_max_recreates', 6)
        # 005-R34: the supervisor watches the feedback of cover_room (1 Hz from the server). A killed server does
        # not cancel its Nav2 goal and controller_server keeps publishing, so after feedback_stale_s without
        # feedback (or a server that is not ready) all /navigate_to_pose goals are cancelled within nav_cancel_s.
        self.declare_parameter('feedback_stale_s', 2.5)
        self.declare_parameter('nav_cancel_s', 1.0)
        self.declare_parameter('nav_action', '/navigate_to_pose')
        # Spec 012: DockRobot / UndockRobot goals of the stock opennav_docking server (or any strategy). The launch sets
        # dock_goal_enabled from the strategy manifest; false keeps every row as before the spec (012-R57).
        self.declare_parameter('dock_goal_enabled', False)
        self.declare_parameter('dock_action', '/myRobot/dock')
        self.declare_parameter('undock_action', '/myRobot/undock')
        self.declare_parameter('dock_id', 'home_dock')
        self.declare_parameter('dock_max_attempts', 2)
        self.declare_parameter('dock_retry_delay_s', 3.0)
        self.declare_parameter('dock_feedback_stale_s', 10.0)
        self.declare_parameter('dock_server_wait_s', 10.0)
        self.declare_parameter('start_docked', False)
        self.declare_parameter('undock_max_attempts', 4)           # 012-R82 (was 2)
        self.declare_parameter('undock_retry_delay_s', 3.0)        # scaled by sim_slowdown
        self.declare_parameter('undock_retry_backoff', 2.0)        # 012-R82: delay n = delay * backoff^(n-1)
        self.declare_parameter('undock_timeout_s', 60.0)
        self.declare_parameter('exit_pocket_enabled', True)        # 012-R80
        self.declare_parameter('pocket_exit_timeout_s', 30.0)      # 012-R80, scaled by sim_slowdown
        self.declare_parameter('dock_redock_cooldown_s', 60.0)     # 012-R84, scaled by sim_slowdown
        self.declare_parameter('dock_max_episodes', 3)             # 012-R85, at least 1 (refused at configure)
        self._dock_requester = dock_requester if dock_requester is not None else self._request_dock_default
        self._dock_client = None
        self._dock_timer = None
        self._active = False
        # Created once, not per configure: the stop lock must survive a deactivate/activate or
        # cleanup/configure cycle (001-R22). Only a process restart starts unlocked.
        self._machine = SubmodeMachine(
            logger=self.get_logger(), dock_after_coverage=bool(self.get_parameter('dock_after_coverage').value),
            explore_on_start=bool(self.get_parameter('explore_on_start').value),
            battery_dock_threshold=float(self.get_parameter('battery_dock_threshold').value),
            dock_goal_enabled=bool(self.get_parameter('dock_goal_enabled').value),
            start_docked=bool(self.get_parameter('start_docked').value),
            dock_max_attempts=int(self.get_parameter('dock_max_attempts').value),
            dock_retry_delay_s=float(self.get_parameter('dock_retry_delay_s').value),
            undock_max_attempts=int(self.get_parameter('undock_max_attempts').value),
            undock_retry_delay_s=float(self.get_parameter('undock_retry_delay_s').value),
            exit_pocket=bool(self.get_parameter('exit_pocket_enabled').value),
            undock_retry_backoff=float(self.get_parameter('undock_retry_backoff').value),
            resume_after_battery_dock=bool(self.get_parameter('resume_after_battery_dock').value),
            dock_redock_cooldown_s=float(self.get_parameter('dock_redock_cooldown_s').value),
            dock_max_episodes=max(1, int(self.get_parameter('dock_max_episodes').value)))
        self._dock_goals = DockGoals(self)
        self._last_stuck: Optional[StuckEvent] = None
        self._cover_handle = None
        self._escape_handle = None
        self._explore_handle = None
        self._explore_seq = 0              # same for explore (003-R14)
        self._pending_explore = False
        self._escape_seq = 0               # identifies the escape goal whose result still matters
        self._cover_seq = 0                # same for cover_room: a late acceptance must not outlive a cancel
        self._escape_timer = None
        self._pending_cover = False        # goal to send as soon as the server is up
        self._pending_escape_deadline: Optional[float] = None   # monotonic; set while waiting for the server
        self._timers = []
        self._watchdog = FeedbackWatchdog(float(self.get_parameter('feedback_stale_s').value),
                                          logger=self.get_logger())
        self._explore_watchdog = FeedbackWatchdog(float(self.get_parameter('feedback_stale_s').value),
                                                  logger=self.get_logger())
        self._cancel_window = CancelWindow(float(self.get_parameter('nav_cancel_s').value),
                                           logger=self.get_logger())
        self._nav_cancel_client = None
        self._nav_cancel_future = None     # last cancel request; replaced on retry, never a permanent guard
        self._nav_cancel_sent_at = 0.0
        self._nav_cancels = 0

    # ---------------------------------------------------------------- lifecycle
    def on_configure(self, state) -> TransitionCallbackReturn:
        log = self.get_logger()
        episodes = int(self.get_parameter('dock_max_episodes').value)
        if episodes < 1:                                           # 012-R85: the machine was built with 1
            log.error(f'dock_max_episodes must be at least 1, got {episodes}: configure refused')
            return TransitionCallbackReturn.FAILURE
        self._pub_submode = self.create_lifecycle_publisher(Submode, '/myRobot/behaviour/submode', QOS_IA368II)
        self._pub_lock = self.create_lifecycle_publisher(Bool, '/myRobot/mux/lock_stop', QOS_IA368II)
        self._pub_notify = self.create_lifecycle_publisher(Notification, '/myRobot/notifications', 10)
        self._pub_telemetry = self.create_lifecycle_publisher(
            DiagnosticArray, '/myRobot/telemetry/supervisor', 10)
        self._sub_mode = self.create_subscription(
            String, self.get_parameter('mode_topic').value, self._on_mode, QOS_IA368II)
        self._sub_battery = self.create_subscription(
            BatteryState, '/myRobot/battery_state', self._on_battery, QOS_IA368II)
        self._sub_stuck = self.create_subscription(StuckEvent, '/myRobot/stuck', self._on_stuck, 10)
        self._cover_client = ActionClient(self, CoverRoom, self.get_parameter('cover_room_action').value)
        self._escape_client = ActionClient(self, Escape, self.get_parameter('escape_action').value)
        self._explore_keeper = ExploreClientKeeper(
            self._make_explore_client(), self._make_explore_client,
            float(self.get_parameter('explore_client_recreate_s').value),
            int(self.get_parameter('explore_client_max_recreates').value), self.get_logger())
        self._explore_diag = ExploreGraphDiagnostics(self._explore_graph_snapshot, self.get_logger())   # logs only
        self._dock_goals.configure()
        self._sub_explored = self.create_subscription(Bool, EXPLORED_TOPIC, self._on_explored, QOS_LATCHED)
        self._srv_reset = self.create_service(Trigger, '/myRobot/supervisor/reset', self._on_reset)
        self._configure_dock_client()
        self._nav_cancel_client = self.create_client(
            CancelGoal, str(self.get_parameter('nav_action').value).rstrip('/') + '/_action/cancel_goal')
        log.info('configured')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._active = True
        self._timers = [
            self.create_timer(1.0 / self.get_parameter('publish_rate_hz').value, self._tick),
            self.create_timer(1.0 / self.get_parameter('telemetry_rate_hz').value, self._publish_telemetry),
            self.create_timer(WATCHDOG_PERIOD_S, self._watchdog_tick),
        ]
        self.get_logger().info('activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._active = False
        self._cancel_actions()
        self._stop_dock_timer()
        self._cancel_window.done()
        self._drop_nav_cancel_request()
        self._machine.on_mode('')          # back to NONE; the lock is kept
        for t in self._timers:
            self.destroy_timer(t)
        self._timers = []
        super().on_deactivate(state)
        self.get_logger().info('deactivated')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        for pub in (self._pub_submode, self._pub_lock, self._pub_notify, self._pub_telemetry):
            self.destroy_publisher(pub)
        self.destroy_subscription(self._sub_mode)
        self.destroy_subscription(self._sub_battery)
        self.destroy_subscription(self._sub_stuck)
        self.destroy_service(self._srv_reset)
        self._cover_client.destroy()
        self._escape_client.destroy()
        self._explore_client.destroy()
        self._dock_goals.cleanup()
        self.destroy_subscription(self._sub_explored)
        if self._dock_client is not None:
            self.destroy_client(self._dock_client)
            self._dock_client = None
        if self._nav_cancel_client is not None:
            self.destroy_client(self._nav_cancel_client)
            self._nav_cancel_client = None
        return TransitionCallbackReturn.SUCCESS

    # ---------------------------------------------------------------- inputs
    def _on_mode(self, msg: String) -> None:
        if self._active:
            self._apply(self._machine.on_mode(msg.data))

    def _on_battery(self, msg: BatteryState) -> None:
        if self._active:
            self._apply(self._machine.on_battery(msg.percentage))

    def _on_stuck(self, msg: StuckEvent) -> None:
        if self._active:
            self._last_stuck = msg
            self._apply(self._machine.on_stuck())

    def _on_explored(self, msg: Bool) -> None:
        if self._active:
            self._apply(self._machine.on_explored(bool(msg.data)))

    def _on_reset(self, request, response):
        effects = self._machine.reset() if self._active else []
        self._apply(effects)
        response.success = bool(effects)
        response.message = 'lock released' if effects else f'nothing to reset (submode {self._machine.submode})'
        self.get_logger().info(f'reset requested: {response.message}')
        return response

    # ---------------------------------------------------------------- effects
    def _apply(self, effects) -> None:
        for e in effects:
            self._execute(e)

    def _execute(self, effect: Effect) -> None:
        if effect.kind == 'cancel_actions':
            self._cancel_actions()
        elif effect.kind == 'send_cover_room':
            self._pending_cover = True
            self._try_send_cover_room()
        elif effect.kind == 'send_explore':
            self._pending_explore = True
            self._try_send_explore()
        elif effect.kind in DOCK_EFFECTS:
            self._dock_goals.execute(effect)
        elif effect.kind == 'send_escape':
            self._send_escape()
        elif effect.kind == 'request_dock':
            self._request_dock()
        elif effect.kind == 'request_resume':
            self._send_start_stop(str(self.get_parameter('resume_command').value), 'resume')
        elif effect.kind == 'start_dock_timer':
            self._start_dock_timer(effect.value)
        elif effect.kind == 'cancel_dock_timer':
            self._stop_dock_timer()
        elif effect.kind == 'lock_stop':
            self.get_logger().warning(f'lock_stop = {self._machine.locked}')
            self._pub_lock.publish(Bool(data=self._machine.locked))
        elif effect.kind == 'notify':
            severity, code, *detail = effect.value
            text = detail[0] if detail else f'submode {self._machine.submode} ({self._machine.reason})'
            self._notify(severity, code, f'{code}: {text}')
        else:
            self.get_logger().error(f'unknown effect {effect.kind}')

    def _notify(self, severity: str, code: str, text: str) -> None:
        msg = Notification(severity=SEVERITY[severity], source=self.get_name(), code=code, text=text)
        msg.stamp = self.get_clock().now().to_msg()
        self._pub_notify.publish(msg)
        self.get_logger().warning(f'notification {severity} {code}')

    def _cancel_actions(self) -> None:
        self._pending_cover = False
        self._pending_explore = False
        self._explore_diag.reset()
        self._explore_keeper.reset()       # the wait for the explore server ends with the goal
        self._pending_escape_deadline = None
        self._cover_seq += 1               # any callback of the goals cancelled below is stale
        self._explore_seq += 1
        self._watchdog.disarm()
        self._explore_watchdog.disarm()
        self._escape_seq += 1
        self._stop_escape_timer()
        self._dock_goals.cancel()
        for handle in (self._cover_handle, self._explore_handle, self._escape_handle):
            if handle is not None:
                handle.cancel_goal_async()
        self._cover_handle = self._explore_handle = self._escape_handle = None

    # ---------------------------------------------------------------- cover_room
    def _try_send_cover_room(self) -> None:
        if not self._pending_cover:
            return
        if self._cancel_window.holds(time.monotonic()):
            # 003-R31: the cancel-all of /navigate_to_pose after an explore loss is still being delivered; a retry
            # of it must not hit the Nav2 goal of the coverage that follows. Resent from the tick (<= nav_cancel_s).
            self.get_logger().debug('cover_room held: navigate_to_pose cancel in progress')
            return
        if not self._cover_client.server_is_ready():
            self.get_logger().warning('cover_room server not ready, will retry')
            return
        self._pending_cover = False
        self._cover_seq += 1
        seq = self._cover_seq
        goal = CoverRoom.Goal(room_id='', passes=1)
        self.get_logger().info('sending cover_room goal')
        self._cover_client.send_goal_async(
            goal, feedback_callback=lambda fb, s=seq: self._on_cover_feedback(s)).add_done_callback(
            lambda fut, s=seq: self._on_cover_accepted(fut, s))

    def _on_cover_accepted(self, future, seq: int) -> None:
        handle = future.result()
        if seq != self._cover_seq:                    # cancelled (mode change, stuck) before being accepted
            self.get_logger().info('cover_room goal accepted after a cancel: cancelling it')
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().error('cover_room goal rejected')
            return
        self._cover_handle = handle
        self._watchdog.arm(time.monotonic())          # 005-R34
        handle.get_result_async().add_done_callback(lambda fut, s=seq: self._on_cover_result(fut, s))

    def _on_cover_feedback(self, seq: int) -> None:
        if seq == self._cover_seq:
            self._watchdog.feed(time.monotonic())

    def _on_cover_result(self, future, seq: int) -> None:
        status = future.result().status
        self.get_logger().info(f'cover_room finished with status {status}')
        if seq != self._cover_seq:                    # cancelled by us (mode change, stuck): not a result
            return
        self._cover_handle = None
        self._watchdog.disarm()
        wrapped = future.result()
        ok = status == GoalStatus.STATUS_SUCCEEDED and bool(wrapped.result.success)
        self._apply(self._machine.on_cover_result(success=ok))      # 005-R30 (no-op while the rows are off)

    # ---------------------------------------------------------------- explore (003-R14)
    def _make_explore_client(self):
        return ActionClient(self, Explore, self.get_parameter('explore_action').value)

    def _explore_graph_snapshot(self) -> str:
        def names(infos):
            return [(i.node_namespace.rstrip('/') + '/' + i.node_name) for i in infos]
        return build_snapshot(
            self.get_parameter('explore_action').value, self._explore_client.server_is_ready,
            lambda t: names(self.get_publishers_info_by_topic(t)),
            lambda t: names(self.get_subscriptions_info_by_topic(t)),
            lambda: [n for n, _ in self.get_service_names_and_types()])

    @property
    def _explore_client(self):
        return self._explore_keeper.client

    def _try_send_explore(self) -> None:
        if not self._pending_explore:
            return
        now = time.monotonic()
        verdict = self._explore_keeper.poll(now)
        self._explore_diag.on_poll(verdict, self._explore_keeper.recreates, now)
        if verdict == GAVE_UP:
            self._pending_explore = False
            self._explore_seq += 1
            self._apply(self._machine.on_explore_result(success=False))   # continues with the partial map
            return
        if verdict != READY:
            return
        self._pending_explore = False
        self._explore_seq += 1
        seq = self._explore_seq
        goal = Explore.Goal(timeout_s=0.0)               # 0 = the server's explore_timeout_s
        self.get_logger().info('sending explore goal')
        self._explore_client.send_goal_async(
            goal, feedback_callback=lambda fb, s=seq: self._on_explore_feedback(s)).add_done_callback(
            lambda fut, s=seq: self._on_explore_accepted(fut, s))

    def _on_explore_accepted(self, future, seq: int) -> None:
        handle = future.result()
        if seq != self._explore_seq:                  # cancelled (mode change, stuck) before being accepted
            self.get_logger().info('explore goal accepted after a cancel: cancelling it')
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().error('explore goal rejected: treated as a failed exploration')
            self._apply(self._machine.on_explore_result(success=False))
            return
        self._explore_handle = handle
        self._explore_watchdog.arm(time.monotonic())  # 003-R31, 005-R34
        handle.get_result_async().add_done_callback(lambda fut, s=seq: self._on_explore_result(fut, s))

    def _on_explore_feedback(self, seq: int) -> None:
        if seq == self._explore_seq:
            self._explore_watchdog.feed(time.monotonic())

    def _on_explore_result(self, future, seq: int) -> None:
        wrapped = future.result()
        status = wrapped.status
        self.get_logger().info(f'explore finished with status {status}')
        if seq != self._explore_seq:                  # cancelled by us (mode change, stuck): not a result
            return
        self._explore_handle = None
        self._explore_watchdog.disarm()
        ok = status == GoalStatus.STATUS_SUCCEEDED and bool(wrapped.result.success)
        self._apply(self._machine.on_explore_result(success=ok))   # aborted or cancelled by the server: failed

    def _on_explore_lost(self, reason: str, now: float) -> None:
        self._explore_seq += 1                        # a late result of the lost goal is stale
        handle, self._explore_handle = self._explore_handle, None
        self._cancel_nav_for_loss(now)
        if handle is not None:
            handle.cancel_goal_async()                # best effort: the server may be gone
        silence = self._explore_watchdog.last_silence_s
        self.get_logger().error(f'explore server lost ({reason}, silent for {silence:.2f} s): '
                                'cancelled /navigate_to_pose, action failed')
        self._apply(self._machine.on_explore_result(success=False))   # continues with the partial map

    # ---------------------------------------------------------------- watchdog (005-R34)
    def _watchdog_tick(self) -> None:
        now = time.monotonic()
        reason = self._watchdog.check(now, self._cover_client.server_is_ready())
        if reason is not None:
            self._on_cover_lost(reason, now)
        reason = self._explore_watchdog.check(now, self._explore_client.server_is_ready())
        if reason is not None:
            self._on_explore_lost(reason, now)
        if self._cancel_window.pending:
            self._try_cancel_nav(now)
        self._dock_goals.watch(now)

    def _on_cover_lost(self, reason: str, now: float) -> None:
        self._cover_seq += 1                          # a late result of the lost goal is stale
        handle, self._cover_handle = self._cover_handle, None
        self._cancel_nav_for_loss(now)
        if handle is not None:
            handle.cancel_goal_async()                # best effort: the server may be gone
        self.get_logger().error(f'cover_room server lost ({reason}, silent for {self._watchdog.last_silence_s:.2f} s): '
                                'cancelled /navigate_to_pose, action failed')
        self._apply(self._machine.on_cover_result(success=False))     # treated as a failed action (005-R30 rows)

    def _cancel_nav_for_loss(self, now: float) -> None:
        """Sends the cancel-all of a lost server. Nothing on the way here may log (005-R34): an rclpy log call looks
        up its caller with many GIL-releasing system calls and was measured to block for seconds on Lyrical."""
        # A new cover_room goal is held by _try_send_cover_room (CancelWindow.holds) while this window is pending
        # (<= nav_cancel_s), so the cancel-all and its retries cannot hit the Nav2 goals of a new coverage.
        # Every call site of the window uses time.monotonic().
        self._drop_nav_cancel_request()              # a request left unanswered by an earlier loss must not block
        self._cancel_window.start(now)
        self._try_cancel_nav(now)

    def _drop_nav_cancel_request(self) -> None:
        fut, self._nav_cancel_future = self._nav_cancel_future, None
        if fut is not None and not fut.done() and self._nav_cancel_client is not None:
            self._nav_cancel_client.remove_pending_request(fut)
        self._nav_cancel_sent_at = 0.0

    def _try_cancel_nav(self, now: float) -> None:
        """Cancel request with zero goal id and zero stamp = cancel all goals of the action (idempotent).

        An unanswered request is replaced every NAV_CANCEL_RETRY_S until the window (nav_cancel_s) is over.
        """
        if not self._cancel_window.should_try(now):
            self._drop_nav_cancel_request()          # window over (or never started): nothing stays in flight
            return
        if self._nav_cancel_future is not None and now - self._nav_cancel_sent_at < NAV_CANCEL_RETRY_S:
            return
        if not self._nav_cancel_client.service_is_ready():
            self.get_logger().warning('navigate_to_pose cancel service not ready, will retry')
            return
        self._drop_nav_cancel_request()
        self._nav_cancels += 1
        self._nav_cancel_sent_at = now
        self._nav_cancel_future = self._nav_cancel_client.call_async(CancelGoal.Request())
        self._nav_cancel_future.add_done_callback(self._on_nav_cancel_done)
        self.get_logger().warning('cancelling all navigate_to_pose goals')     # after the send (005-R34)

    def _on_nav_cancel_done(self, future) -> None:
        if future is not self._nav_cancel_future:
            return                                    # answer of a replaced request
        self._nav_cancel_future = None
        try:
            code = future.result().return_code
        except Exception as exc:                      # noqa: B902
            self.get_logger().error(f'navigate_to_pose cancel failed: {exc!r}')
            return                                    # the window decides whether to retry
        self._cancel_window.done()                    # before the log: it may outlast the window
        self.get_logger().info(f'navigate_to_pose cancel answered (return_code {code})')

    # ---------------------------------------------------------------- docking request (005-R30)
    def _configure_dock_client(self) -> None:
        try:
            from myrobot_interfaces.srv import StartStop        # third party (IA368II), not always installed
        except ImportError:
            self._start_stop_type = None
            self.get_logger().warning('myrobot_interfaces not importable: the default docking request is '
                                      'unavailable (inject dock_requester or install the package)')
            return
        self._start_stop_type = StartStop
        self._dock_client = self.create_client(StartStop, self.get_parameter('start_stop_service').value)

    def _request_dock(self) -> None:
        try:
            self._dock_requester()
        except Exception as exc:                   # noqa: B902 - a failed request is reported by the dock timer
            self.get_logger().error(f'docking request failed: {exc!r}')

    def _request_dock_default(self) -> None:
        self._send_start_stop(str(self.get_parameter('dock_command').value), 'docking')

    def _send_start_stop(self, command: str, what: str) -> None:
        if self._dock_client is None or not self._dock_client.service_is_ready():
            self.get_logger().error(f'{what} request not sent: start_stop service not available')
            return
        request = self._start_stop_type.Request(command=command)
        self.get_logger().info(f'requesting {what}: start_stop "{command}"')

        def done(fut):
            try:
                resp = fut.result()
            except Exception as exc:               # noqa: B902
                self.get_logger().error(f'{what} request failed: {exc!r}')
                return
            level = self.get_logger().info if resp.accepted else self.get_logger().error
            level(f'{what} request answered: accepted={resp.accepted} ({resp.message})')
        self._dock_client.call_async(request).add_done_callback(done)

    def _start_dock_timer(self, kind=None) -> None:
        self._stop_dock_timer()
        name = 'dock_retry_period_s' if kind == 'retry' else 'dock_request_timeout_s'
        timeout_s = float(self.get_parameter(name).value)
        self._dock_timer = self.create_timer(timeout_s, self._on_dock_timeout)

    def _stop_dock_timer(self) -> None:
        if self._dock_timer is not None:
            self.destroy_timer(self._dock_timer)
            self._dock_timer = None

    def _on_dock_timeout(self) -> None:
        self._stop_dock_timer()
        self._apply(self._machine.on_dock_timeout())

    # ---------------------------------------------------------------- escape
    def _send_escape(self) -> None:
        timeout_s = float(self.get_parameter('escape_timeout_s').value)
        self._escape_seq += 1
        self._stop_escape_timer()
        # 001-R09: the escape_timeout_s clock starts now, also while waiting for the server to be discovered.
        self._escape_timer = self.create_timer(timeout_s, self._on_escape_timeout)
        wait_s = float(self.get_parameter('escape_server_wait_s').value)
        if not self._escape_client.server_is_ready():
            self.get_logger().warning(f'escape server not discovered yet: waiting up to {wait_s:.1f} s')
        self._pending_escape_deadline = time.monotonic() + wait_s
        self._try_send_escape()

    def _try_send_escape(self) -> None:
        """Sends the escape goal once the server is discovered; gives up after `escape_server_wait_s`.

        Called right away and then from the periodic tick, so the executor is never blocked.
        """
        if self._pending_escape_deadline is None:
            return
        if not self._escape_client.server_is_ready():
            if time.monotonic() < self._pending_escape_deadline:
                return
            self.get_logger().error('escape server not discovered within escape_server_wait_s: '
                                    'treating as a failed escape')
            self._pending_escape_deadline = None
            self._stop_escape_timer()
            self._apply(self._machine.on_escape_result(success=False))
            return
        self._pending_escape_deadline = None
        seq = self._escape_seq
        timeout_s = float(self.get_parameter('escape_timeout_s').value)
        goal = Escape.Goal(event=self._last_stuck or StuckEvent(), timeout_s=timeout_s)
        self.get_logger().info(f'sending escape goal (timeout {timeout_s:.1f} s)')
        self._escape_client.send_goal_async(goal).add_done_callback(
            lambda fut, s=seq: self._on_escape_accepted(fut, s))

    def _on_escape_accepted(self, future, seq: int) -> None:
        handle = future.result()
        if seq != self._escape_seq:                    # cancelled before being accepted
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().error('escape goal rejected')
            self._stop_escape_timer()
            self._apply(self._machine.on_escape_result(success=False))
            return
        self._escape_handle = handle
        handle.get_result_async().add_done_callback(lambda fut, s=seq: self._on_escape_result(fut, s))

    def _on_escape_result(self, future, seq: int) -> None:
        if seq != self._escape_seq:
            self.get_logger().debug('stale escape result dropped')
            return
        wrapped = future.result()
        ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.success
        self.get_logger().info(f'escape finished (status {wrapped.status}, success {ok}, '
                               f'strategy {wrapped.result.strategy!r}, {wrapped.result.duration_s:.2f} s)')
        self._stop_escape_timer()
        self._escape_handle = None
        self._apply(self._machine.on_escape_result(success=ok))

    def _on_escape_timeout(self) -> None:
        self.get_logger().error('escape exceeded escape_timeout_s')
        self._stop_escape_timer()
        self._apply(self._machine.on_escape_timeout())

    def _stop_escape_timer(self) -> None:
        self._pending_escape_deadline = None     # an escape that ended (or timed out) must not be sent late
        if self._escape_timer is not None:
            self.destroy_timer(self._escape_timer)
            self._escape_timer = None

    # ---------------------------------------------------------------- periodic outputs
    def _tick(self) -> None:
        m = self._machine
        msg = Submode(mode=m.mode, submode=m.submode, reason=m.reason)
        msg.stamp = self.get_clock().now().to_msg()
        self._pub_submode.publish(msg)
        self._pub_lock.publish(Bool(data=self._machine.locked))       # republished: twist_mux may start later
        self._try_send_cover_room()
        self._try_send_explore()
        self._try_send_escape()
        self._dock_goals.tick()

    def _publish_telemetry(self) -> None:
        snap = self._machine.snapshot()
        snap.update(self._watchdog.snapshot(), nav_cancels=self._nav_cancels)
        snap.update(self._dock_goals.snapshot())
        snap.update({f'explore_{k}': v for k, v in self._explore_watchdog.snapshot().items()})
        status = DiagnosticStatus(
            name=self.get_name(), hardware_id='vacuum',
            level=DiagnosticStatus.ERROR if snap['locked'] else DiagnosticStatus.OK,
            message=snap['submode'],
            values=[KeyValue(key=k, value=str(v)) for k, v in snap.items()])
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self._pub_telemetry.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SupervisorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        try:
            node.destroy_node()
        except RCLError:                         # the context was already invalidated by SIGINT
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
