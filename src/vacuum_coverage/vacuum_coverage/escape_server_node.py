"""Real `escape_server` LifecycleNode (spec 005-R08 to R14, R26, R27): thin glue over `EscapeSession` and
`EscapeScript`. Action /myRobot/escape; an actuator that publishes ONLY on /myRobot/mux/escape (Art. VI).

The decisions are in the pure classes. This node reads the odometry (`odom_topic`) and the laser (`scan_topic`),
turns them into the pose and the front and rear clearances, and publishes the command at `publish_rate_hz`.

Stop behaviour (005-R12, D-22): when a goal ends (success, failure, timeout, cancel, deactivation, shutdown) the
node publishes ONE zero Twist on mux/escape and then stays silent; twist_mux releases the input at its 0.5 s
timeout. The zero Twist (priority 80) only brakes: it never moves the robot.

Goal status: success and failure are both `succeed()` with `result.success` set (as the supervisor reads it);
a cancel request ends in `canceled()`; deactivation, shutdown and a rejected-late goal in `abort()`.

Learned policy (spec 008-R14 to R17): with `outcome: auto` and `strategy: policy` and valid weights, the policy replaces
the primary phase (`PolicyEscapeSession`) and the deterministic fallback sweep runs after it or on any policy error;
the result `strategy` is "rl" when the policy phase ran, else "scripted". The weights (`policy_path`) load or reload
ONLY while the last message on `mode_topic` is CHARGED and no goal is running (`PolicyHolder`, Art. VII.3). With
`strategy: scripted` (default) no weights file is read and no mode subscription exists: behaviour of spec 005.
"""
import math
import signal
import threading
import time
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
# RCLError is not re-exported by a public rclpy module on Jazzy; this path works on Jazzy and Lyrical.
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vacuum_interfaces.action import Escape

from vacuum_coverage.core.escape_policy import ACTIONS
from vacuum_coverage.core.escape_script import Command, EscapeConfig
from vacuum_coverage.core.escape_session import OUTCOMES, EscapeSession, Final, OutcomeStub
from vacuum_coverage.core.policy_loader import PolicyHolder
from vacuum_coverage.core.policy_session import PolicyEscapeSession
from vacuum_coverage.core.scan_utils import sector_min
from vacuum_coverage.core.sensor_cache import ScanCache, quaternion_to_yaw, scan_geometry_or_default
from vacuum_coverage.node_support import (
    QOS_DEFAULT, QOS_IA368II, QOS_SCAN, build_diagnostics, guarded_change_state)

ODOM_MAX_AGE_S = 1.0       # odometry older than this is "lost": the escape fails instead of driving blind
DEACTIVATE_WAIT_S = 1.0     # deactivation waits this long for a running goal to brake and end
ODOM_GRACE_S = 1.0         # a goal waits this long for the first odometry before failing without moving
SCAN_MAX_AGE_S = 1.0       # a laser older than this gives no clearance (None = not clear)
# Not scaled by sim_slowdown: they are constants, not contract parameters (Art. I). Odometry and laser arrive every
# 0.52 s wall at a real time factor of 0.19, so 1.0 s still holds; below about 0.1 they would need parameters.

CONFIG_PARAMS = ('reverse_m', 'rear_clearance_m', 'turn_deg_base', 'turn_deg_step', 'front_clearance_m',
                 'max_attempts', 'fallback_forward_m', 'reverse_speed_m_s', 'turn_speed_rad_s',
                 'primary_budget_s', 'fallback_budget_s', 'default_timeout_s', 'front_stop_m',
                 'angle_tolerance_rad', 'distance_tolerance_m', 'range_cap_m', 'max_linear_speed_m_s',
                 'max_angular_speed_rad_s')
DEFAULTS = {f: getattr(EscapeConfig, f) for f in CONFIG_PARAMS}
STRATEGIES = ('scripted', 'policy')


class EscapeServerNode(LifecycleNode):
    def __init__(self, node_name: str = 'escape_server', **kwargs):
        super().__init__(node_name, **kwargs)
        self.declare_parameter('outcome', 'auto')
        for name, default in (('reverse_s', 1.0), ('turn_s', 1.0), ('reverse_linear_x', -0.1),
                              ('turn_angular_z', 0.8), ('publish_rate_hz', 10.0), ('telemetry_rate_hz', 1.0),
                              ('front_sector_half_width_rad', 0.35), ('rear_sector_half_width_rad', 0.35)):
            self.declare_parameter(name, default)
        for name in CONFIG_PARAMS:
            self.declare_parameter(name, DEFAULTS[name])
        self.declare_parameter('odom_topic', '/myrobot/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('strategy', 'scripted')
        self.declare_parameter('policy_path', '')
        self.declare_parameter('policy_check_period_s', 10.0)
        self.declare_parameter('policy_range_cap_m', 2.0)
        self.declare_parameter('mode_topic', '/myRobot/behaviour/mode')
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._lock = threading.Lock()
        self._active = False
        self._generation = 0      # bumped on every activate/deactivate: goals of an old generation abort
        self._busy = False        # a goal is accepted and not yet finished
        self._goals = 0
        self._running = 0
        self._counters = {'succeeded': 0, 'failed': 0, 'cancelled': 0, 'aborted': 0, 'rejected': 0}
        self._last_result = 'none'
        self._last_reason = ''
        self._phase = 'idle'
        self._odom = None         # (t, pose)
        self._scan = ScanCache()
        self._timer = None
        self._stopping = False
        self._braked = True
        self._holder = PolicyHolder('', logger=self._log)
        self._policy_goals = 0
        self._policy_fallbacks = 0
        self._last_strategy = 'none'
        self._policy_timer = None
        self._last_ranges = None

    # ---- lifecycle ----
    def _LifecycleNodeMixin__on_change_state(self, request, response):  # noqa: N802 - overrides the rclpy callback
        return guarded_change_state(self, super()._LifecycleNodeMixin__on_change_state, request, response)

    def begin_shutdown(self) -> None:
        self._stopping = True

    def goals_running(self) -> int:
        return self._running

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, level: str, message: str) -> None:
        # one call site per severity: rclpy refuses a severity change between calls from the same line
        logger = self.get_logger()
        if level == 'WARN':
            logger.warning(message)
        elif level == 'ERROR':
            logger.error(message)
        else:
            logger.info(message)

    def _config(self) -> EscapeConfig:
        values = {name: self.get_parameter(name).value for name in CONFIG_PARAMS}
        values['max_attempts'] = int(values['max_attempts'])
        return EscapeConfig(**values)

    def _on_set_parameters(self, params) -> SetParametersResult:
        """Refuses a runtime change that would make the configuration invalid (005-R11 c): without this the error
        would surface inside the goal callback and the goal would end "Goal state not set, assuming aborted".
        Change several budgets together with set_parameters_atomically."""
        values = {name: self.get_parameter(name).value for name in CONFIG_PARAMS}
        for param in params:
            if param.name in values:
                values[param.name] = param.value
        try:
            values['max_attempts'] = int(values['max_attempts'])
            problems = EscapeConfig(**values).validate()
        except (TypeError, ValueError) as exc:
            problems = [str(exc)]
        if problems:
            reason = '; '.join(problems)
            self.get_logger().error(f'parameter change refused: {reason}')
            return SetParametersResult(successful=False, reason=reason)
        return SetParametersResult(successful=True)

    def _stub(self) -> OutcomeStub:
        p = self.get_parameter
        return OutcomeStub(p('reverse_s').value, p('turn_s').value, p('reverse_linear_x').value,
                           p('turn_angular_z').value)

    def _new_session(self) -> EscapeSession:
        return EscapeSession(self._config(), self.get_parameter('outcome').value, self._stub(), logger=self._log)

    def _goal_session(self) -> EscapeSession:
        """The session of one goal: the policy phase when strategy is `policy`, outcome `auto` and valid weights are
        loaded (008-R14), else the scripted escape, with one WARN when the policy was wanted (008-R15). The policy
        object is read once here: a reload never changes the weights under a running goal (`_busy` blocks it)."""
        if self.get_parameter('outcome').value != 'auto' or self.get_parameter('strategy').value != 'policy':
            return self._new_session()
        with self._lock:
            policy = self._holder.policy
        if policy is None:
            self.get_logger().warning(
                f'strategy is policy but no valid weights are loaded (mode {self._holder.mode}, '
                f'{self._holder.last_reason or "none loaded"}): running the scripted escape')
            return self._new_session()
        return PolicyEscapeSession(self._config(), policy, self._stub(), logger=self._log)

    def on_configure(self, state) -> TransitionCallbackReturn:
        try:
            self._new_session()       # validates `outcome` and the speeds against the limits (005-R11 c)
        except ValueError as exc:
            self.get_logger().error(f'invalid configuration: {exc}')
            return TransitionCallbackReturn.FAILURE
        if self.get_parameter('publish_rate_hz').value <= 0.0:
            self.get_logger().error('publish_rate_hz must be > 0')
            return TransitionCallbackReturn.FAILURE
        strategy = self.get_parameter('strategy').value
        if strategy not in STRATEGIES:
            self.get_logger().error(f'strategy must be one of {STRATEGIES}, got {strategy!r}')
            return TransitionCallbackReturn.FAILURE
        if strategy == 'policy':
            cfg = self._config()
            top = (max(abs(v) for v, _ in ACTIONS), max(abs(w) for _, w in ACTIONS))
            if top[0] > cfg.max_linear_speed_m_s or top[1] > cfg.max_angular_speed_rad_s \
                    or self.get_parameter('policy_check_period_s').value <= 0.0:
                self.get_logger().error(f'policy action table ({top[0]} m/s, {top[1]} rad/s) exceeds the limits '
                                        f'({cfg.max_linear_speed_m_s}, {cfg.max_angular_speed_rad_s}), or '
                                        'policy_check_period_s <= 0')
                return TransitionCallbackReturn.FAILURE
        self._pub = self.create_lifecycle_publisher(Twist, '/myRobot/mux/escape', QOS_IA368II)
        self._pub_telemetry = self.create_lifecycle_publisher(
            DiagnosticArray, '/myRobot/telemetry/escape_server', QOS_DEFAULT)
        sensors = MutuallyExclusiveCallbackGroup()
        p = self.get_parameter
        self._subs = [
            self.create_subscription(Odometry, p('odom_topic').value, self._on_odom, QOS_DEFAULT,
                                     callback_group=sensors),
            self.create_subscription(LaserScan, p('scan_topic').value, self._on_scan, QOS_SCAN,
                                     callback_group=sensors)]
        self._holder = PolicyHolder(
            p('policy_path').value if strategy == 'policy' else '', p('policy_check_period_s').value,
            p('policy_range_cap_m').value, logger=self._log)
        if strategy == 'policy' and self._holder.path:
            self._policy_group = MutuallyExclusiveCallbackGroup()      # mode callback and check timer never overlap
            self._subs.append(self.create_subscription(
                String, p('mode_topic').value, self._on_mode, QOS_IA368II, callback_group=self._policy_group))
        self._server = ActionServer(
            self, Escape, '/myRobot/escape', execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=self._on_cancel,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'configured: outcome={p("outcome").value}, strategy={strategy}, odom {p("odom_topic").value}, '
                               f'scan {p("scan_topic").value}')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._generation += 1
        self._active = True
        self._timer = self.create_timer(1.0 / self.get_parameter('telemetry_rate_hz').value, self._telemetry)
        if self._holder.path:
            self._policy_timer = self.create_timer(
                min(self._holder.check_period_s, 1.0), self._poll_policy, callback_group=self._policy_group)
        self.get_logger().info('active')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._active = False          # a running goal sees this, publishes its zero Twist and aborts
        self._generation += 1
        # the brake must go out BEFORE the lifecycle publisher is disabled: wait for the goal loop to end
        deadline = time.monotonic() + DEACTIVATE_WAIT_S
        while self._running and time.monotonic() < deadline:
            time.sleep(0.01)
        if self._running:
            self.get_logger().error('a goal is still running at deactivation: its brake may be dropped')
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._policy_timer is not None:
            self.destroy_timer(self._policy_timer)
            self._policy_timer = None
        super().on_deactivate(state)
        self.get_logger().info('inactive')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        self._server.destroy()
        for sub in self._subs:
            self.destroy_subscription(sub)
        self._subs = []
        self.destroy_publisher(self._pub)
        self.destroy_publisher(self._pub_telemetry)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state) -> TransitionCallbackReturn:
        self._active = False
        return TransitionCallbackReturn.SUCCESS

    # ---- inputs ----
    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        with self._lock:
            self._odom = (self._now_s(), pose)

    def _on_mode(self, msg: String) -> None:
        self._holder.on_mode(msg.data)
        self._poll_policy()          # a change to CHARGED loads at once; the timer covers the later periods

    def _poll_policy(self) -> None:
        """Load or reload the weights (008-R16): only in CHARGED with no goal running, re-checked under the lock."""
        if self._active:
            self._holder.poll(self._now_s(), lambda: self._busy, self._lock)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._scan.store(self._now_s(), msg.ranges, msg.angle_min, msg.angle_increment)

    def _sense(self, t: float):
        """(pose or None, front, rear) from the latest odometry and laser, each None when missing or stale."""
        p = self.get_parameter
        with self._lock:
            odom = self._odom
            scan_age = self._scan.age(t)
            ranges, geometry = self._scan.ranges(), self._scan.geometry()
        pose = odom[1] if odom is not None and t - odom[0] <= ODOM_MAX_AGE_S else None
        front = rear = None
        self._last_ranges = None          # the live scan for the policy observation: None when missing or stale
        if geometry is not None and scan_age <= SCAN_MAX_AGE_S:
            self._last_ranges = ranges
            front = sector_min(ranges, geometry[0], geometry[1], 0.0, p('front_sector_half_width_rad').value)
            rear = sector_min(ranges, geometry[0], geometry[1], math.pi, p('rear_sector_half_width_rad').value)
        return pose, front, rear

    # ---- action ----
    def _on_goal(self, goal) -> GoalResponse:
        with self._lock:
            reason = None
            if not self._active:
                reason = 'node not active'
            elif self._busy:
                reason = 'another goal is active'
            if reason:
                self._counters['rejected'] += 1
            else:
                self._busy = True
        if reason:
            self.get_logger().warning(f'goal rejected: {reason}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        self.get_logger().info('cancel requested')
        return CancelResponse.ACCEPT

    @staticmethod
    def _twist(command: Command) -> Twist:
        msg = Twist()
        msg.linear.x = float(command.linear)
        msg.angular.z = float(command.angular)
        return msg

    def _brake(self) -> None:
        """One zero Twist, only when a non-zero command may still be on the input, then silence."""
        if self._braked:
            return
        self._braked = True
        try:
            self._pub.publish(Twist())
        except Exception as exc:  # noqa: BLE001 - never let the brake raise out of a cleanup path
            if self.context.ok():
                self.get_logger().error(f'brake failed: {type(exc).__name__}: {exc}')

    def _execute(self, goal_handle):
        with self._lock:
            self._goals += 1
            self._running += 1
        generation = self._generation
        goal = goal_handle.request
        period = 1.0 / self.get_parameter('publish_rate_hz').value
        start = self._now_s()
        result = Escape.Result(success=False, duration_s=0.0, strategy='scripted')
        session = None
        moved = False
        self._braked = True          # nothing commanded yet: no brake owed
        try:
            session = self._goal_session()
            pose, _, _ = self._sense(start)
            grace_end = start + ODOM_GRACE_S
            while pose is None and self._now_s() < grace_end and self.context.ok() and self._active \
                    and not goal_handle.is_cancel_requested:
                time.sleep(0.02)           # the first odometry may still be on its way (discovery)
                pose, _, _ = self._sense(self._now_s())
            geometry = scan_geometry_or_default(self._scan.geometry(), len(goal.event.scan_ranges))
            session.start(start, list(goal.event.scan_ranges), pose, geometry[0], geometry[1],
                          float(goal.timeout_s))
            self._phase = 'escaping'
            self.get_logger().info(f'Escape goal accepted (cause={goal.event.cause}, outcome={session.outcome}, '
                                   f'timeout {session.timeout_s:.1f} s)')
            while True:
                t = self._now_s()
                result.duration_s = float(t - start)
                if goal_handle.is_cancel_requested:
                    self._brake()
                    goal_handle.canceled()
                    return self._ended(result, 'cancelled', 'goal cancelled')
                if self._stopping or not self.context.ok() or not self._active or generation != self._generation:
                    self._brake()
                    goal_handle.abort()
                    return self._ended(result, 'aborted', 'node deactivated or shutting down')
                pose, front, rear = self._sense(t)
                out = session.step(t, pose, front, rear, self._last_ranges)
                result.strategy = session.strategy
                if isinstance(out, Final):
                    self._brake()
                    result.success = out.success
                    goal_handle.succeed()
                    return self._ended(result, 'success' if out.success else 'failure', out.reason)
                self._braked = False
                self._pub.publish(self._twist(out))
                goal_handle.publish_feedback(Escape.Feedback(elapsed_s=float(t - start)))
                time.sleep(period)
        except RCLError:
            if self.context.ok():
                raise
            # SIGINT/shutdown invalidated the context while the goal was publishing: not an error, just the
            # end of the process. Nothing can be published or logged any more.
            self._last_result = 'aborted'
            return result
        finally:
            self._note_strategy(session)
            self._brake()            # whatever ended the loop (any exception included), motion is never left on
            with self._lock:
                self._running -= 1
                self._busy = False
            self._phase = 'idle'

    def _note_strategy(self, session) -> None:
        if session is None:
            return
        with self._lock:
            self._last_strategy = session.strategy
            if isinstance(session, PolicyEscapeSession):
                self._policy_goals += session.strategy == 'rl'
                self._policy_fallbacks += session.fell_back

    def _ended(self, result, kind: str, reason: str):
        key = {'success': 'succeeded', 'failure': 'failed', 'cancelled': 'cancelled', 'aborted': 'aborted'}[kind]
        with self._lock:
            self._counters[key] += 1
        self._last_result, self._last_reason = kind, reason
        self.get_logger().info(f'Escape finished: {kind} ({reason}) in {result.duration_s:.2f} s')
        return result

    def _telemetry(self) -> None:
        with self._lock:
            values = {'goals': self._goals, 'running': self._running,
                      'outcome': self.get_parameter('outcome').value, 'last_result': self._last_result,
                      'last_reason': self._last_reason, **self._counters,
                      'strategy': self.get_parameter('strategy').value, 'last_strategy': self._last_strategy,
                      'policy_loaded': str(self._holder.loaded).lower(), 'policy_sha': self._holder.sha[:12],
                      'policy_loads': self._holder.loads, 'policy_rejects': self._holder.rejects,
                      'policy_reason': self._holder.last_reason, 'policy_goals': self._policy_goals,
                      'policy_fallbacks': self._policy_fallbacks}
        self._pub_telemetry.publish(build_diagnostics(self, self._phase, values))


def main(args=None) -> None:
    # rclpy's own SIGINT handler invalidates the context at once, while a goal may still be publishing. The signals
    # are handled here instead (same recipe as the stub): flag the goal to stop (context still valid, one zero
    # Twist), wait for it, then shut everything down in order.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = EscapeServerNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    try:
        while not stop.is_set() and rclpy.ok():
            try:
                executor.spin_once(timeout_sec=0.1)
            except ExternalShutdownException:
                raise
            except Exception as exc:  # noqa: BLE001 - one bad callback must not end the process
                if not rclpy.ok():
                    break
                node.get_logger().error(f'callback raised {type(exc).__name__}: {exc}; spinning on')
        node.begin_shutdown()
        deadline = time.monotonic() + 3.0
        while node.goals_running() and time.monotonic() < deadline:
            time.sleep(0.05)
    except ExternalShutdownException:
        pass
    finally:
        executor.shutdown()
        try:
            node.destroy_node()
        except RCLError:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
