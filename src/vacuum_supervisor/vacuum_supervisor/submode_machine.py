"""Submode state machine of the supervisor (D-01). Pure Python, no ROS (spec 001, plan).

Inputs: orchestrator mode, StuckEvent, escape action result, cover_room result, dock timer expiry.
Outputs: list of `Effect` that the ROS node executes (cancel actions, send goals, lock, notification, docking
request, dock timer).

Logs and telemetry (D-20): the caller injects a `logger` (anything with debug/info/warning/error taking one
string, such as `logging.Logger` or an rclpy logger) and reads `snapshot()` for periodic metrics.
"""
import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional

from vacuum_supervisor.dock_rows import DockRows, dock_error_name  # noqa: F401 (re-exported)
from vacuum_supervisor.resume_rule import ResumeAfterBatteryDock

NONE = 'NONE'
EXPLORING = 'EXPLORING'
COVERING = 'COVERING'
ESCAPING = 'ESCAPING'
ESCAPE_FAILED = 'ESCAPE_FAILED'
DOCKING = 'DOCKING'      # spec 012: both directions (DockRobot and UndockRobot goals)

DOCK_FAILURE_EVERY = 3         # DOCK_REQUEST_FAILED after 3 unanswered requests, again after every 3 more (owner)
DOCK_FIRST_ATTEMPTS = 3        # waits after attempts 1..3: dock_request_timeout_s; after that: dock_retry_period_s
ACTIVE_MODES = ('CLEANING', 'AUTODOCKING')
DOCK_MODES = ('AUTODOCKING', 'CHARGING', 'CHARGED')
BATTERY_REARM_MARGIN = 0.05    # hysteresis of battery_dock_threshold: re-armed above threshold + 5 % (or after docking)


def battery_fraction(raw: Any) -> Optional[float]:
    """`sensor_msgs/BatteryState.percentage` as a fraction 0..1, or None for a value that cannot be one.

    The pinned IA368II (`myrobot_server`, `behaviour_server`) publishes and compares a 0..1 fraction, although the
    ROS message documentation says 0..100 in some distros. Both are accepted: a value above 1.0 is taken as a
    percentage. Consequence: a reading of exactly 1.0 is 100 % (never 1 %), and 1.0 < x <= 100 is x / 100.
    """
    try:
        value = float(raw)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value) or value < 0.0 or value > 100.0:
        return None
    return value / 100.0 if value > 1.0 else value


@dataclass(frozen=True)
class Effect:
    kind: str            # cancel_actions | send_cover_room | send_explore | send_escape | lock_stop | notify
                         # | request_dock | start_dock_timer | cancel_dock_timer
    value: Any = None    # lock_stop: bool; notify: (severity, code[, text]); send_dock: navigate_to_staging_pose


class SubmodeMachine:
    def __init__(self, logger: Optional[Any] = None, dock_after_coverage: bool = True,
                 explore_on_start: bool = False, battery_dock_threshold: float = 0.5,
                 clock: Optional[Callable[[], float]] = None, dock_goal_enabled: bool = False,
                 start_docked: bool = False, dock_max_attempts: int = 2, dock_retry_delay_s: float = 3.0,
                 undock_max_attempts: int = 2, undock_retry_delay_s: float = 3.0,
                 exit_pocket: bool = False, undock_retry_backoff: float = 1.0,
                 resume_after_battery_dock: bool = False, dock_redock_cooldown_s: float = 60.0,
                 dock_max_episodes: int = 3):
        # explore_on_start enables the EXPLORING rows of spec 003-R14. Default false: spec 001 holds unchanged.
        self.explore_on_start = explore_on_start
        self.explored = False           # latched /myRobot/map/explored; only recorded
        self.exploration_done = False   # set when an Explore goal ends; stops a loop on failure (003-R14)
        # dock_after_coverage enables the rows of spec 005-R30 and the dock-when-idle rule (project owner,
        # 2026-11-29): an idle robot off the charger still drains the battery, so when no goal runs and the
        # mode is CLEANING without stop lock, the robot asks for AUTODOCKING (once per idle episode). Idle
        # episodes: cover_room result (any), escape ended and robot movable again (reset of the lock).
        # An Explore result is followed by cover_room, whose result docks.
        self.dock_after_coverage = dock_after_coverage
        # battery_dock_threshold (fraction 0..1, 0 disables): the IA368II BATTERY_LOW (0.25) is hard-coded and read-only,
        # so the supervisor asks for docking itself when the battery is at or below it in CLEANING (owner decision).
        threshold = float(battery_dock_threshold)
        if not 0.0 <= threshold <= 1.0:                      # also rejects NaN
            raise ValueError(f'battery_dock_threshold must be a fraction 0..1, got {battery_dock_threshold!r}')
        self.battery_dock_threshold = threshold
        self.battery: Optional[float] = None
        self._battery_armed = True      # one request per episode; see on_battery
        self._battery_seen_docking = False
        self.coverage_blocked = False   # true after the cover_room result until the mode leaves CLEANING
        self._dock_timer_active = False
        self._dock_attempts = 0         # requests sent in the current episode, not yet answered by AUTODOCKING
        self._dock_episode = 0          # id of the dock-request episode, for the log
        self._dock_started = 0.0
        self._dock_by_battery = False
        self._clock = clock if clock is not None else time.monotonic
        # Spec 012 rows (DOCKING submode, undock first); with dock_goal_enabled false every row is as before (012-R57).
        self._dock = DockRows(self, dock_goal_enabled, start_docked, dock_max_attempts, dock_retry_delay_s,
                              undock_max_attempts, undock_retry_delay_s, exit_pocket, undock_retry_backoff,
                              dock_redock_cooldown_s, dock_max_episodes)
        self._log = logger if logger is not None else logging.getLogger(__name__)
        self._resume = ResumeAfterBatteryDock(resume_after_battery_dock, lambda text: self._log.info(text))
        self.submode = NONE
        self.mode = ''
        self.reason = 'initial'
        self.resume_submode = NONE   # where to return after the escape
        self.locked = False          # stop lock; independent of the submode, released only by reset()
        self._metrics = {
            'transitions': 0, 'stuck_events': 0, 'escapes_succeeded': 0,
            'escapes_failed': 0, 'escape_timeouts': 0, 'resets': 0,
            'coverage_results': 0, 'explore_results': 0, 'dock_requests': 0, 'dock_request_failures': 0, 'dock_resends': 0,
            'battery_dock_requests': 0, 'dock_request_successes': 0,
        }

    @property
    def dock_goal_enabled(self) -> bool:
        return self._dock.enabled

    @property
    def docked(self) -> bool:
        return self._dock.docked

    def now(self) -> float:
        return self._clock()

    def snapshot(self) -> Dict[str, Any]:
        """Current state plus counters, for the periodic telemetry."""
        return {'mode': self.mode, 'submode': self.submode, 'reason': self.reason,
                'locked': self.locked, 'coverage_blocked': self.coverage_blocked,
                'explored': self.explored, 'exploration_done': self.exploration_done,
                'battery': -1.0 if self.battery is None else round(self.battery, 4),
                'battery_dock_threshold': self.battery_dock_threshold, **self._dock.snapshot(), **self._metrics}

    def on_mode(self, mode: str) -> List[Effect]:
        self.mode = mode
        self._battery_mode(mode)
        ok = self._dock_request_ok() if mode == 'AUTODOCKING' else []
        pre = self._leave_cleaning(mode) if mode != 'CLEANING' else []     # 005-R30: clears coverage_blocked
        resume = [Effect('request_resume') for _ in self._resume.on_mode(mode, self.locked)]     # 005-R40
        return pre + ok + resume + self._on_mode(mode)

    def _on_mode(self, mode: str) -> List[Effect]:
        if self._dock.enabled:
            handled = self._dock.on_mode(mode)
            if handled is not None:
                return handled
        if self.submode == ESCAPING:
            # 001-R21: the escape keeps running, but what comes after it depends on the new mode.
            if mode == 'CLEANING' and self.resume_submode == EXPLORING:
                pass          # the mode is republished every 0.2 s: it is not a change (003-R14)
            else:
                self.resume_submode = COVERING if mode == 'CLEANING' else NONE
        if mode not in ACTIVE_MODES:
            if self.submode == NONE:
                return []
            # 001-R05: outside CLEANING/AUTODOCKING the submode is NONE (cancels whatever is ongoing).
            # 001-R22: the lock is not touched here; only the user's reset releases it.
            self._go(NONE, f'mode {mode or "<empty>"}')
            self.resume_submode = NONE
            return [Effect('cancel_actions')]
        if mode == 'AUTODOCKING' and self.submode in (COVERING, EXPLORING):
            self._go(NONE, 'mode AUTODOCKING')                # 001-R21: docking must not compete with coverage
            self.resume_submode = NONE
            return [Effect('cancel_actions')]
        if mode == 'CLEANING' and self.submode == NONE:
            if self.locked:                                   # 001-R22
                self._log.debug('CLEANING ignored: stop lock is on, waiting for reset')
                return []
            if self.coverage_blocked:                         # 005-R30: coverage already ended, docking asked
                self._log.debug('CLEANING ignored: coverage ended, waiting for the docking request')
                return []
            return self.cleaning_row_effects()
        return []

    def cleaning_row_effects(self) -> List[Effect]:
        """The CLEANING rows 001-R06 and 003-R14 (submode NONE, mode CLEANING): explore or cover. Also used after the
        undock result (012-R58), when the lock and the coverage_blocked flag are checked again."""
        if self.locked or self.coverage_blocked or self.mode != 'CLEANING' or self.submode != NONE:
            return []
        undock = self._undock_instead('mode CLEANING')
        if undock is not None:
            return undock
        self._dock.on_cleaning_started()
        if self.explore_on_start and not self.explored and not self.exploration_done:
            self._go(EXPLORING, 'mode CLEANING, map not explored')     # 003-R14
            return [Effect('send_explore')]
        self._go(COVERING, 'mode CLEANING')               # 001-R06
        return [Effect('send_cover_room')]

    def _undock_instead(self, why: str) -> Optional[List[Effect]]:
        """012-R58, D-43: the guard of every entry into coverage or exploration. None when the robot is not docked;
        else the submode leaves what it was and the effects are those of the undock row (none after UNDOCK_FAILED)."""
        if not (self._dock.enabled and self._dock.docked):
            return None
        if self.submode != NONE:
            self._go(NONE, f'{why}: robot docked, no coverage from the dock')
        self.resume_submode = NONE
        return self._dock.maybe_undock() or []

    def on_explored(self, explored: bool) -> List[Effect]:
        """Latched `/myRobot/map/explored`. Recorded only: the Explore result decides the transition."""
        if explored != self.explored:
            self._log.info(f'explored = {explored}')
        self.explored = explored
        return []

    def on_explore_result(self, success: bool) -> List[Effect]:
        """The `explore` goal ended on its own, or was declared lost by the watchdog (003-R14)."""
        if self.submode != EXPLORING or self.mode != 'CLEANING':   # late result after a cancellation
            self._log.debug(f'explore result ignored (submode {self.submode}, mode {self.mode or "<empty>"})')
            return []
        self._metrics['explore_results'] += 1
        self.exploration_done = True
        undock = self._undock_instead('explore ended')
        if undock is not None:
            return undock
        self._go(COVERING, 'explore succeeded' if success else 'explore failed, covering with the partial map')
        return [Effect('send_cover_room')]

    def on_cover_result(self, success: bool) -> List[Effect]:
        """The `cover_room` goal ended on its own, successfully or not (005-R30)."""
        if not self.dock_after_coverage:
            self._log.debug('cover_room result ignored (dock_after_coverage is off)')
            return []
        if self.submode != COVERING or self.mode != 'CLEANING':   # late result after a cancellation
            self._log.debug(f'cover_room result ignored (submode {self.submode}, mode {self.mode or "<empty>"})')
            return []
        self._metrics['coverage_results'] += 1
        notify = (Effect('notify', ('INFO', 'COVERAGE_DONE')) if success
                  else Effect('notify', ('WARN', 'COVERAGE_FAILED')))
        self._go(NONE, 'cover_room succeeded' if success else 'cover_room failed')
        self.resume_submode = NONE
        return [notify] + self._dock_when_idle('cover_room ' + ('succeeded' if success else 'failed'))

    def _battery_mode(self, mode: str) -> None:
        """Hysteresis: after a battery request the rule is re-armed when the mode went through AUTODOCKING, CHARGING
        or CHARGED and left them (the docking cycle is over), or when the battery rose above threshold + margin."""
        if self._battery_armed:
            return
        if mode in DOCK_MODES:
            self._battery_seen_docking = True
        elif self._battery_seen_docking:
            self._rearm_battery(f'mode {mode or "<empty>"} after docking')

    def _rearm_battery(self, why: str) -> None:
        self._battery_armed = True
        self._battery_seen_docking = False
        self._log.info(f'battery dock rule re-armed ({why})')

    def on_battery(self, raw: Any) -> List[Effect]:
        """`/myRobot/battery_state` percentage (fraction 0..1 or percent, see `battery_fraction`).

        At or below `battery_dock_threshold` in CLEANING, with no stop lock and no escape running, the supervisor
        cancels what runs and requests docking through the dock-when-idle path (same `request_dock`, dock timer
        and bounded resend; `coverage_blocked` is its one-request-per-episode flag, so the two rules never both
        request). One request per episode: re-armed by `_battery_mode` or when the battery rises above
        threshold + BATTERY_REARM_MARGIN. Independent of `dock_after_coverage`.
        """
        fraction = battery_fraction(raw)
        if fraction is None:
            self._log.debug(f'battery value {raw!r} ignored')
            return []
        self.battery = fraction
        threshold = self.battery_dock_threshold
        if threshold <= 0.0:
            return []
        if not self._battery_armed:
            if fraction > threshold + BATTERY_REARM_MARGIN:
                self._rearm_battery(f'battery {fraction:.2f} above {threshold + BATTERY_REARM_MARGIN:.2f}')
            return []
        if fraction > threshold or self.mode != 'CLEANING' or self.locked:
            return []
        if self.submode in (ESCAPING, ESCAPE_FAILED):
            self._log.debug(f'battery {fraction:.2f} low: dock request deferred, submode {self.submode}')
            return []
        self._battery_armed = False
        self._battery_seen_docking = False
        if self.coverage_blocked:
            self._log.info(f'battery {fraction:.2f} <= {threshold:.2f}: docking already requested in this idle episode')
            return []
        effects: List[Effect] = []
        if self.submode != NONE:
            self._go(NONE, f'battery {fraction:.2f} <= {threshold:.2f}')
            self.resume_submode = NONE
            effects.append(Effect('cancel_actions'))
        self._metrics['battery_dock_requests'] += 1
        text = f'battery {fraction:.2f} at or below the dock threshold {threshold:.2f}: requesting AUTODOCKING'
        return effects + [Effect('notify', ('WARN', 'BATTERY_LOW_DOCK', text))] + self._begin_dock(text, True)

    def _dock_when_idle(self, why: str) -> List[Effect]:
        """Dock-when-idle rule: ask for docking once per idle episode; logs why it did or did not."""
        if not self.dock_after_coverage:
            self._log.info(f'not docking after {why}: dock_after_coverage is off')
            return []
        if self.locked:
            self._log.info(f'not docking after {why}: stop lock is on (001-R22)')
            return []
        if self.mode != 'CLEANING':
            self._log.info(f'not docking after {why}: mode is {self.mode or "<empty>"}, not CLEANING')
            return []
        if self.submode != NONE:
            self._log.info(f'not docking after {why}: a goal is running (submode {self.submode})')
            return []
        if self.coverage_blocked:
            self._log.info(f'not docking after {why}: docking already requested in this idle episode')
            return []
        return self._begin_dock(f'docking after {why}: robot idle in CLEANING', False)

    def _begin_dock(self, why: str, by_battery: bool) -> List[Effect]:
        """First request of a dock episode (shared by dock-when-idle and the battery rule)."""
        self.coverage_blocked = True
        self._dock_by_battery = by_battery
        if by_battery:
            self._resume.arm(why)
        self._dock_episode += 1
        self._dock_started = self._clock()
        self._dock_attempts = 1
        self._dock_timer_active = True
        self._metrics['dock_requests'] += 1
        self._log.info(f'dock request attempt 1 (episode {self._dock_episode}, {why}, elapsed 0.0 s)')
        return [Effect('request_dock'), Effect('start_dock_timer', 'first')]

    def _dock_request_ok(self) -> List[Effect]:
        """The mode became AUTODOCKING after our request: the request worked (attempt n, total elapsed)."""
        if not self.coverage_blocked or self._dock_attempts == 0:
            return []
        elapsed = self._clock() - self._dock_started
        n, episode = self._dock_attempts, self._dock_episode
        self._metrics['dock_request_successes'] += 1
        self._dock_attempts = 0
        text = (f'docking reached with attempt {n} (episode {episode}, {elapsed:.1f} s after the first request, '
                f'component behaviour_server)')
        self._log.info(f'dock request ok: {text}')
        return [Effect('notify', ('INFO', 'DOCK_REQUEST_OK', text))]

    def on_dock_timeout(self) -> List[Effect]:
        """The wait after a dock request elapsed and the mode is still CLEANING (005-R30, Art. VI.3).

        Retried indefinitely (owner): the wait is `dock_request_timeout_s` after attempts 1 to 3 and
        `dock_retry_period_s` after the later ones (the 'first' / 'retry' value of the start_dock_timer effect).
        After every 3 unanswered requests (3, 6, 9, ...) an ERROR DOCK_REQUEST_FAILED is published, so the failure
        stays visible while the retries go on. Retrying continues only while the conditions of the first request
        hold; otherwise the episode ends with an INFO log (not an error).
        """
        if not self._dock_timer_active or self.mode != 'CLEANING' or not self.coverage_blocked:
            self._log.debug('dock timeout ignored')
            return []
        self._dock_timer_active = False
        if self.locked or self.submode != NONE or not (self.dock_after_coverage or self._dock_by_battery):
            why = ('stop lock is on' if self.locked else
                   f'a goal is running (submode {self.submode})' if self.submode != NONE else
                   'dock_after_coverage is off')
            self._log.info(f'dock retry cancelled: {why} (episode {self._dock_episode}, '
                           f'{self._dock_attempts} requests)')
            self._dock_attempts = 0
            return []
        effects: List[Effect] = []
        unanswered = self._dock_attempts
        elapsed = self._clock() - self._dock_started
        if unanswered % DOCK_FAILURE_EVERY == 0:
            self._metrics['dock_request_failures'] += 1
            text = (f'docking not reached after {DOCK_FAILURE_EVERY} requests (dock_request_timeout_s each), '
                    f'still retrying ({unanswered} requests so far)') if unanswered == DOCK_FAILURE_EVERY else (
                    f'docking not reached after {unanswered} requests, still retrying '
                    f'(every {DOCK_FAILURE_EVERY} more requests this is repeated)')
            text += (f'; component behaviour_server, attempt {unanswered} ({unanswered} consecutive unanswered), '
                     f'elapsed {elapsed:.1f} s')
            self._log.error(f'dock request failed {unanswered} times (episode {self._dock_episode}, '
                            f'elapsed {elapsed:.1f} s): still retrying')
            effects.append(Effect('notify', ('ERROR', 'DOCK_REQUEST_FAILED', text)))
        self._dock_attempts += 1
        self._metrics['dock_requests'] += 1
        self._metrics['dock_resends'] += 1
        self._dock_timer_active = True
        self._log.warning(f'dock request attempt {self._dock_attempts} (episode {self._dock_episode}, resend, '
                          f'elapsed {elapsed:.1f} s)')
        kind = 'first' if self._dock_attempts <= DOCK_FIRST_ATTEMPTS else 'retry'
        return effects + [Effect('request_dock'), Effect('start_dock_timer', kind)]

    def _leave_cleaning(self, mode: str = '') -> List[Effect]:
        if not self.coverage_blocked and not self._dock_timer_active:
            return []
        if self._dock_attempts:
            self._log.info(f'dock retry cancelled: mode {mode or "<empty>"} (episode {self._dock_episode}, '
                           f'{self._dock_attempts} requests)')
        self.coverage_blocked = False
        self._dock_attempts = 0
        self._log.info(f'coverage_blocked cleared (mode {self.mode or "<empty>"})')
        if self._dock_timer_active:
            self._dock_timer_active = False
            return [Effect('cancel_dock_timer')]
        return []

    def on_dock_result(self, success: bool, code: int = 0, message: str = '') -> List[Effect]:
        """Result of the `DockRobot` goal (012-R53)."""
        return self._dock.on_result('dock', success, code, message) if self._dock.enabled else []

    def on_undock_result(self, success: bool, code: int = 0, message: str = '') -> List[Effect]:
        """Result of the `UndockRobot` goal (012-R58, R59)."""
        return self._dock.on_result('undock', success, code, message) if self._dock.enabled else []

    def on_exit_result(self, success: bool, message: str = '') -> List[Effect]:
        """Result of the POCKET_EXIT `Escape` goal that follows a successful undock (012-R80)."""
        return self._dock.on_result('exit', success, 0, message) if self._dock.enabled else []

    def on_redock_due(self, token: int) -> List[Effect]:
        """The cool-down timer of `start_redock` fired (012-R84)."""
        return self._dock.on_redock_due(token) if self._dock.enabled else []

    def on_dock_retry_due(self) -> List[Effect]:
        return self._dock.on_retry_due() if self._dock.enabled else []

    def on_dock_unavailable(self, code_name: str, message: str) -> List[Effect]:
        """The goal got no result: stale feedback, absent server, undock timeout (012-R55, R59)."""
        return self._dock.on_unavailable(code_name, message) if self._dock.enabled else []

    def on_stuck(self) -> List[Effect]:
        if self._dock.enabled:
            handled = self._dock.on_stuck()
            if handled is not None:
                return handled
        if self.locked:                                       # 001-R22: the lock blocks every escape anyway
            self._log.debug('stuck event ignored: stop lock is on')
            return []
        if self.submode in (COVERING, EXPLORING):             # 001-R07, 003-R14
            self._metrics['stuck_events'] += 1
            self.resume_submode = self.submode
            self._go(ESCAPING, f'stuck while {"exploring" if self.submode == EXPLORING else "covering"}')
            return [Effect('cancel_actions'), Effect('send_escape')]
        if self.submode == NONE and self.mode == 'AUTODOCKING':
            self._metrics['stuck_events'] += 1
            self.resume_submode = NONE
            self._go(ESCAPING, 'stuck while autodocking')
            return [Effect('send_escape')]
        self._log.debug(f'stuck event ignored (submode {self.submode}, mode {self.mode or "<empty>"})')
        return []

    def on_escape_result(self, success: bool) -> List[Effect]:
        if self.submode != ESCAPING:                          # late result after a cancellation
            self._log.debug(f'escape result ignored (submode {self.submode})')
            return []
        if success:                                           # 001-R08
            self._metrics['escapes_succeeded'] += 1
            if self.resume_submode == DOCKING:                # 012-R54
                return self._dock.on_escape_success()
            if self.resume_submode in (COVERING, EXPLORING):
                undock = self._undock_instead('escape succeeded')
                if undock is not None:
                    return undock
            self._go(self.resume_submode, 'escape succeeded')
            if self.submode == COVERING:
                return [Effect('send_cover_room')]
            if self.submode == EXPLORING:
                return [Effect('send_explore')]
            return self._dock_when_idle('escape succeeded')
        return self._fail('escape failed')

    def on_escape_timeout(self) -> List[Effect]:
        """The supervisor exceeded `escape_timeout_s` (001-R09)."""
        if self.submode != ESCAPING:
            self._log.debug(f'escape timeout ignored (submode {self.submode})')
            return []
        self._metrics['escape_timeouts'] += 1
        return [Effect('cancel_actions')] + self._fail('escape timed out')

    def reset(self) -> List[Effect]:
        """User's reset service: releases the stop lock, whatever the current submode (001-R22)."""
        if not self.locked:
            self._log.debug(f'reset ignored (not locked, submode {self.submode})')
            return []
        self._metrics['resets'] += 1
        self.locked = False
        if self.submode == ESCAPE_FAILED:
            self._go(NONE, 'user reset')
            self.resume_submode = NONE
        else:
            self.reason = 'user reset'
            self._log.info(f'stop lock released by user reset (submode {self.submode})')
        return ([Effect('lock_stop', False)] + self._dock_when_idle('stop lock reset')
                + (self._dock.on_reset() if self._dock.enabled else []))

    def _fail(self, reason: str) -> List[Effect]:
        self._metrics['escapes_failed'] += 1
        self.locked = True
        self._dock.on_stop_lock()                             # 012-R84: a pending re-dock wait ends
        self._go(ESCAPE_FAILED, reason)
        cancel = []
        if self._dock_timer_active:                           # the stop lock ends the dock retries at once
            self._dock_timer_active = False
            self._log.info(f'dock retry cancelled: stop lock is on (episode {self._dock_episode}, '
                           f'{self._dock_attempts} requests)')
            self._dock_attempts = 0
            cancel = [Effect('cancel_dock_timer')]
        return [Effect('lock_stop', True), Effect('notify', ('ERROR', 'ESCAPE_FAILED'))] + cancel

    def _go(self, new: str, reason: str) -> None:
        old = self.submode
        self.submode = new
        self._dock.on_submode(new, reason)                    # 012-R84: a pending re-dock wait ends
        if old == DOCKING and new != DOCKING:
            self._dock.on_left_docking()
        self.reason = reason
        self._metrics['transitions'] += 1
        msg = f'submode {old} -> {new} ({reason})'
        if new == ESCAPE_FAILED:
            self._log.error(msg)
        else:
            self._log.info(msg)
