"""DOCKING rows of the supervisor (spec 012, amendment A3 to 001 and 005). Pure Python, no ROS.

`DockRows` is composed into `SubmodeMachine` (which owns the submode, the lock and the log); it holds the state that is
only about docking: the docked flag, the goal kind, the attempt counters of the episode. Every method returns
`Effect`s for the node to execute. The orchestrator mode is never published or changed here (D-39): the stock
server declares arrival through the `DockRobot` result, not the mode.
"""
from typing import List, Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from vacuum_supervisor.submode_machine import Effect, SubmodeMachine

DOCKING = 'DOCKING'
DOCK, UNDOCK, EXIT, IDLE = 'dock', 'undock', 'exit', ''     # EXIT: the POCKET_EXIT Escape goal after an undock (012-R80)
DOCK_MODES = ('AUTODOCKING', 'CHARGING', 'CHARGED')
GOAL_REJECTED = 1              # the goal never ran, so the robot did not move
COMPONENT = 'docking_server'

# Names of the error codes of nav2_msgs DockRobot and UndockRobot (Jazzy 1.3 and Lyrical 1.5); the code of a
# future version is accepted and named UNKNOWN_CODE_<n> (012, API differences 5).
ERROR_NAMES = {
    0: 'NONE', 1: 'GOAL_REJECTED', 2: 'SEND_GOAL_FAILURE', 901: 'DOCK_NOT_IN_DB', 902: 'DOCK_NOT_VALID',
    903: 'FAILED_TO_STAGE', 904: 'FAILED_TO_DETECT_DOCK', 905: 'FAILED_TO_CONTROL', 906: 'FAILED_TO_CHARGE',
    907: 'TIMEOUT', 999: 'UNKNOWN',
}


NAV_TO_STAGING_POSE = 1        # nav2_msgs DockRobot.Feedback


def silence_expected(kind: str, feedback_state: Optional[int]) -> bool:
    """True while the action server publishes no feedback by design (012-R55): `UndockRobot` has no feedback at all,
    and the stock server publishes NAV_TO_STAGING_POSE once and nothing else while Nav2 drives there. Those phases are
    bounded by `undock_timeout_s` and by the server's `max_staging_time`."""
    return kind == UNDOCK or feedback_state == NAV_TO_STAGING_POSE


def undock_server_limit(undock_timeout_s: float) -> float:
    """`max_undocking_time` of the goal: below the supervisor's own bound, so the server's error arrives first."""
    return 0.9 * undock_timeout_s


def dock_error_name(code: int) -> str:
    return ERROR_NAMES.get(int(code), f'UNKNOWN_CODE_{int(code)}')


class DockRows:
    def __init__(self, machine: 'SubmodeMachine', enabled: bool = False, start_docked: bool = False,
                 dock_max_attempts: int = 2, dock_retry_delay_s: float = 3.0,
                 undock_max_attempts: int = 2, undock_retry_delay_s: float = 3.0, exit_pocket: bool = False,
                 undock_retry_backoff: float = 1.0, redock_cooldown_s: float = 60.0, max_episodes: int = 3):
        if int(max_episodes) < 1:
            raise ValueError(f'dock_max_episodes must be at least 1, got {max_episodes!r}')
        self._m = machine
        self.exit_pocket = bool(exit_pocket)   # 012-R80: leave the pocket before the first CoverRoom goal
        self.enabled = bool(enabled)
        self.docked = bool(start_docked)       # from a DockRobot success (or the scene start) to an undock
        # An undock ended without success: the robot may be partly out, or still in the pocket. A dock goal is then
        # allowed although `docked`, and it never navigates to the staging pose (012-R63).
        self.undock_moved = False
        # The undock was cancelled (mode, battery), not failed: CHARGING and CHARGED ask for the dock too (012-R63).
        self.undock_interrupted = False
        self.max_attempts = {DOCK: int(dock_max_attempts), UNDOCK: int(undock_max_attempts)}
        self.retry_delay_s = {DOCK: float(dock_retry_delay_s), UNDOCK: float(undock_retry_delay_s)}
        self.retry_backoff = {DOCK: 1.0, UNDOCK: max(1.0, float(undock_retry_backoff))}      # 012-R82
        self.kind = IDLE                       # which goal the submode DOCKING stands for
        self.goal_active = False               # a goal was sent and has no result yet
        self.attempts = 0                      # goals sent in this episode (dock) or this undock
        self.exhausted = False                 # DOCK_FAILED published: no more dock goals in this episode
        self.undock_failed = False             # UNDOCK_FAILED published: no new undock until the mode leaves CLEANING
        self.goals = {DOCK: 0, UNDOCK: 0, EXIT: 0}
        self.failures = {DOCK: 0, UNDOCK: 0, EXIT: 0}
        self._started = 0.0
        # Episodes of one run of docking (012-R84, R85). `episode` counts the goals sequences begun since the run
        # started (0: none); a wait that is cancelled does not consume one, the next goal is the next episode.
        self.redock_cooldown_s = float(redock_cooldown_s)
        self.max_episodes = int(max_episodes)
        self.episode = 0
        self.gave_up = False
        self._run_started = 0.0                # first goal of the run, for the elapsed time of DOCK_GAVE_UP
        self._run_attempts = 0                 # attempts of the episodes that already ended
        self._redock_due: Optional[float] = None
        self._redock_token = 0

    def retry_delay(self, kind: str) -> float:
        """Wait before the next attempt of `kind`: the base delay times backoff^(attempts so far - 1) (012-R82)."""
        return self.retry_delay_s[kind] * self.retry_backoff[kind] ** max(0, self.attempts - 1)

    def snapshot(self) -> dict:
        return {'docked': self.docked, 'undock_moved': self.undock_moved, 'dock_goals': self.goals[DOCK], 'undock_goals': self.goals[UNDOCK],
                'dock_failures': self.failures[DOCK], 'undock_failures': self.failures[UNDOCK],
                'exit_goals': self.goals[EXIT], 'exit_failures': self.failures[EXIT],
                'dock_attempts': self.attempts, 'dock_episode': self.episode, 'dock_episodes_max': self.max_episodes,
                'dock_redock_in_s': self.redock_in_s(), 'dock_gave_up': self.gave_up}

    # ------------------------------------------------------------ mode
    def on_mode(self, mode: str) -> Optional[List['Effect']]:
        """Effects when a docking row applies to this mode, else None (the generic rows run)."""
        from vacuum_supervisor.submode_machine import NONE, Effect
        m = self._m
        if mode not in DOCK_MODES:
            self._cancel_redock(f'mode {mode or "<empty>"}')
            self.exhausted = False
            self.episode = 0                   # 012-R85: the run of docking is over
            if self.kind == IDLE:
                self.attempts = 0          # never while a goal runs or waits: the mode is republished at 5 Hz (012-R59)
        if mode != 'CLEANING':
            self.undock_failed = False
        match (m.submode, self.kind):
            case ('DOCKING', 'dock'):
                if mode in DOCK_MODES:
                    return []                                       # 012-R51: the goal survives CHARGING, CHARGED
                self._cancel_goal(f'mode {mode or "<empty>"}')
                self.attempts = 0
                return [Effect('cancel_dock')] + self._after_cancel(mode)
            case ('DOCKING', 'exit'):
                if mode == 'CLEANING':
                    return []
                self._cancel_goal(f'mode {mode or "<empty>"}')           # the robot is out of the dock: no flags
                return [Effect('cancel_dock')] + self._after_cancel(mode)
            case ('DOCKING', 'undock'):
                if mode == 'CLEANING':
                    return []
                self._interrupt_undock()
                self._cancel_goal(f'mode {mode or "<empty>"}')
                return [Effect('cancel_dock')] + self._after_cancel(mode)
            case ('ESCAPING', _):
                if m.resume_submode == DOCKING and mode in DOCK_MODES:
                    return []
                if mode == 'AUTODOCKING' and self.enabled and not self.docked:
                    m.resume_submode = DOCKING                      # an escape that began in CLEANING (012-R50)
                    return []
                return None
            case ('COVERING' | 'EXPLORING', _):
                if mode == 'AUTODOCKING' and self.enabled:
                    m._go(NONE, 'mode AUTODOCKING')
                    m.resume_submode = NONE
                    return [Effect('cancel_actions')] + self.send_dock_goal(('AUTODOCKING',))
                return None
            case ('NONE', _):
                if self._wants_dock(mode):
                    return self.send_dock_goal(DOCK_MODES)
                if mode == 'CLEANING':
                    return self.maybe_undock()
                return None
            case _:
                return None

    def _after_cancel(self, mode: str) -> List['Effect']:
        """After the cancel the generic rows are not run, so CLEANING (a user start) is served here."""
        if mode == 'CLEANING':
            return self._m.cleaning_row_effects()
        if self._wants_dock(mode):
            return self.send_dock_goal(DOCK_MODES)
        return []

    def _wants_dock(self, mode: str) -> bool:
        """AUTODOCKING asks for the dock. After an interrupted undock CHARGING and CHARGED do too (012-R63): near the
        base `behaviour_server` passes through AUTODOCKING within seconds of a `stop`, and the robot may be off the
        dock. After UNDOCK_FAILED only AUTODOCKING does (012-R59); the next start undocks again."""
        return mode == 'AUTODOCKING' or (self.undock_interrupted and mode in DOCK_MODES)

    # ------------------------------------------------------------ sending goals
    def send_dock_goal(self, modes=('AUTODOCKING',), staging: Optional[bool] = None) -> List['Effect']:
        """The level-triggered row of 012-R50 (also used to resume after an escape, 012-R54)."""
        from vacuum_supervisor.submode_machine import NONE, Effect
        m = self._m
        in_dock = self.docked and not self.undock_moved          # partly out after a failed undock: dock again
        if (not self.enabled or m.locked or self.gave_up or in_dock or self.exhausted or m.submode != NONE
                or m.mode not in modes):
            return []
        if self.attempts >= self.max_attempts[DOCK]:
            return self._fail(DOCK, 905, 'attempts exhausted before the goal was sent', 'DOCK_ATTEMPTS_EXHAUSTED')
        self._begin(DOCK, f'mode {m.mode}: DockRobot goal')
        return [self._dock_effect(staging)]

    def _dock_effect(self, staging: Optional[bool] = None) -> 'Effect':
        """`send_dock` with `navigate_to_staging_pose`: false on the way back from an unfinished undock, where a plan
        would start inside the pocket; the server then goes straight to perception and the approach. A new episode
        after DOCK_FAILED always navigates (`staging` true, 012-R84)."""
        from vacuum_supervisor.submode_machine import Effect
        return Effect('send_dock', (not self.undock_moved) if staging is None else staging)

    def on_cleaning_started(self) -> None:
        """Coverage or exploration starts: the robot leaves the neighbourhood of the dock."""
        self.undock_moved = False
        self.undock_interrupted = False

    def maybe_undock(self) -> Optional[List['Effect']]:
        from vacuum_supervisor.submode_machine import Effect
        m = self._m
        if not (self.enabled and self.docked) or m.locked or m.coverage_blocked:
            return None
        if self.undock_failed:
            return []                                               # the failed episode ends with the next start
        self.attempts = 0
        self.undock_interrupted = False                             # a new undock: its own outcome counts
        self._begin(UNDOCK, 'undock before coverage: robot docked')
        return [Effect('send_undock')]

    def _begin(self, kind: str, why: str) -> None:
        self.kind = kind
        self.goal_active = True
        self.attempts += 1
        self.goals[kind] += 1
        self._started = self._m.now() if self.attempts == 1 else self._started
        if kind == DOCK and self.attempts == 1:
            self._begin_episode()
        self._m._go(DOCKING, f'{why} (attempt {self.attempts} of {self.max_attempts[kind]})')

    def _begin_episode(self) -> None:
        if self.episode == 0:
            self._run_started = self._m.now()
            self._run_attempts = 0
        self.episode += 1

    def on_retry_due(self) -> List['Effect']:
        from vacuum_supervisor.submode_machine import Effect
        m = self._m
        if m.submode != DOCKING or self.kind == IDLE or self.goal_active:
            return []
        if self.kind == DOCK and m.mode not in DOCK_MODES or self.kind == UNDOCK and m.mode != 'CLEANING':
            return []
        self.goal_active = True
        self.attempts += 1
        self.goals[self.kind] += 1
        m._log.info(f'{self.kind} retry {self.attempts} of {self.max_attempts[self.kind]}: sending the goal again')
        return [self._dock_effect() if self.kind == DOCK else Effect('send_undock')]

    # ------------------------------------------------------------ results
    def on_result(self, kind: str, success: bool, code: int, message: str) -> List['Effect']:
        if self._stale(kind):
            self._m._log.debug(f'{kind} result ignored (submode {self._m.submode}, kind {self.kind or "-"})')
            return []
        self.goal_active = False
        if kind == EXIT:
            return self._exit_ended('succeeded' if success else f'failed ({message or "no message"})')
        if success:
            return self._succeeded(kind)
        return self._fail(kind, code, message, '')

    def on_unavailable(self, code_name: str, message: str) -> List['Effect']:
        """The goal is lost without a result: stale feedback, server absent, undock timeout (012-R55, R59)."""
        from vacuum_supervisor.submode_machine import Effect
        if self._m.submode != DOCKING or self.kind == IDLE:
            return []
        kind = self.kind
        self.goal_active = False
        if kind == EXIT:
            return [Effect('cancel_dock')] + self._exit_ended(f'lost ({code_name}: {message})')
        return [Effect('cancel_dock')] + self._fail(kind, None, message, code_name,
                                                     missing='docking_server' if 'ABSENT' in code_name else '')

    def _stale(self, kind: str) -> bool:
        return not (self._m.submode == DOCKING and self.kind == kind and self.goal_active)

    def _succeeded(self, kind: str) -> List['Effect']:
        from vacuum_supervisor.submode_machine import NONE, Effect
        m = self._m
        elapsed = m.now() - self._started
        self.undock_moved = False
        self.undock_interrupted = False
        if kind == DOCK:
            self.episode = 0
            self.docked = True
            self.kind = IDLE
            m._go(NONE, 'DockRobot succeeded')
            return [Effect('notify', ('INFO', 'DOCKED', f'component {COMPONENT}, attempt {self.attempts} of '
                                                         f'{self.max_attempts[DOCK]}, {elapsed:.1f} s'))]
        self.docked = False
        self.attempts = 0
        if self.exit_pocket:
            self.kind = EXIT                                        # the submode stays DOCKING until the exit ends
            self.goal_active = True
            self.goals[EXIT] += 1
            m._log.info(f'UndockRobot succeeded after {elapsed:.1f} s: leaving the pocket before the cleaning rows')
            return [Effect('send_pocket_exit')]
        self.kind = IDLE
        m._log.info(f'UndockRobot succeeded after {elapsed:.1f} s: starting the cleaning rows')
        m._go(NONE, 'UndockRobot succeeded')
        return m.cleaning_row_effects()

    def _exit_ended(self, outcome: str) -> List['Effect']:
        """The pocket exit is over, whatever its outcome (012-R80): the cleaning rows start. A failed exit is only a
        warning, so the mission is never worse than without the step."""
        from vacuum_supervisor.submode_machine import NONE
        m = self._m
        self.kind = IDLE
        self.goal_active = False
        if outcome != 'succeeded':
            self.failures[EXIT] += 1
        say = m._log.info if outcome == 'succeeded' else m._log.warning
        say(f'pocket exit {outcome}: starting the cleaning rows')
        m._go(NONE, f'pocket exit {outcome}')
        return m.cleaning_row_effects()

    def _fail(self, kind: str, code: Optional[int], message: str, code_name: str, missing: str = '') -> List['Effect']:
        from vacuum_supervisor.submode_machine import NONE, Effect
        m = self._m
        self.failures[kind] += 1
        name = code_name or dock_error_name(code)
        if kind == UNDOCK and code != GOAL_REJECTED:
            self.undock_moved = True
        if self.attempts < self.max_attempts[kind]:
            m._log.warning(f'{kind} attempt {self.attempts} of {self.max_attempts[kind]} failed ({name}): '
                           f'retry in {self.retry_delay(kind):.1f} s')
            return [Effect('start_dock_retry', (kind, self.retry_delay(kind)))]
        elapsed = m.now() - self._started
        shown = f'{code} ' if code is not None else ''
        text = (f'error {shown}{name}, component {COMPONENT}, attempt {self.attempts} of {self.max_attempts[kind]}, '
                f'{elapsed:.1f} s')
        if missing:
            text += f', missing dependency {missing}'
        text += f': {message or "no message"}'
        self.kind = IDLE
        if kind == DOCK:
            self.exhausted = True
            m._go(NONE, f'{DOCK} failed ({name})')
            return [Effect('notify', ('ERROR', 'DOCK_FAILED', text))] + self._episode_ended(code, name, message)
        self.undock_failed = True                                   # the robot stays docked and the lock untouched
        self.attempts = 0                                           # a dock goal that follows has its own count
        m._go(NONE, f'{UNDOCK} failed ({name})')
        return [Effect('notify', ('ERROR', 'UNDOCK_FAILED', text))]

    # ------------------------------------------------------------ episodes (012-R84, R85, R86)
    def redock_in_s(self) -> float:
        return 0.0 if self._redock_due is None else max(0.0, self._redock_due - self._m.now())

    def _episode_ended(self, code: Optional[int], name: str, message: str) -> List['Effect']:
        """A DockRobot episode ended in DOCK_FAILED: the cool-down, or the safe state after the last episode."""
        from vacuum_supervisor.submode_machine import Effect
        m = self._m
        self._run_attempts += self.attempts
        if self.episode >= self.max_episodes:
            return self._give_up(code, name, message)
        if m.locked:
            m._log.info(f'dock episode {self.episode} of {self.max_episodes} failed: no new episode, stop lock is on')
            return []
        self._redock_token += 1
        self._redock_due = m.now() + self.redock_cooldown_s
        m._log.warning(f'dock episode {self.episode} of {self.max_episodes} failed: '
                       f'new episode in {self.redock_cooldown_s:.1f} s')
        return [Effect('start_redock', (self.redock_cooldown_s, self._redock_token))]

    def _give_up(self, code: Optional[int], name: str, message: str) -> List['Effect']:
        """The last episode failed: stop lock on and ERROR DOCK_GAVE_UP; only the reset service releases it (012-R85)."""
        from vacuum_supervisor.submode_machine import Effect
        m = self._m
        elapsed = m.now() - self._run_started
        shown = f'{code} ' if code is not None else ''
        text = (f'{self.episode} episodes, {self._run_attempts} attempts, last error {shown}{name}, component '
                f'{COMPONENT}, elapsed {elapsed:.1f} s: {message or "no message"}')
        self.gave_up = True
        m.locked = True
        m._log.error(f'dock episode {self.episode} of {self.max_episodes} failed: DOCK_GAVE_UP, safe state, '
                     f'stop lock on until the reset service')
        return [Effect('lock_stop', True), Effect('notify', ('ERROR', 'DOCK_GAVE_UP', text))]

    def on_redock_due(self, token: int) -> List['Effect']:
        """The cool-down timer fired: a new episode when the conditions of 012-R50 still hold, else the wait is over."""
        m = self._m
        if self._redock_due is None or token != self._redock_token:
            m._log.debug(f'redock timer {token} ignored (wait cancelled or replaced)')
            return []
        if not self._wants_dock(m.mode):
            self._cancel_redock(f'mode {m.mode or "<empty>"} does not ask for the dock')
            return []
        self._redock_due = None
        self.exhausted = False
        self.attempts = 0
        effects = self.send_dock_goal(DOCK_MODES, staging=True)
        if effects:
            m._log.info(f'dock episode {self.episode} of {self.max_episodes}: starting')
        else:
            why = 'stop lock is on' if m.locked else f'submode {m.submode}'
            m._log.info(f'redock cancelled: {why} at the end of the wait (episode {self.episode} of '
                        f'{self.max_episodes})')
        return effects

    def _cancel_redock(self, reason: str, log: bool = True) -> None:
        """The wait ends without an episode: the failed one stays counted and the dock rows are level-triggered
        again (the next goal is the next episode)."""
        if self._redock_due is None:
            return
        left = self.redock_in_s()
        self._redock_due = None
        self.exhausted = False
        self.attempts = 0                      # no goal runs during the wait: the next episode counts afresh
        if log:
            self._m._log.info(f'redock cancelled: {reason} (episode {self.episode} of {self.max_episodes}, '
                              f'{left:.1f} s were left)')

    def on_stop_lock(self) -> None:
        self._cancel_redock('stop lock turned on')

    def on_submode(self, new: str, reason: str) -> None:
        from vacuum_supervisor.submode_machine import NONE
        if new != NONE:
            self._cancel_redock(f'submode {new} ({reason})')

    # ------------------------------------------------------------ stuck, escape
    def on_stuck(self) -> Optional[List['Effect']]:
        from vacuum_supervisor.submode_machine import ESCAPING, NONE, Effect
        m = self._m
        if not self.enabled or m.locked:
            return None
        if m.submode == NONE and self.docked:                       # an escape never plans from the dock (012-R59)
            m._log.info(f'stuck event ignored: robot docked and idle (mode {m.mode or "<empty>"})')
            return []
        if m.submode != DOCKING:
            return None
        if self.kind == EXIT:                                       # the exit is itself the escape maneuver (012-R80)
            m._log.info('stuck event ignored: the pocket exit is running')
            return []
        if self.kind == UNDOCK:                                     # the pocket is the cause: no escape (012-R59)
            self.goal_active = False
            return [Effect('cancel_dock')] + self._fail(UNDOCK, None, 'StuckEvent while undocking',
                                                        'STUCK_WHILE_UNDOCKING')
        m._metrics['stuck_events'] += 1
        self.goal_active = False
        self.kind = IDLE
        m._go(ESCAPING, 'stuck while docking')
        m.resume_submode = DOCKING
        return [Effect('cancel_dock'), Effect('send_escape')]

    def on_escape_success(self) -> List['Effect']:
        """The escape that began while DOCKING ended: a new goal when the mode still asks for it (012-R54)."""
        from vacuum_supervisor.submode_machine import NONE
        m = self._m
        m._go(NONE, 'escape succeeded')
        m.resume_submode = NONE
        return self.send_dock_goal(DOCK_MODES)

    def on_reset(self) -> List['Effect']:
        """The user's reset: the run of docking starts again (012-R85), where the mode still asks for the dock."""
        if self.gave_up:
            self.exhausted = False
            self.attempts = 0
        self.gave_up = False
        self.episode = 0
        self._cancel_redock('reset')
        return self.send_dock_goal(('AUTODOCKING',))

    def on_left_docking(self) -> None:
        """Hook of SubmodeMachine._go: the submode left DOCKING. An undock still unfinished here (goal running or
        waiting for its retry) was interrupted, for example by the battery rule: it may have moved the robot."""
        if self.kind == UNDOCK:
            self._interrupt_undock()
        self.goal_active = False
        if self.kind != IDLE and not self._m.submode == DOCKING:
            self.kind = IDLE

    def _interrupt_undock(self) -> None:
        """`UndockRobot` has no feedback, so whether the robot moved is unknown: it stays `docked` (no coverage
        from the pocket, D-43) and also may be partly out (a dock goal is allowed, without staging navigation)."""
        self.undock_moved = True
        self.undock_interrupted = True
        self.attempts = 0                                           # a dock goal that follows has its own count

    def _cancel_goal(self, why: str) -> None:
        from vacuum_supervisor.submode_machine import NONE
        m = self._m
        self.goal_active = False
        kind, self.kind = self.kind, IDLE
        m._go(NONE, f'{kind} goal cancelled ({why})')
        m.resume_submode = NONE
