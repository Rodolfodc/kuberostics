"""Common telemetry of a dock strategy from the action status and feedback (spec 012-R72, R75, R77). Pure Python.

The host derives the goal events from `/myRobot/dock/_action/status` and `feedback`, so a stock server that logs little
is still covered. The status topic has no error code: an aborted goal is `GOAL_ABORTED` until the caller passes the
result it read from the action's result service to `on_result`, which names the code. Missing dependencies come from
`DependencyWatch` through `on_dependency`.
"""
import time
from typing import Callable, Dict, Optional

from vacuum_dock.core.dependency_watch import COMPONENT as MONITOR
from vacuum_dock.core.dependency_watch import DependencyError

EXECUTING, CANCELING = 2, 3
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6
_TERMINAL = {SUCCEEDED: 'succeeded', CANCELED: 'canceled', ABORTED: 'aborted'}
TERMINAL_STATUSES = tuple(_TERMINAL)
COMPONENT = 'docking_server'


class DockMonitorCore:
    def __init__(self, strategy: str, logger: Optional[Callable[[str], None]] = None,
                 clock: Callable[[], float] = time.monotonic, code_names: Optional[Dict[int, str]] = None):
        self._strategy = strategy
        self._clock = clock
        self._code_names = dict(code_names or {})
        self._started: Dict[str, float] = {}
        self._durations: Dict[str, float] = {}
        self._missing = ''

        self._log = logger if logger is not None else (lambda msg: None)
        self._seen: Dict[str, int] = {}
        self._running = set()
        self._state = 0
        self._counters = {'goals_total': 0, 'goals_succeeded': 0, 'goals_failed': 0, 'retries': 0}
        self._error = ('', '', '')
        self._last_state: Dict[str, int] = {}

    def on_status(self, action: str, goals: Dict[str, int]) -> None:
        """`goals` maps goal id to its GoalStatus code, as in one GoalStatusArray message."""
        for goal_id, status in goals.items():
            key = f'{action}:{goal_id}'
            if key not in self._seen:
                self._counters['goals_total'] += 1
                self._log(f'{action} goal accepted ({goal_id[:8]}), status {status}')
                self._running.add(key)
                self._started[key] = self._clock()
            if status in _TERMINAL and self._seen.get(key) != status:
                self._finish(action, key, status)
            self._seen[key] = status

    def _finish(self, action: str, key: str, status: int) -> None:
        self._running.discard(key)
        self._durations[key] = self._clock() - self._started.get(key, self._clock())
        word = _TERMINAL[status]
        self._log(f'{action} goal {word}')
        if status == SUCCEEDED:
            self._counters['goals_succeeded'] += 1
        elif status == ABORTED:
            self._counters['goals_failed'] += 1
            self._error = ('GOAL_ABORTED', f'{action} goal aborted by the server (see its result for the error code)',
                           COMPONENT)
            self._log(f'GOAL_ABORTED: {self._error[1]}')

    def on_result(self, action: str, goal_id: str, error_code: int, error_msg: str) -> None:
        """The result of an ended goal, as read from the action's result service."""
        key = f'{action}:{goal_id}'
        duration = self._durations.get(key, 0.0)
        name = self._result_name(error_code, self._seen.get(key))
        text = f'{action} goal result: {name} ({error_code}), message {error_msg!r}, after {duration:.1f} s'
        self._log(text)
        if name not in ('success', 'canceled'):
            self._error = (name, text, COMPONENT)

    def _result_name(self, error_code: int, status: Optional[int]) -> str:
        """The named code; without one, what the goal status says (a server may abort without setting a code)."""
        match (error_code, status):
            case (0, 6):                   # ABORTED
                name = 'GOAL_ABORTED'
            case (0, 5):                   # CANCELED
                name = 'canceled'
            case (0, _):
                name = 'success'
            case _:
                name = self._code_names.get(error_code, 'UNNAMED_ERROR')
        return name

    def on_dependency(self, error: Optional[DependencyError]) -> None:
        """The dependency missing now, or None. The error fields keep the last error after it returns."""
        self._missing = error.name if error is not None else ''
        if error is not None:
            self._error = (error.code, error.text, MONITOR)

    def on_feedback(self, action: str, state: int) -> None:
        self._state = state
        if self._last_state.get(action) != state:
            self._last_state[action] = state
            self._log(f'{action} feedback state {state}')

    def on_deactivate(self) -> None:
        if self._running:
            self._log(f'strategy {self._strategy} deactivated with a goal running ({len(self._running)})')

    def telemetry(self, active: bool) -> dict:
        code, msg, component = self._error
        return {'active': active, 'state': self._state, 'strategy': self._strategy, **self._counters,
                'last_error_code': code, 'last_error_msg': msg, 'last_error_component': component,
                'missing_dependency': self._missing}
