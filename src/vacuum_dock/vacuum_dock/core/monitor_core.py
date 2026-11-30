"""Common telemetry of a dock strategy from the action status and feedback (spec 012-R72, R75, R77). Pure Python.

The host derives the goal events from `/myRobot/dock/_action/status` and `feedback`, so a stock server that logs little
is still covered. The status topic has no error code (that travels in the result service), so a failed goal is reported
as `GOAL_ABORTED` with the component and the action; the supervisor, which gets the result, names the DockRobot code.
"""
from typing import Callable, Dict, Optional

EXECUTING, CANCELING = 2, 3
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6
_TERMINAL = {SUCCEEDED: 'succeeded', CANCELED: 'canceled', ABORTED: 'aborted'}
COMPONENT = 'docking_server'


class DockMonitorCore:
    def __init__(self, strategy: str, logger: Optional[Callable[[str], None]] = None):
        self._strategy = strategy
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
            if status in _TERMINAL and self._seen.get(key) != status:
                self._finish(action, key, status)
            self._seen[key] = status

    def _finish(self, action: str, key: str, status: int) -> None:
        self._running.discard(key)
        word = _TERMINAL[status]
        self._log(f'{action} goal {word}')
        if status == SUCCEEDED:
            self._counters['goals_succeeded'] += 1
        elif status == ABORTED:
            self._counters['goals_failed'] += 1
            self._error = ('GOAL_ABORTED', f'{action} goal aborted by the server (see its result for the error code)',
                           COMPONENT)
            self._log(f'GOAL_ABORTED: {self._error[1]}')

    def on_feedback(self, action: str, state: int) -> None:
        self._state = state
        if self._last_state.get(action) != state:
            self._last_state[action] = state
            self._log(f'{action} feedback state {state}')

    def on_deactivate(self) -> None:
        if self._running:
            self._log(f'strategy {self._strategy} deactivated with a goal running ({len(self._running)})')

    def telemetry(self, active: bool, missing_dependency: str = '') -> dict:
        code, msg, component = self._error
        return {'active': active, 'state': self._state, 'strategy': self._strategy, **self._counters,
                'last_error_code': code, 'last_error_msg': msg, 'last_error_component': component,
                'missing_dependency': missing_dependency}
