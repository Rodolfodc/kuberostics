"""PolicyHolder: keeps the loaded escape policy and decides when the weights file may be read (spec 008-R16,
Art. VII.3). No ROS imports (D-18).

Toolbox class (D-19): the caller passes the mode and the time, and says whether a goal is running; the holder
owns no clock and no timer. The weights load or reload only while the last mode received is `CHARGED` and no goal
is running (`LoadGate`); the file is checked when the mode changes to CHARGED and then every `check_period_s`
while it stays CHARGED, and read only when its sha256 changed. Every load goes into a fresh `PolicyInference`
that replaces the held one only on success, so a rejected file keeps the weights already loaded and a goal that
captured the previous object is never mutated.
"""
import contextlib
import hashlib
from typing import Callable, Optional

from vacuum_coverage.core.escape_policy import RANGE_CAP_M, LoadGate, PolicyInference


def _noop(*_args) -> None:
    return None


def _file_sha(path: str) -> Optional[str]:
    try:
        with open(path, 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    except (OSError, TypeError, ValueError):
        return None


class PolicyHolder:
    def __init__(self, path: str = '', check_period_s: float = 10.0, expected_range_cap_m: float = RANGE_CAP_M,
                 logger: Callable[[str, str], None] = _noop, factory: Callable[[], PolicyInference] = PolicyInference):
        self.path = path or ''
        self.check_period_s = check_period_s
        self.expected_range_cap_m = expected_range_cap_m
        self._log = logger
        self._factory = factory
        self.policy: Optional[PolicyInference] = None
        self.mode: Optional[str] = None
        self.loads = 0
        self.rejects = 0
        self.last_reason = ''
        self._due = False
        self._last_check: Optional[float] = None
        self._last_rejected: Optional[str] = None

    @property
    def loaded(self) -> bool:
        return self.policy is not None

    @property
    def sha(self) -> str:
        return self.policy.sha256 if self.policy is not None else ''

    @property
    def run_id(self) -> str:
        return self.policy.run_id if self.policy is not None else ''

    def on_mode(self, mode: str) -> None:
        """Record the last mode received. A change to CHARGED makes a check due at the next `poll`."""
        if mode == self.mode:
            return
        self._log('INFO', 'mode %s -> %s' % (self.mode, mode))
        if mode == 'CHARGED':
            self._due = True
        self.mode = mode

    def poll(self, t: float, goal_running: Callable[[], bool] = lambda: False, lock=None) -> str:
        """Returns `load`, `reject` or `skip`. With a goal running the file is not even hashed. `goal_running` is
        asked again under `lock` right before the swap, so a goal accepted during the file read cannot see the
        weights change."""
        if not self.path or self.mode != 'CHARGED':
            return 'skip'
        due = self._due or self._last_check is None or t - self._last_check >= self.check_period_s
        if not due:
            return 'skip'
        if goal_running():
            return 'skip'                          # file not touched; stay due, retry after the goal ends
        action, why = LoadGate.decide(self.mode, False, self.sha or None, _file_sha(self.path))
        self._due = False
        self._last_check = t
        if action == 'skip':
            self._log('DEBUG', 'policy check: %s' % why)
            return 'skip'
        if action == 'reject':
            if self._last_rejected != 'missing':
                self._last_rejected = 'missing'
                self._reject(why)
            return 'reject'
        fresh = self._factory()
        ok, reason = fresh.load(self.path, expected_range_cap_m=self.expected_range_cap_m)
        if not ok:
            if fresh_key := _file_sha(self.path):
                if fresh_key == self._last_rejected and reason == self.last_reason:
                    return 'reject'                # same bad file as before: counted and logged once
                self._last_rejected = fresh_key
            self._reject(reason)
            return 'reject'
        with (lock if lock is not None else contextlib.nullcontext()):
            if goal_running():
                self._due = True                   # a goal slipped in while reading: discard, retry later
                return 'skip'
            self.policy = fresh
        self._last_rejected = None
        self.loads += 1
        self.last_reason = ''
        self._log('INFO', 'policy weights loaded: sha256 %s, run %r (%s)' % (fresh.sha256[:12], fresh.run_id, why))
        return 'load'

    def _reject(self, reason: str) -> None:
        self.rejects += 1
        self.last_reason = reason
        self._log('WARN', 'policy weights rejected (%s)%s' % (
            reason, '; keeping the weights loaded' if self.policy is not None else ''))
