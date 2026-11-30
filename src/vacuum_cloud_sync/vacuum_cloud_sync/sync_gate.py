"""When a sync attempt is due (spec 009b-R04). Pure: the caller passes the mode strings and the time.

One attempt on every entry into CHARGED and then every `period_s` while the mode stays CHARGED, never two at once
and never outside CHARGED. Leaving CHARGED asks the caller to cancel a running attempt.
"""
import math
from typing import Optional

CHARGED = 'CHARGED'


class SyncGate:
    def __init__(self, period_s: float, enabled: bool = True):
        if not (isinstance(period_s, (int, float)) and math.isfinite(period_s) and period_s > 0.0):
            raise ValueError('period_s must be > 0')
        self._period = float(period_s)
        self.enabled = enabled
        self.charged = False
        self.episode = 0                    # number of entries into CHARGED so far
        self._busy = False
        self._pending = False               # an entry into CHARGED not yet served
        self._next_due: Optional[float] = None

    def on_mode(self, mode: str, now: float) -> Optional[str]:
        """'start' (begin an attempt now), 'cancel' (abort the running one) or None."""
        is_charged = mode == CHARGED
        if is_charged == self.charged:
            return None
        self.charged = is_charged
        if is_charged:
            self.episode += 1
            self._pending = True
            return self._maybe_start(now)
        self._pending = False
        self._next_due = None
        return 'cancel' if self._busy else None

    def tick(self, now: float) -> Optional[str]:
        """'start' when an attempt is due (entry not yet served, or the period elapsed)."""
        if self.charged and self._next_due is not None and now >= self._next_due:
            self._pending = True
        return self._maybe_start(now)

    def attempt_started(self, now: float) -> None:
        self._busy = True
        self._pending = False
        self._next_due = now + self._period

    def attempt_finished(self, now: float) -> None:
        self._busy = False

    def _maybe_start(self, now: float) -> Optional[str]:
        if self.enabled and self.charged and self._pending and not self._busy:
            return 'start'
        return None
