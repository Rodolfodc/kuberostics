"""Recovery of the explore action client of the supervisor (005-R34 spirit). Pure Python, no ROS, injected clock.

Run A of the 2026-12-04 rehearsal: `server_is_ready()` of the explore client stayed false for 17 min although the
server was alive (client-side discovery blindness under load is the leading hypothesis, not proven). This class
decides what to do while a goal is pending and the server is not ready: log (throttled), recreate the client once
per `recreate_s`, and give up after `max_recreates` recreations so the caller takes the failed-exploration path.
The caller owns the pending flag, the goal and the clock; `poll(now)` is called while a goal is pending.
"""
import logging
from typing import Any, Callable, Optional

READY = 'ready'
WAITING = 'waiting'
GAVE_UP = 'gave_up'


class ExploreClientKeeper:
    def __init__(self, client: Any, factory: Callable[[], Any], recreate_s: float = 10.0, max_recreates: int = 6,
                 logger: Optional[Any] = None, warn_period_s: float = 5.0):
        self.client = client
        self._factory = factory
        self.recreate_s = float(recreate_s)
        self.max_recreates = int(max_recreates)
        self._log = logger if logger is not None else logging.getLogger(__name__)
        self._warn_period_s = float(warn_period_s)
        self._wait_start: Optional[float] = None        # first not-ready poll of the current wait
        self._interval_start = 0.0                      # start of the current recreate interval
        self._last_warn: Optional[float] = None
        self.recreates = 0

    def reset(self) -> None:
        self._wait_start = None
        self._last_warn = None
        self.recreates = 0

    def poll(self, now: float) -> str:
        if self.client.server_is_ready():
            self.reset()
            return READY
        if self._wait_start is None:
            self._wait_start = self._interval_start = now
        if self._last_warn is None or now - self._last_warn >= self._warn_period_s:
            self._last_warn = now
            self._log.warning('explore server not ready, will retry')
        if now - self._interval_start < self.recreate_s:
            return WAITING
        waited = now - self._wait_start
        if self.recreates >= self.max_recreates:
            self._log.error(f'explore server not ready for {waited:.0f} s after {self.recreates} client '
                            f'recreations: giving up, continuing with the partial map')
            self.reset()
            return GAVE_UP
        self._recreate(now, waited)
        return WAITING

    def _recreate(self, now: float, waited: float) -> None:
        self.client.destroy()
        self.client = self._factory()
        self.recreates += 1
        self._interval_start = now
        self._log.info(f'explore client recreated (server not ready for {waited:.0f} s)')
