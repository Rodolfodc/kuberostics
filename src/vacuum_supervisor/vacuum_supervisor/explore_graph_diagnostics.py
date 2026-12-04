"""Diagnostic snapshots of what the supervisor node sees of the explore action graph (T1307, 005-R45). Pure Python.

Logs only, no behavior: when the explore ActionClient stays 'not ready' the next rehearsal must tell why (client-side
discovery blindness vs. a missing endpoint). The graph queries are injected callables, each wrapped in try/except so a
failing query is reported in the line and never breaks the caller's tick.
"""
import logging
from typing import Any, Callable, Iterable, List, Optional

from vacuum_supervisor.explore_client_keeper import GAVE_UP, READY, WAITING

ACTION_TOPICS = ('_action/status', '_action/feedback')
ACTION_SERVICES = ('_action/send_goal', '_action/cancel_goal', '_action/get_result')


def _endpoints(query: Callable[[str], Iterable[str]], topic: str) -> str:
    try:
        names = sorted(str(n) for n in query(topic))
        return f'{len(names)}[{",".join(names)}]'
    except Exception as exc:                        # a query failure only shows up in the line
        return f'query failed ({type(exc).__name__}: {exc})'


def build_snapshot(action: str, server_ready: Callable[[], bool], get_publishers: Callable[[str], Iterable[str]],
                   get_subscribers: Callable[[str], Iterable[str]], get_service_names: Callable[[], Iterable[str]]) -> str:
    """One line. `get_publishers(topic)` / `get_subscribers(topic)` return node names (with namespace)."""
    action = action.rstrip('/')
    parts: List[str] = []
    try:
        parts.append(f'server_is_ready={bool(server_ready())}')
    except Exception as exc:
        parts.append(f'server_is_ready=query failed ({type(exc).__name__}: {exc})')
    for suffix in ACTION_TOPICS:
        topic = f'{action}/{suffix}'
        parts.append(f'{suffix} pubs={_endpoints(get_publishers, topic)} subs={_endpoints(get_subscribers, topic)}')
    try:
        services = set(str(s) for s in get_service_names())
        parts.append('services ' + ' '.join(
            f'{s.split("/")[-1]}={"yes" if f"{action}/{s}" in services else "no"}' for s in ACTION_SERVICES))
    except Exception as exc:
        parts.append(f'services query failed ({type(exc).__name__}: {exc})')
    return '; '.join(parts)


class ExploreGraphDiagnostics:
    """Decides when to log a snapshot from the verdicts of `ExploreClientKeeper.poll`; at most one snapshot per
    `min_period_s` (a due line that falls inside the window is still logged, without the graph)."""

    def __init__(self, snapshot: Callable[[], str], logger: Optional[Any] = None, min_period_s: float = 5.0):
        self._snapshot = snapshot
        self._log = logger if logger is not None else logging.getLogger(__name__)
        self._min_period_s = float(min_period_s)
        self._last_snapshot: Optional[float] = None
        self._wait_start: Optional[float] = None
        self._recreates_seen = 0

    def _graph(self, now: float) -> str:
        if self._last_snapshot is not None and now - self._last_snapshot < self._min_period_s:
            return 'snapshot suppressed (throttled)'
        self._last_snapshot = now
        try:
            return self._snapshot()
        except Exception as exc:
            self._log.error(f'explore graph snapshot failed: {type(exc).__name__}: {exc}')
            return 'snapshot failed'

    def on_poll(self, verdict: str, recreates: int, now: float) -> None:
        waited = 0.0 if self._wait_start is None else now - self._wait_start
        if verdict == READY:
            if self._wait_start is not None:
                self._log.info(f'explore server became ready after {waited:.0f} s; graph: {self._graph(now)}')
            self._reset()
        elif verdict == GAVE_UP:
            self._log.error(f'explore server still not ready after {waited:.0f} s, giving up; graph: {self._graph(now)}')
            self._reset()
        elif verdict == WAITING:
            if self._wait_start is None:
                self._wait_start = now
                self._log.info(f'explore server not ready (first poll); graph: {self._graph(now)}')
            elif recreates > self._recreates_seen:
                self._log.info(f'explore client recreation #{recreates} after {waited:.0f} s; graph: {self._graph(now)}')
            self._recreates_seen = recreates

    def reset(self) -> None:
        self._reset()

    def _reset(self) -> None:
        self._wait_start = None
        self._recreates_seen = 0
