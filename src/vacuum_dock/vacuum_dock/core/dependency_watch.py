"""Which dependency of docking is missing, with an explicit text and a named code (spec 012-R76). Pure Python.

The caller says when each dependency was seen and asks, at its own pace, which one is missing. Each loss and each
return is logged once.
"""
from dataclasses import dataclass
from typing import Callable, List, Optional

COMPONENT = 'dock_monitor'


@dataclass(frozen=True)
class Dependency:
    name: str
    code: str                  # DOCK_SERVER_ABSENT, NO_BEACON, NO_TF, NO_ODOM
    subject: str               # the topic, action or transform that is expected
    parameter: str             # the parameter holding the timeout
    timeout_s: float


@dataclass(frozen=True)
class DependencyError:
    name: str
    code: str
    text: str


class DependencyWatch:
    def __init__(self, dependencies: List[Dependency], logger: Optional[Callable[[str], None]] = None):
        self._dependencies = list(dependencies)
        self._log = logger if logger is not None else (lambda msg: None)
        self._seen = {}
        self._start = 0.0
        self._lost = set()

    def start(self, now: float) -> None:
        """Forgets every sighting; the timeouts count from `now`."""
        self._start, self._seen, self._lost = now, {}, set()

    def seen(self, name: str, at: float) -> None:
        self._seen[name] = at

    def missing(self, now: float) -> Optional[DependencyError]:
        """The first missing dependency in declaration order, or None."""
        errors = [error for error in (self._check(d, now) for d in self._dependencies) if error is not None]
        return errors[0] if errors else None

    def _check(self, dependency: Dependency, now: float) -> Optional[DependencyError]:
        last = self._seen.get(dependency.name)
        age = now - (last if last is not None else self._start)
        error = None
        if age > dependency.timeout_s:
            seen = 'nothing' if last is None else f'{age:.1f} s ago'
            error = DependencyError(
                dependency.name, dependency.code,
                f'{dependency.code}: {COMPONENT}: {dependency.name} missing: expected {dependency.subject} within '
                f'{dependency.timeout_s:.1f} s (parameter {dependency.parameter}), seen {seen}')
        self._note(dependency, error)
        return error

    def _note(self, dependency: Dependency, error: Optional[DependencyError]) -> None:
        if error is not None and dependency.name not in self._lost:
            self._lost.add(dependency.name)
            self._log(error.text)
        elif error is None and dependency.name in self._lost:
            self._lost.discard(dependency.name)
            self._log(f'{dependency.name} is back ({dependency.subject})')
