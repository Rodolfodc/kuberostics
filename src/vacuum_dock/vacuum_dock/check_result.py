"""The outcome of one conformance check (spec 012-R78)."""
from dataclasses import dataclass


@dataclass(frozen=True)
class CheckResult:
    id: str
    requirements: str
    checked: str
    expected: str
    measured: str
    ok: bool

    def line(self) -> str:
        verdict = 'PASS' if self.ok else 'FAIL'
        return (f'{verdict} {self.id} [{self.requirements}] {self.checked}: expected {self.expected}, '
                f'measured {self.measured}')
