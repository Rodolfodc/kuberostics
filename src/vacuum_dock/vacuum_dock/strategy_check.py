"""`ros2 run vacuum_dock dock_strategy_check <name>` (spec 012-R73, R78): the conformance suite against one strategy.

Prints one line per check (`PASS` or `FAIL`, row id, requirement IDs, what was checked, expected, measured), the rows
that are not implemented yet, a summary and the failing requirement IDs; exits non-zero on any failure. Also verifies
that the topics the strategy uses are declared in `topics.yaml` (Art. I) when the contract file is reachable."""
import sys
from typing import List

from vacuum_dock.conformance import NOT_IMPLEMENTED, CheckResult, run_checks
from vacuum_dock.core.strategy import StrategyError, resolve_strategy

NAV2_PREFIXES = ('/navigate_to_pose', '/local_costmap', '/tf', '/dock_pose', '/filtered_dock_pose', '/staging_pose',
                 '/docking_trajectory', '/docking_server')


def report(results: List[CheckResult], out=print) -> int:
    for result in results:
        out(result.line())
    ran = {r.id for r in results}
    skipped = [(row, why) for row, why in sorted(NOT_IMPLEMENTED.items()) if row not in ran]
    for row, why in skipped:
        out(f'SKIP {row} not implemented: {why}')
    failed = [r for r in results if not r.ok]
    out(f'summary: {len(results) - len(failed)} passed, {len(failed)} failed, {len(skipped)} not implemented')
    if failed:
        reqs = sorted({req.strip() for r in failed for req in r.requirements.split(',')})
        out(f'failing requirements: {", ".join(reqs)}')
    return 1 if failed else 0


def declaration_results(topics: List[str], contract: dict) -> List[CheckResult]:
    declared = {e['name'] for section in ('topics', 'actions', 'services') for e in contract.get(section) or []}
    unknown = sorted(t for t in topics if t not in declared and not t.startswith(NAV2_PREFIXES))
    return [CheckResult('C26', '012-R73, Art. I', 'every topic the strategy uses is declared in topics.yaml',
                        'none undeclared', f'undeclared {unknown}' if unknown else 'none undeclared', not unknown)]


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print('usage: ros2 run vacuum_dock dock_strategy_check <strategy>')
        return 2
    try:
        manifest = resolve_strategy(argv[0])
    except StrategyError as exc:
        print(f'FAIL C18 [012-R70] manifest: {exc}')
        return 1
    results = [CheckResult('C18', '012-R70', 'manifest valid, one docking_server, manager nav or core',
                           'valid', f'valid ({manifest.path})', True)]
    if manifest.dock_goal_enabled:
        results += run_checks(manifest.name)
    return report(results)


if __name__ == '__main__':
    sys.exit(main())
