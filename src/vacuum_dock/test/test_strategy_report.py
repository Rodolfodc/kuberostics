"""The readable report of dock_strategy_check. Requirements: 012-R73, R78 (C24)."""
from vacuum_dock.conformance import NOT_IMPLEMENTED, CheckResult
from vacuum_dock.strategy_check import declaration_results, main, report


def test_012_R78_a_seeded_failure_gives_a_nonzero_exit_and_lists_the_failing_requirements():
    lines = []
    results = [CheckResult('C10', '012-R09', 'dock succeeds', 'success true', 'success false', False),
               CheckResult('C02', '012-R01', 'actions exist', 'both', 'both', True)]
    assert report(results, lines.append) == 1
    assert lines[0].startswith('FAIL C10 [012-R09] dock succeeds: expected success true, measured success false')
    assert lines[1].startswith('PASS C02')
    assert lines[-1] == 'failing requirements: 012-R09'
    assert any('summary: 1 passed, 1 failed' in line for line in lines)


def test_012_R78_all_passing_exits_zero_and_unimplemented_rows_are_reported_not_passed():
    lines = []
    assert report([CheckResult('C02', '012-R01', 'x', 'a', 'a', True)], lines.append) == 0
    assert sum(line.startswith('SKIP') for line in lines) == len(NOT_IMPLEMENTED)


def test_012_R73_undeclared_topics_are_reported_and_nav2_ones_are_not():
    contract = {'topics': [{'name': '/myRobot/dock/detected_pose'}]}
    ok = declaration_results(['/myRobot/dock/detected_pose', '/navigate_to_pose/x'], contract)[0]
    bad = declaration_results(['/myRobot/private'], contract)[0]
    assert ok.ok and not bad.ok and '/myRobot/private' in bad.measured


def test_012_R70_unknown_strategy_name_prints_the_list_and_fails(capsys):
    assert main(['nope']) == 1
    assert 'available: ia368ii, opennav, stub' in capsys.readouterr().out
