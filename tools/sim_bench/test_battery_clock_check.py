"""Pure tests of battery_clock_check (no simulator). Run: python3 -m pytest tools/sim_bench/test_battery_clock_check.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import battery_clock_check as bc  # noqa: E402


def test_true_last_line_is_ok():
    assert bc.clock_ok('param list /myrobot:\nBoolean value is: True\n')


def test_rh2_log_ending_false_is_not_ok():
    assert not bc.clock_ok('Wait for service timed out waiting for parameter services\nBoolean value is: False\n')
    assert 'WARNING' in bc.describe('Boolean value is: False\n')


def test_fail_line_missing_and_empty_are_not_ok(tmp_path):
    assert not bc.clock_ok('Boolean value is: True\nFAIL: not True after 60 attempts\n')
    assert not bc.clock_ok('') and not bc.clock_ok(None)
    assert bc.main(['x', str(tmp_path)]) == 1
    (tmp_path / 'battery_clock.log').write_text('Boolean value is: True\n')
    assert bc.main(['x', str(tmp_path)]) == 0
