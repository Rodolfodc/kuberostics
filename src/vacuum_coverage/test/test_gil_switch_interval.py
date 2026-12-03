"""Regression for the Jazzy slow-start of the coverage nodes (specs/005 R26/R27/R28, Art. X).

Measured on Jazzy (rclpy 7, Python 3.12): while a worker thread of a MultiThreadedExecutor runs its first log call
(inspect.getmodule scans every loaded module, one lstat per path component), the main thread busy-spins in
Executor._wait_for_ready_callbacks (a ready entity of a busy mutually exclusive group). With the default 5 ms GIL switch
interval every lstat of the worker waits one slice: the node needed 100 to 130 s to answer its first service call, and
the launch tests of the package failed whenever their 120 to 180 s windows were exceeded. A switch interval of 0.2 ms
gave 16.7, 18.6 and 16.7 s for test_coverage_launch (3 of 3), against 110 to 129 s (3 of 4) without it.
"""
import sys

import pytest

pytest.importorskip('rclpy')
from vacuum_coverage import node_support  # noqa: E402


def test_R28_spin_tuning_sets_a_short_gil_switch_interval():
    saved = sys.getswitchinterval()
    try:
        sys.setswitchinterval(0.005)
        node_support.tune_gil_switch_interval()
        assert sys.getswitchinterval() <= 0.001
    finally:
        sys.setswitchinterval(saved)


def test_R28_spin_tuning_never_lengthens_an_already_shorter_interval():
    saved = sys.getswitchinterval()
    try:
        sys.setswitchinterval(0.00005)
        node_support.tune_gil_switch_interval()
        assert sys.getswitchinterval() == pytest.approx(0.00005)
    finally:
        sys.setswitchinterval(saved)


@pytest.mark.parametrize('module_name', ['coverage_server_node', 'stuck_detector_node', 'escape_server_node'])
def test_R29_every_multithreaded_node_main_calls_the_spin_tuning(module_name):
    """Guard (005-R29): a main() that stops calling the tuning brings back the Jazzy slow start."""
    import importlib
    import inspect
    module = importlib.import_module(f'vacuum_coverage.{module_name}')
    assert 'tune_gil_switch_interval()' in inspect.getsource(module.main)
