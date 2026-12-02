"""Isolates the in-process rclpy tests from every other ROS graph (Art. X).

Fixed domain IDs plus the default SUBNET discovery let two containers on the same Docker bridge (parallel CI
jobs, several developers) discover each other and run these tests against each other's nodes. Discovery is
restricted to localhost and the domain ID is picked per process inside a range reserved for this package
(stubs 10-39, safety 40-69, supervisor 70-99), before rclpy.init() reads the environment.

A different domain per test as well: a second rclpy.init() in the same process and domain creates a participant
with the same GUID prefix as the one just destroyed, and for a while the new graph is unreliable (a service or
action server of the same context, or of a child process, flaps to "not ready" or is never discovered; measured
at 35 % of contexts on Jazzy and 10 % on Lyrical at --cpus=1, 0 % with a new domain per context).
"""
import os
import random

import pytest

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('ROS_LOCALHOST_ONLY', None)
_RANGE = (70, 100)
_base = random.SystemRandom().randrange(*_RANGE)
_count = [0]


@pytest.fixture(autouse=True)
def _fresh_domain_per_test(request):
    """Runs before the test's own fixtures call rclpy.init() (and before any subprocess is spawned).

    Only the tests of modules that import rclpy consume a domain: the pure-Python tests (state machine, watchdog,
    slowdown) run in the same pytest process and, counted too, wrapped the 30-domain range around so that a ROS
    test reused the domain of one 30 tests earlier (the GUID reuse above): the first `cover_room` goal of
    test_supervisor_watchdog was then never accepted (deterministic on Lyrical in the full run).
    """
    if not hasattr(request.module, 'rclpy') or getattr(request.module, 'NO_ROS_GRAPH', False):
        yield
        return
    span = _RANGE[1] - _RANGE[0]
    if _count[0] >= span:
        # collision-free by construction: a reused domain means a reused GUID prefix (see above). The 0-232 range is
        # fully allocated to the packages (conftest.py and graph_support.py of each), so more ROS tests than domains
        # must be split into another test process, not wrapped around.
        pytest.fail(f'more ROS tests than the {span} domains of this package: split the tests, do not reuse a domain')
    os.environ['ROS_DOMAIN_ID'] = str(_RANGE[0] + (_base - _RANGE[0] + _count[0]) % span)
    _count[0] += 1
    yield
