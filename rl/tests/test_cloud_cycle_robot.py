"""009b-R04 (an attempt starts only on CHARGED) and 009b-R03 / R12 (synthetic stuck scans have a blocked front within
0.3 m, which the trap generator keeps as beams <= trap_radius_m) for the helpers of the end-to-end driver."""
import importlib.util
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'vacuum_cloud_sync'))
spec = importlib.util.spec_from_file_location('cloud_cycle_robot', ROOT / 'rl' / 'scripts' / 'cloud_cycle_robot.py')
driver = importlib.util.module_from_spec(spec)
spec.loader.exec_module(driver)


def test_scan_of_walls_front_wall_range():
    ranges = driver.scan_of_walls([(1.0, 0.0, 0.2)])
    assert len(ranges) == driver.BEAMS
    front = ranges[driver.BEAMS // 2]                       # angle 0 (index 180 of -pi..pi)
    assert math.isclose(front, 0.2, rel_tol=1e-6)
    assert ranges[0] == math.inf                            # looking backwards, nothing hit


def test_random_trap_front_blocked_within_030():
    rng = random.Random(7)
    for _ in range(50):
        ranges = driver.random_trap(rng)
        assert len(ranges) == driver.BEAMS
        assert 0.0 < ranges[driver.BEAMS // 2] <= 0.30


def test_gate_starts_only_when_charged():
    gate = driver.SyncGate(60.0)
    decisions = {m: gate.on_mode(m, t) for t, m in enumerate(driver.GATE_MODES)}
    assert decisions['CHARGED'] == 'start'
    started = [m for m in driver.GATE_MODES if m != 'CHARGED' and gate.on_mode(m, 100.0) == 'start']
    assert started == []
