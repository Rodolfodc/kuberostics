"""Small pure helpers of the stuck_detector and escape_server nodes (spec 005-R04, R05, R08). No ROS."""
import math

from vacuum_coverage.core.sensor_cache import (
    RisingEdge, ScanCache, quaternion_to_yaw, scan_geometry_or_default, yaw_to_quaternion)


def test_005_R04_yaw_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.1):
        assert math.isclose(quaternion_to_yaw(*yaw_to_quaternion(yaw)), yaw, abs_tol=1e-9)


def test_005_R04_scan_cache_returns_fresh_ranges_only():
    c = ScanCache()
    assert c.fresh_ranges(0.0, 0.5) == []
    c.store(1.0, [1.0, 2.0], -1.0, 0.5)
    assert c.fresh_ranges(1.4, 0.5) == [1.0, 2.0]
    assert c.fresh_ranges(1.6, 0.5) == []


def test_005_R04_scan_cache_keeps_geometry():
    c = ScanCache()
    c.store(2.0, [1.0], -0.5, 0.1)
    assert c.geometry() == (-0.5, 0.1)


def test_005_R05_first_true_is_a_press_and_only_rising_edges_count():
    e = RisingEdge()
    assert [e.update(v) for v in (True, True, False, True, False, False, True)] == [
        True, False, False, True, False, False, True]


def test_005_R08_default_geometry_spans_the_full_circle():
    angle_min, inc = scan_geometry_or_default(None, 360)
    assert math.isclose(angle_min, -math.pi) and math.isclose(inc, 2 * math.pi / 360)
    assert scan_geometry_or_default((-1.0, 0.1), 360) == (-1.0, 0.1)


def test_005_R12_odometry_gap_of_a_slow_simulator_is_lost_with_the_default_limit_but_not_with_the_scaled_one():
    """E4: at sim_slowdown 11 under SLAM load the odometry gap was above 1 s of wall time ("odometry lost" 7.1 s into
    the pocket exit). The limit is a wall-clock parameter scaled by the slowdown."""
    from vacuum_coverage.core.escape_types import EscapeConfig
    from vacuum_coverage.core.slowdown import scaled_escape_params
    from vacuum_coverage.core.sensor_cache import OdomCache
    cache = OdomCache()
    assert cache.pose(0.0, 1.0) is None and not cache.received()
    cache.store(10.0, (1.0, 2.0, 0.5))
    gap = 3.0
    assert cache.pose(10.0 + gap, EscapeConfig().odom_max_age_s) is None                  # the old fixed 1.0 s
    scaled = scaled_escape_params(11)['odom_max_age_s']
    assert scaled == 11.0 and cache.pose(10.0 + gap, scaled) == (1.0, 2.0, 0.5)
    assert cache.pose(10.0 + 12.0, scaled) is None                                         # a truly dead one still fails
