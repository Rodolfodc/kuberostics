"""The fake world of the conformance runs keeps publishing TF while the checker is busy (spec 012-R15, R73).

The checker blocks its own thread (`ActionClient.wait_for_server` sleeps 0.25 s per try without spinning); the stock
server waits only `transform_tolerance` (0.1 s) for a transform newer than its request, so a world that stops meanwhile
makes UndockRobot fail with an extrapolation error. Needs ROS (no simulator).
"""
import os
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from vacuum_dock.conformance import Harness, _start_world, domain_in_range  # noqa: E402

BLOCKED_S = 1.5
MAX_GAP_S = 0.2            # the world publishes every 0.05 s; the margin is for a loaded test machine


def test_012_R15_the_fake_world_publishes_tf_while_the_checker_is_blocked(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', domain_in_range())
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    assert os.environ['ROS_DOMAIN_ID']
    rclpy.init()
    harness = Harness('stub')                    # not started: no server, only the probe node and the world
    harness.node = rclpy.create_node('dock_conformance_probe')
    listener = rclpy.create_node('tf_listener_of_the_test')
    stamps = []
    listener.create_subscription(
        TFMessage, '/tf', lambda msg: stamps.extend(t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                                                    for t in msg.transforms), 100)
    executor = SingleThreadedExecutor()
    executor.add_node(listener)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        _start_world(harness, (0.0, 0.0, 0.0))
        assert harness.spin_for(30.0, lambda: len(stamps) >= 3), 'no TF from the fake world'
        before = len(stamps)
        time.sleep(BLOCKED_S)                    # the checker does not spin
        time.sleep(0.1)
        during = stamps[before - 1:]
        gaps = [b - a for a, b in zip(during, during[1:])]
        assert gaps and max(gaps) < MAX_GAP_S and during[-1] - during[0] > BLOCKED_S - MAX_GAP_S, (
            f'{len(during)} transforms while blocked for {BLOCKED_S} s, largest gap {max(gaps, default=BLOCKED_S):.2f} s')
    finally:
        executor.shutdown()
        thread.join(timeout=5.0)
        listener.destroy_node()
        harness.stop()
