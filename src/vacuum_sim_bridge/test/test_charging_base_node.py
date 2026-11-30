"""my_robot_charging_base_node against a fake simulator: continuous publication, 0.0 outside the beam.
Requirement: 012-R34 (D-41)."""
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32

from fakes import FakeSim
from vacuum_sim_bridge.charging_base_node import ANGLE_TOPIC, STRENGTH_TOPIC, ChargingBaseNode
from vacuum_sim_bridge.dock_profile import DockProfile, dock_fields


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def spin_until(executor, predicate, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_012_R34_the_node_publishes_both_topics_continuously_and_zero_outside_the_beam():
    sim = FakeSim()
    node = ChargingBaseNode(client=sim, parameter_overrides=[Parameter('dock.rate_hz', value=50.0)])
    listener = Node('beacon_listener')
    strengths, angles = [], []
    listener.create_subscription(Float32, STRENGTH_TOPIC, lambda m: strengths.append(m.data), 10)
    listener.create_subscription(Float32, ANGLE_TOPIC, lambda m: angles.append(m.data), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(listener)
    assert spin_until(executor, lambda: len(strengths) >= 3 and len(angles) >= 3)
    assert set(strengths) == {0.0} and set(angles) == {0.0}          # no signal in the scene: published, as 0.0
    handle = sim.get_object('/myRobot')
    sim.signals.update({f'{handle}StrengthSignal': 0.8, f'{handle}RelativeAngle': -0.05})
    assert spin_until(executor, lambda: any(abs(v - 0.8) < 1e-6 for v in strengths)
                      and any(abs(v + 0.05) < 1e-6 for v in angles))
    sim.fail = True                                                  # a simulator error is survived, not published
    seen = len(strengths)
    spin_until(executor, lambda: False, 0.3)
    assert len(strengths) <= seen + 1
    node.destroy_node()
    listener.destroy_node()


def test_012_R34_the_node_refuses_to_start_with_an_invalid_dock_block():
    with pytest.raises(ValueError, match='beam_range_m'):
        ChargingBaseNode(client=FakeSim(), parameter_overrides=[Parameter('dock.beam_range_m', value=0.0)])


def test_012_R34_the_declared_keys_are_the_profile_keys():
    assert len(list(dock_fields())) == len(DockProfile.__dataclass_fields__)
