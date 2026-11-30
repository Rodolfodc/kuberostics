"""Beacon bridge core (spec 012-R34, R35, D-41): the float signals of the scene dock script to strength and angle."""
import math

import pytest

from fakes import FakeSim
from vacuum_sim_bridge.beacon_core import BeaconBridge
from vacuum_sim_bridge.dock_profile import DockProfile


def bridge(sim=None, **kw):
    sim = sim or FakeSim()
    logs = []
    return BeaconBridge(sim, DockProfile(), '/myRobot', logger=logs.append, **kw), sim, logs


def handle_of(sim):
    return sim.get_object('/myRobot')


def test_012_R34_reads_the_signals_named_by_the_robot_handle_and_the_profile_suffixes():
    b, sim, _ = bridge()
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': 0.75, f'{h}RelativeAngle': 0.1})
    assert b.poll() == pytest.approx((0.75, 0.1))


def test_012_R34_missing_signals_mean_no_beam_and_both_values_are_zero():
    b, sim, _ = bridge()
    assert b.poll() == (0.0, 0.0)
    sim.signals[f'{handle_of(sim)}RelativeAngle'] = 0.3          # an angle without strength is no beam either
    assert b.poll() == (0.0, 0.0)


def test_012_R34_the_signals_are_cleared_after_each_read_so_a_left_beam_reads_zero_next_time():
    b, sim, _ = bridge()
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': 0.05})
    assert b.poll()[0] == 0.5
    assert b.poll() == (0.0, 0.0)
    assert f'{h}StrengthSignal' in sim.cleared and f'{h}RelativeAngle' in sim.cleared


def test_012_R34_the_beacon_signal_carries_the_robot_handle_so_the_scene_script_can_find_the_sensor():
    b, sim, _ = bridge()
    b.poll()
    assert sim.int_signals == {'Beacon': handle_of(sim)}


def test_012_R35_positive_angle_means_the_dock_is_on_the_left_and_is_kept_unchanged():
    b, sim, _ = bridge()
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': 0.6, f'{h}RelativeAngle': 0.12})
    assert b.poll()[1] == pytest.approx(0.12)
    sim.signals.update({f'{h}StrengthSignal': 0.6, f'{h}RelativeAngle': -0.12})
    assert b.poll()[1] == pytest.approx(-0.12)


@pytest.mark.parametrize('strength, angle, expected', [
    (1.4, 0.0, (1.0, 0.0)), (-0.2, 0.1, (0.0, 0.0)), (float('nan'), 0.1, (0.0, 0.0)),
    (0.5, 7.0, (0.5, 7.0 - 2 * math.pi)), (0.5, float('inf'), (0.5, 0.0)),
])
def test_012_R34_out_of_range_values_are_limited_and_logged(strength, angle, expected):
    b, sim, logs = bridge()
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': strength, f'{h}RelativeAngle': angle})
    assert b.poll() == pytest.approx(expected)
    assert logs


def test_012_R34_beam_found_and_lost_are_logged_once_each():
    b, sim, logs = bridge()
    h = handle_of(sim)
    sim.signals[f'{h}StrengthSignal'] = 0.5
    b.poll()
    b.poll()
    b.poll()
    assert sum('beam found' in line for line in logs) == 1 and sum('beam lost' in line for line in logs) == 1


def test_012_R34_a_simulator_error_propagates_and_the_handle_is_looked_up_again():
    b, sim, _ = bridge()
    b.poll()
    sim.fail = True
    with pytest.raises(RuntimeError):
        b.poll()
    sim.fail = False
    assert b.poll() == (0.0, 0.0)
