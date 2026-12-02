"""Beacon bridge core (spec 012-R34, R35, D-41): the float signals of the scene dock script to strength and angle."""
import math
import random

import pytest

from fakes import FakeSim
from vacuum_sim_bridge.beacon_core import BEAM_HOLD_S, BeaconBridge, beam_hold_for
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


def test_012_R34_only_the_strength_is_cleared_so_a_left_beam_reads_zero_next_time():
    b, sim, _ = bridge()
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': 0.05})
    assert b.poll()[0] == 0.5
    assert b.poll() == (0.0, 0.0)
    assert sim.cleared == [f'{h}StrengthSignal']


def test_012_R34_the_beacon_signal_carries_the_robot_handle_and_is_set_only_while_there_is_no_reading():
    b, sim, _ = bridge()
    h = handle_of(sim)
    b.poll()
    assert sim.int_signals == {'Beacon': h}                     # the scene script keeps answering it
    sim.int_signals.clear()
    sim.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': 0.0})
    b.poll()
    assert sim.int_signals == {}
    b.poll()                                                    # no reading (simulator restart, left beam): set again
    assert sim.int_signals == {'Beacon': h}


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
    sim.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': 0.1})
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


class ScriptedSim(FakeSim):
    """The scene script runs between two Remote API calls: after the calls whose index is in `steps` it writes both
    signals in one step, as the course beacon script does."""

    def __init__(self, steps, angle=0.1):
        super().__init__()
        self.steps, self.calls, self.angle = steps, 0, angle

    def _check(self):
        super()._check()
        self.calls += 1
        if (self.calls - 1) in self.steps and 'Beacon' in self.int_signals:
            h = self.int_signals['Beacon']
            self.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': self.angle})


@pytest.mark.parametrize('seed', range(40))
def test_012_R34_no_interleaving_of_the_scene_script_gives_a_strength_with_a_made_up_angle(seed):
    rng = random.Random(seed)
    sim = ScriptedSim({i for i in range(200) if rng.random() < 0.5})
    b = BeaconBridge(sim, DockProfile(), '/myRobot')
    readings = [b.poll() for _ in range(30)]
    assert None not in readings                                 # the pair is never torn by our own clears
    assert set(readings) <= {(0.0, 0.0), (0.5, 0.1)}
    assert (0.5, 0.1) in readings


def test_012_R34_a_strength_without_its_angle_is_skipped_never_published_as_angle_zero():
    b, sim, logs = bridge()
    sim.signals[f'{handle_of(sim)}StrengthSignal'] = 0.8
    assert b.poll() is None
    assert any('torn' in line for line in logs)


@pytest.mark.parametrize('beam, calls', [(True, 3), (False, 2)])
def test_012_R34_a_poll_costs_as_few_remote_api_calls_as_possible(beam, calls):
    sim = ScriptedSim(set())
    b = BeaconBridge(sim, DockProfile(), '/myRobot')
    b.poll()
    if beam:
        h = sim.int_signals['Beacon']
        sim.signals.update({f'{h}StrengthSignal': 0.5, f'{h}RelativeAngle': 0.1})
    before = sim.calls
    b.poll()
    assert sim.calls - before == calls


# ---------------------------------------------------------------- 012-R34: one missed script write is not "no beam"
class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class SlowScriptSim(FakeSim):
    """The scene script writes once per simulation step, which is slower than the bridge polls: it writes before every
    `every`-th reading of the strength, and the others find the signal the bridge itself cleared."""

    def __init__(self, every):
        super().__init__()
        self.every, self.reads = every, 0

    def read_float_signal(self, name):
        if name.endswith('StrengthSignal'):
            if self.reads % self.every == 0 and 'Beacon' in self.int_signals:
                h = self.int_signals['Beacon']
                self.signals.update({f'{h}StrengthSignal': 0.9, f'{h}RelativeAngle': 0.02})
            self.reads += 1
        return super().read_float_signal(name)


def held(sim=None, hold_s=1.0):
    clock = Clock()
    b, sim, logs = bridge(sim, hold_s=hold_s, clock=clock)
    return b, sim, logs, clock


def beam(sim, strength=0.9, angle=0.02):
    h = handle_of(sim)
    sim.signals.update({f'{h}StrengthSignal': strength, f'{h}RelativeAngle': angle})


def test_012_R34_a_static_robot_polled_faster_than_the_script_runs_never_reads_no_beam():
    b, _, logs, clock = held(SlowScriptSim(every=3))
    b.poll()                                                    # sets Beacon: the script answers from now on
    readings = []
    for _ in range(30):
        clock.t += 0.3
        readings.append(b.poll())
    first = readings.index((0.9, 0.02))
    assert set(readings[first:]) == {(0.9, 0.02)}
    assert not any('beam lost' in line for line in logs)


def test_012_R34_the_held_pair_expires_after_hold_s_and_the_beam_is_lost_once():
    b, sim, logs, clock = held(hold_s=1.0)
    beam(sim, 0.7, -0.1)
    assert b.poll() == (0.7, -0.1)
    clock.t += 0.9
    assert b.poll() == (0.7, -0.1)                              # exactly the last valid pair
    clock.t += 0.2                                              # 1.1 s after the last valid reading, not the last poll
    assert b.poll() == (0.0, 0.0)
    assert b.poll() == (0.0, 0.0)
    assert b.held == 1
    assert sum('beam lost' in line for line in logs) == 1


def test_012_R34_the_robot_handle_signal_is_still_set_while_a_pair_is_held():
    b, sim, _, _ = held()
    beam(sim)
    b.poll()
    b.poll()
    assert sim.int_signals == {'Beacon': handle_of(sim)}


def test_012_R34_an_invalid_strength_is_a_real_no_beam_and_nothing_is_held_after_it():
    b, sim, _, _ = held()
    beam(sim)
    b.poll()
    beam(sim, -0.2, 0.1)
    assert b.poll() == (0.0, 0.0)
    assert b.poll() == (0.0, 0.0)


def test_012_R34_a_torn_reading_is_still_skipped_while_holding():
    b, sim, _, _ = held()
    beam(sim)
    b.poll()
    sim.signals[f'{handle_of(sim)}StrengthSignal'] = 0.8
    sim.signals.pop(f'{handle_of(sim)}RelativeAngle')
    assert b.poll() is None


def test_012_R34_a_simulator_error_drops_the_held_pair():
    b, sim, _, _ = held()
    beam(sim)
    b.poll()
    sim.signals.clear()
    sim.fail = True
    with pytest.raises(RuntimeError):
        b.poll()
    sim.fail = False
    assert b.poll() == (0.0, 0.0)


@pytest.mark.parametrize('hold_s', [-0.1, float('nan'), float('inf')])
def test_012_R34_the_hold_time_must_be_finite_and_not_negative(hold_s):
    with pytest.raises(ValueError):
        bridge(hold_s=hold_s)


def test_012_R34_the_hold_time_grows_with_sim_slowdown_and_rejects_a_factor_below_one():
    assert beam_hold_for(1.0) == BEAM_HOLD_S and beam_hold_for(11.0) == pytest.approx(11.0 * BEAM_HOLD_S)
    for factor in (0.5, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            beam_hold_for(factor)
