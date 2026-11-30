"""009b-R04: when a sync attempt is due (pure gate)."""
from vacuum_cloud_sync.sync_gate import SyncGate


def test_009b_R04_entering_charged_starts_one_attempt_at_once():
    gate = SyncGate(60.0)
    assert gate.on_mode('CLEANING', 0.0) is None
    assert gate.on_mode('CHARGED', 1.0) == 'start'
    assert gate.on_mode('CHARGED', 1.2) is None            # the mode is republished every 0.2 s: no new edge


def test_009b_R04_first_mode_charged_is_an_edge():
    assert SyncGate(60.0).on_mode('CHARGED', 0.0) == 'start'


def test_009b_R04_period_while_charged_and_not_before():
    gate = SyncGate(60.0)
    gate.on_mode('CHARGED', 0.0)
    gate.attempt_started(0.0)
    gate.attempt_finished(2.0)
    assert gate.tick(59.9) is None
    assert gate.tick(60.0) == 'start'
    gate.attempt_started(60.0)
    gate.attempt_finished(61.0)
    assert gate.tick(119.0) is None and gate.tick(120.0) == 'start'


def test_009b_R04_no_second_attempt_while_one_is_running():
    gate = SyncGate(10.0)
    gate.on_mode('CHARGED', 0.0)
    gate.attempt_started(0.0)
    assert gate.tick(10.0) is None and gate.tick(500.0) is None
    gate.attempt_finished(500.0)
    assert gate.tick(500.0) == 'start'                      # it was due meanwhile


def test_009b_R04_leaving_charged_cancels_and_stops_the_ticks():
    gate = SyncGate(10.0)
    gate.on_mode('CHARGED', 0.0)
    gate.attempt_started(0.0)
    assert gate.on_mode('CLEANING', 3.0) == 'cancel'
    gate.attempt_finished(3.1)
    assert gate.tick(100.0) is None


def test_009b_R04_leaving_charged_with_no_attempt_running_needs_no_cancel():
    gate = SyncGate(10.0)
    gate.on_mode('CHARGED', 0.0)
    assert gate.on_mode('CLEANING', 1.0) is None


def test_009b_R04_returning_to_charged_during_a_cancelled_attempt_starts_it_afterwards():
    gate = SyncGate(10.0)
    gate.on_mode('CHARGED', 0.0)
    gate.attempt_started(0.0)
    gate.on_mode('CLEANING', 1.0)
    assert gate.on_mode('CHARGED', 2.0) is None            # the old attempt is still winding down
    assert gate.tick(2.1) is None
    gate.attempt_finished(2.5)
    assert gate.tick(2.5) == 'start'


def test_009b_R04_disabled_gate_never_starts():
    gate = SyncGate(10.0, enabled=False)
    assert gate.on_mode('CHARGED', 0.0) is None and gate.tick(1000.0) is None


def test_009b_R04_episode_counter_increments_on_each_entry_into_charged():
    gate = SyncGate(10.0)
    assert gate.episode == 0
    gate.on_mode('CHARGED', 0.0)
    gate.on_mode('CHARGED', 0.2)
    assert gate.episode == 1
    gate.on_mode('CLEANING', 1.0)
    gate.on_mode('CHARGED', 2.0)
    assert gate.episode == 2


def test_009b_R04_period_must_be_positive():
    import pytest
    for bad in (0.0, -1.0, float('nan')):
        with pytest.raises(ValueError):
            SyncGate(bad)


def test_009b_R04_tick_outside_charged_never_starts():
    gate = SyncGate(1.0)
    gate.on_mode('CLEANING', 0.0)
    assert gate.tick(100.0) is None
