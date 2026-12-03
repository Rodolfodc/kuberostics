"""StaleAnchorWatch (pure). Requirement: 012-R27 (WARN when the odom anchor may be stale)."""
from vacuum_dock.core.stale_anchor import StaleAnchorWatch


def test_012_R27_warns_once_per_crossing_and_clears():
    logs = []
    watch = StaleAnchorWatch(15.0, logs.append)
    assert watch.update((3.0, 4.0)) is False and logs == []
    assert watch.update((12.0, 10.0)) is True and len(logs) == 1 and 'STALE_ANCHOR' in logs[0]
    watch.update((20.0, 0.0))
    assert len(logs) == 1
    assert watch.update((1.0, 1.0)) is False and len(logs) == 2 and 'cleared' in logs[1]


def test_012_R27_a_missing_pose_keeps_the_state_and_zero_disables():
    logs = []
    watch = StaleAnchorWatch(15.0, logs.append)
    watch.update((30.0, 0.0))
    assert watch.update(None) is True
    off = StaleAnchorWatch(0.0, logs.append)
    assert off.update((99.0, 0.0)) is False
