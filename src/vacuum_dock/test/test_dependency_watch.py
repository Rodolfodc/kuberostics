"""DependencyWatch (pure): named, explicit errors for a missing dependency. Requirements: 012-R76, R77."""
from vacuum_dock.core.dependency_watch import Dependency, DependencyWatch

BEACON = Dependency('beacon', 'NO_BEACON', '/myRobot/charging_base/strengthSignal', 'beacon_timeout_s', 5.0)
ODOM = Dependency('odometry', 'NO_ODOM', '/myrobot/odom', 'odom_timeout_s', 2.0)


def watch(*deps):
    logs = []
    return DependencyWatch(list(deps) or [BEACON, ODOM], logs.append), logs


def test_012_R76_nothing_is_missing_before_the_timeout_counted_from_the_start():
    w, _ = watch()
    w.start(100.0)
    assert w.missing(101.0) is None


def test_012_R76_a_silent_dependency_gives_a_named_code_with_topic_parameter_expected_and_seen():
    w, logs = watch(BEACON)
    w.start(100.0)
    error = w.missing(106.0)
    assert error.code == 'NO_BEACON' and error.name == 'beacon'
    for part in ('NO_BEACON', 'dock_monitor', '/myRobot/charging_base/strengthSignal', 'beacon_timeout_s', '5.0 s',
                 'seen nothing'):
        assert part in error.text, part
    assert any('NO_BEACON' in line for line in logs)


def test_012_R76_the_age_of_the_last_sighting_is_reported_and_each_loss_is_logged_once():
    w, logs = watch(ODOM)
    w.start(0.0)
    w.seen('odometry', 1.0)
    assert w.missing(2.0) is None
    assert 'seen 3.0 s ago' in w.missing(4.0).text
    w.missing(5.0)
    assert len([line for line in logs if 'NO_ODOM' in line]) == 1
    w.seen('odometry', 6.0)
    assert w.missing(6.5) is None and any('back' in line for line in logs)


def test_012_R76_the_first_missing_dependency_in_declaration_order_wins():
    w, _ = watch()
    w.start(0.0)
    assert w.missing(100.0).code == 'NO_BEACON'
    w.seen('beacon', 100.0)
    assert w.missing(100.1).code == 'NO_ODOM'
