"""DetectionPolicy (pure): what dock_pose_estimator publishes. Requirements: 012-R30, R33."""
import pytest

from vacuum_dock.core.beacon_pose import BeaconPoseEstimator
from vacuum_dock.core.detection_policy import DetectionPolicy
from vacuum_sim_bridge.dock_profile import DockProfile

DOCK = DockProfile()


def policy(mode='prior', timeout=0.6):
    logs = []
    return DetectionPolicy(BeaconPoseEstimator(DOCK), DOCK, timeout, mode, logs.append), logs


def test_012_R30_valid_beam_gives_the_computed_pose_and_telemetry_says_beam():
    p, _ = policy()
    pose = p.decide(10.0, (0.96, 10.0), (0.0, 10.0), (0.0, 0.0, 0.0))
    assert pose == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert p.state()['beam'] is True and p.state()['strength'] == pytest.approx(0.96)


def test_012_R30_no_beam_with_prior_policy_gives_the_profile_pose():
    p, _ = policy('prior')
    assert p.decide(10.0, (0.0, 10.0), (0.0, 10.0), (-1.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    assert p.state()['beam'] is False


def test_012_R30_no_beam_with_silent_policy_publishes_nothing():
    p, _ = policy('silent')
    assert p.decide(10.0, (0.0, 10.0), (0.0, 10.0), (-1.0, 0.0, 0.0)) is None


def test_012_R30_a_reading_older_than_signal_timeout_is_no_beam_and_a_missing_one_too():
    p, _ = policy('silent')
    assert p.decide(10.0, (0.9, 9.0), (0.0, 9.0), (0.0, 0.0, 0.0)) is None
    assert p.decide(10.0, None, None, (0.0, 0.0, 0.0)) is None


def test_012_R30_a_beam_without_robot_pose_is_reported_not_guessed():
    p, logs = policy('prior')
    assert p.decide(10.0, (0.9, 10.0), (0.0, 10.0), None) == (0.0, 0.0, 0.0)      # prior stays available
    assert any('NO_TF' in line for line in logs) and p.state()['published'] == 1


def test_012_R33_beam_found_and_lost_are_logged_once_each():
    p, logs = policy()
    for t, s in ((1.0, 0.9), (1.1, 0.9), (1.2, 0.0), (1.3, 0.0)):
        p.decide(t, (s, t), (0.0, t), (0.0, 0.0, 0.0))
    assert sum('beam found' in line for line in logs) == 1 and sum('beam lost' in line for line in logs) == 1


def test_012_R30_unknown_policy_is_refused():
    with pytest.raises(ValueError, match='no_beam_policy'):
        policy('maybe')
