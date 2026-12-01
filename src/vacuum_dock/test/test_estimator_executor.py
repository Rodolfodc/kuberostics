"""The process of `dock_pose_estimator` (spec 012-R30: it publishes at `rate_hz`, 10 Hz).

With `rclpy`'s `MultiThreadedExecutor` and its high-rate subscriptions (TF and the two beacon topics) the process used a
whole CPU and the timer stalled for seconds on Lyrical, so the stock docking server lost the detection. This test only
pins the executor choice; the timing itself shows in the stock-server conformance run (`test_dock_conformance.py`).
"""
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('tf2_ros')


def test_012_R30_the_estimator_spins_on_a_single_threaded_executor(monkeypatch):
    from rclpy.executors import SingleThreadedExecutor

    from vacuum_dock import dock_pose_estimator_node as node_module
    calls = []
    monkeypatch.setattr(node_module, 'spin', lambda *args: calls.append(args))
    node_module.main(['--ros-args'])
    assert calls == [(node_module.DockPoseEstimatorNode, ['--ros-args'], SingleThreadedExecutor)]
