"""`dock_pose_estimator` anchors the dock in the odometry frame (spec 012-R27, E3 of the 2026-12-03 SLAM runs).

Under SLAM with loop closing off `map -> my_robot_odom` drifts (0.6 m and 13 degrees here, the runs showed up to about
1.5 m). A dock pinned in `map` then lands in the pocket wall of the SLAM map; in the odometry frame, which starts at the
docked pose, it does not move.
"""
import math
import time

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('tf2_ros')

from geometry_msgs.msg import PoseStamped, TransformStamped      # noqa: E402
from std_msgs.msg import Float32                                 # noqa: E402

DRIFT = (0.6, -0.3, math.radians(13.0))          # map -> my_robot_odom: x, y, yaw


def _transform(parent, child, pose, stamp):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y = pose[0], pose[1]
    t.transform.rotation.z, t.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    return t


def _to_map(pose):
    x, y, yaw = DRIFT
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * pose[0] - s * pose[1], y + s * pose[0] + c * pose[1])


@pytest.fixture
def rig():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from tf2_ros import TransformBroadcaster

    from vacuum_dock.dock_pose_estimator_node import DockPoseEstimatorNode
    from vacuum_dock.node_support import QOS_IA368II
    rclpy.init()
    estimator = DockPoseEstimatorNode()
    helper = rclpy.create_node('estimator_frame_test')
    received = []
    helper.create_subscription(PoseStamped, '/myRobot/dock/detected_pose', received.append, 10)
    strength = helper.create_publisher(Float32, '/myRobot/charging_base/strengthSignal', QOS_IA368II)
    angle = helper.create_publisher(Float32, '/myRobot/charging_base/relativeAngle', QOS_IA368II)
    broadcaster = TransformBroadcaster(helper)
    executor = SingleThreadedExecutor()
    executor.add_node(estimator)
    executor.add_node(helper)
    estimator.trigger_configure()
    estimator.trigger_activate()

    def run(robot_in_odom, beam, seconds=1.5):
        received.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            stamp = helper.get_clock().now().to_msg()
            broadcaster.sendTransform([_transform('map', 'my_robot_odom', DRIFT, stamp),
                                       _transform('my_robot_odom', 'base_link', robot_in_odom, stamp)])
            if beam is not None:
                strength.publish(Float32(data=beam[0]))
                angle.publish(Float32(data=beam[1]))
            executor.spin_once(timeout_sec=0.05)
        return list(received)

    yield run
    executor.shutdown()
    estimator.destroy_node()
    helper.destroy_node()
    rclpy.shutdown()


def test_012_R27_without_a_beam_the_prior_is_the_dock_in_the_odometry_frame_despite_the_map_drift(rig):
    poses = rig((-3.0, 2.0, 0.0), None)
    assert poses, 'the estimator published nothing'
    msg = poses[-1]
    assert msg.header.frame_id == 'my_robot_odom'
    assert (msg.pose.position.x, msg.pose.position.y) == pytest.approx((0.0, 0.0), abs=1e-6)


def test_012_R27_the_same_dock_pinned_in_map_would_sit_off_by_the_drift():
    # the cause of E3: (0, 0) read as a pose of `map` is a different physical spot once map -> odom has moved
    assert math.hypot(*_to_map((0.0, 0.0))) > 0.5


def test_012_R27_a_beam_reading_gives_the_dock_in_odom_from_the_odom_robot_pose(rig):
    # robot at the staging pose (-1, 0) in odom, on the pocket axis: range from the sensor to the beam origin
    sensor_x = -1.0 + 0.09
    d = 0.17 - sensor_x
    poses = rig((-1.0, 0.0, 0.0), (1.0 - d / 2.0, 0.0))
    assert poses
    msg = poses[-1]
    assert msg.header.frame_id == 'my_robot_odom'
    assert (msg.pose.position.x, msg.pose.position.y) == pytest.approx((0.0, 0.0), abs=1e-3)
