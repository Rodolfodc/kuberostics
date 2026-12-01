"""The supervisor DOCKING wiring against fake DockRobot, UndockRobot and cover_room servers: undock first, cover after
the undock result, the DockRobot goal fields, DOCKED. The rows are tested without ROS in vacuum_supervisor
(test_docking_rows.py); this one lives here because the supervisor tests have no free ROS domain (30 of 30 in use).
Requirements: 012-R50, R53, R58."""
import os
import random
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('vacuum_supervisor')

from nav2_msgs.action import DockRobot, UndockRobot  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from vacuum_interfaces.action import CoverRoom, Escape  # noqa: E402
from vacuum_interfaces.msg import Notification, Submode  # noqa: E402
from vacuum_supervisor.supervisor_node import SupervisorNode  # noqa: E402

QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def wait_for(predicate, timeout=30.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


class Peer(Node):
    def __init__(self):
        super().__init__('docking_peer')
        self.cover_goals = self.dock_goals = self.undock_goals = 0
        self.dock_behaviour = 'succeed'              # or 'hang', 'fail', 'slow_staging'
        self.undock_seconds = 0.0
        self.undock_limit = None
        self.dock_requests = []
        self.submode = None
        self.notifications = []
        self.pub_mode = self.create_publisher(String, '/myRobot/behaviour/mode', QOS)
        self.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: setattr(self, 'submode', m), QOS)
        self.create_subscription(Notification, '/myRobot/notifications', self.notifications.append, 10)
        group = ReentrantCallbackGroup()
        cancel = lambda _: CancelResponse.ACCEPT           # noqa: E731
        ActionServer(self, CoverRoom, '/myRobot/cover_room', self._cover, callback_group=group, cancel_callback=cancel)
        ActionServer(self, Escape, '/myRobot/escape', self._escape, callback_group=group, cancel_callback=cancel)
        ActionServer(self, DockRobot, '/myRobot/dock', self._dock, callback_group=group, cancel_callback=cancel)
        ActionServer(self, UndockRobot, '/myRobot/undock', self._undock, callback_group=group, cancel_callback=cancel)

    def _cover(self, handle):
        self.cover_goals += 1
        while not handle.is_cancel_requested:
            time.sleep(0.02)
        handle.canceled()
        return CoverRoom.Result()

    def _escape(self, handle):
        handle.succeed()
        return Escape.Result(success=True)

    def _dock(self, handle):
        self.dock_goals += 1
        self.dock_requests.append((handle.request.use_dock_id, handle.request.dock_id,
                                   handle.request.navigate_to_staging_pose))
        behaviour = self.dock_behaviour
        if behaviour == 'slow_staging':
            handle.publish_feedback(DockRobot.Feedback(state=DockRobot.Feedback.NAV_TO_STAGING_POSE))
            time.sleep(2.0)
        handle.publish_feedback(DockRobot.Feedback(state=DockRobot.Feedback.CONTROLLING))
        while behaviour == 'hang' and not handle.is_cancel_requested:
            time.sleep(0.02)
        match behaviour:
            case 'hang':
                handle.canceled()
                result = DockRobot.Result()
            case 'fail':
                handle.abort()
                result = DockRobot.Result(success=False, error_code=904)
            case _:
                handle.succeed()
                result = DockRobot.Result(success=True)
        return result

    def _undock(self, handle):
        self.undock_goals += 1
        self.undock_limit = handle.request.max_undocking_time
        time.sleep(self.undock_seconds)                    # no feedback: UndockRobot has none
        if handle.is_cancel_requested:
            handle.canceled()
            return UndockRobot.Result()
        handle.succeed()
        return UndockRobot.Result(success=True)

    def codes(self):
        return [(n.severity, n.code) for n in self.notifications]


def test_012_R58_undock_first_then_cover_and_R50_R53_dock_goal_then_docked():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = str(random.SystemRandom().randrange(190, 220))
    rclpy.init()
    peer = Peer()
    params = dict(dock_goal_enabled=True, start_docked=True, dock_after_coverage=False)
    sup = SupervisorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(sup)
    executor.add_node(peer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        sup.trigger_configure()
        sup.trigger_activate()
        assert wait_for(lambda: sup._dock_goals._clients['dock'].server_is_ready()
                        and sup._dock_goals._clients['undock'].server_is_ready()
                        and sup._cover_client.server_is_ready()), 'servers not discovered'
        assert wait_for(lambda: peer.pub_mode.get_subscription_count() >= 1)
        time.sleep(1.0)                                         # first requests right after discovery can be lost
        peer.pub_mode.publish(String(data='CLEANING'))          # a start from the dock
        assert wait_for(lambda: peer.undock_goals == 1)
        assert wait_for(lambda: peer.cover_goals == 1)          # cover_room only after the undock result
        assert peer.dock_goals == 0
        peer.pub_mode.publish(String(data='AUTODOCKING'))
        assert wait_for(lambda: peer.dock_goals == 1)
        assert peer.dock_requests == [(True, 'home_dock', True)]
        assert wait_for(lambda: (Notification.INFO, 'DOCKED') in peer.codes())
        assert wait_for(lambda: peer.submode is not None and peer.submode.submode == 'NONE')
        peer.pub_mode.publish(String(data='AUTODOCKING'))
        time.sleep(1.0)
        assert peer.dock_goals == 1                             # docked: no second goal
    finally:
        sup.trigger_deactivate()
        sup.trigger_cleanup()
        executor.shutdown()
        sup.destroy_node()
        peer.destroy_node()
        thread.join(timeout=2)
        rclpy.try_shutdown()


def test_012_R75_C21_the_log_names_who_cancelled_a_dock_goal_and_each_retry_n_of_N(capfd, monkeypatch):
    monkeypatch.setenv('RCUTILS_LOGGING_BUFFERED_STREAM', '0')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.SystemRandom().randrange(190, 220)))
    rclpy.init()
    peer = Peer()
    peer.dock_behaviour = 'hang'
    params = dict(dock_goal_enabled=True, start_docked=False, dock_after_coverage=False, dock_retry_delay_s=0.2)
    sup = SupervisorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(sup)
    executor.add_node(peer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        sup.trigger_configure()
        sup.trigger_activate()
        assert wait_for(lambda: sup._dock_goals._clients['dock'].server_is_ready()
                        and sup._cover_client.server_is_ready()), 'servers not discovered'
        assert wait_for(lambda: peer.pub_mode.get_subscription_count() >= 1)
        time.sleep(1.0)                                         # first requests right after discovery can be lost
        peer.pub_mode.publish(String(data='AUTODOCKING'))
        assert wait_for(lambda: peer.dock_goals == 1)
        time.sleep(0.5)                                         # the goal handle reaches the supervisor
        peer.pub_mode.publish(String(data='CLEANING'))          # the user starts again: the goal is cancelled
        assert wait_for(lambda: peer.cover_goals == 1)
        peer.dock_behaviour = 'fail'
        peer.pub_mode.publish(String(data='AUTODOCKING'))
        assert wait_for(lambda: (Notification.ERROR, 'DOCK_FAILED') in peer.codes())
    finally:
        sup.trigger_deactivate()
        sup.trigger_cleanup()
        executor.shutdown()
        sup.destroy_node()
        peer.destroy_node()
        thread.join(timeout=2)
        rclpy.try_shutdown()
    out, err = capfd.readouterr()
    log = out + err
    assert 'supervisor cancels the dock goal' in log and 'CLEANING' in log
    assert 'dock retry 2 of 2' in log


def test_012_R55_R59_a_silent_undock_and_a_silent_staging_drive_outlive_the_feedback_stale_bound(monkeypatch):
    """UndockRobot has no feedback and the stock server publishes NAV_TO_STAGING_POSE once, then nothing."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.SystemRandom().randrange(190, 220)))
    rclpy.init()
    peer = Peer()
    peer.undock_seconds, peer.dock_behaviour = 2.0, 'slow_staging'
    params = dict(dock_goal_enabled=True, start_docked=True, dock_after_coverage=False,
                  dock_feedback_stale_s=0.5, undock_timeout_s=20.0)
    sup = SupervisorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(sup)
    executor.add_node(peer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        sup.trigger_configure()
        sup.trigger_activate()
        assert wait_for(lambda: sup._dock_goals._clients['dock'].server_is_ready()
                        and sup._dock_goals._clients['undock'].server_is_ready()
                        and sup._cover_client.server_is_ready()), 'servers not discovered'
        assert wait_for(lambda: peer.pub_mode.get_subscription_count() >= 1)
        time.sleep(1.0)
        peer.pub_mode.publish(String(data='CLEANING'))
        assert wait_for(lambda: peer.cover_goals == 1)          # the 2 s undock was not cut at 0.5 s
        assert peer.undock_goals == 1
        assert 0.0 < peer.undock_limit < 20.0                   # the server gives up before the supervisor does
        peer.pub_mode.publish(String(data='AUTODOCKING'))
        assert wait_for(lambda: (Notification.INFO, 'DOCKED') in peer.codes())
        assert peer.dock_goals == 1
    finally:
        sup.trigger_deactivate()
        sup.trigger_cleanup()
        executor.shutdown()
        sup.destroy_node()
        peer.destroy_node()
        thread.join(timeout=2)
        rclpy.try_shutdown()


def test_012_R63_the_dock_goal_after_an_interrupted_undock_asks_for_no_staging_navigation(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.SystemRandom().randrange(190, 220)))
    rclpy.init()
    peer = Peer()
    peer.undock_seconds = 3.0
    params = dict(dock_goal_enabled=True, start_docked=True, dock_after_coverage=False)
    sup = SupervisorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(sup)
    executor.add_node(peer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        sup.trigger_configure()
        sup.trigger_activate()
        assert wait_for(lambda: sup._dock_goals._clients['dock'].server_is_ready()
                        and sup._dock_goals._clients['undock'].server_is_ready()), 'servers not discovered'
        assert wait_for(lambda: peer.pub_mode.get_subscription_count() >= 1)
        time.sleep(1.0)
        peer.pub_mode.publish(String(data='CLEANING'))
        assert wait_for(lambda: peer.undock_goals == 1)
        peer.pub_mode.publish(String(data='AUTODOCKING'))       # interrupted while backing out
        assert wait_for(lambda: peer.dock_goals == 1)
        assert peer.dock_requests == [(True, 'home_dock', False)]
    finally:
        sup.trigger_deactivate()
        sup.trigger_cleanup()
        executor.shutdown()
        sup.destroy_node()
        peer.destroy_node()
        thread.join(timeout=2)
        rclpy.try_shutdown()
