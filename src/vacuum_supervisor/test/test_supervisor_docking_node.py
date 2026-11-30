"""Node test of the DOCKING wiring (spec 012): undock first, cover after the result, DockRobot goal and DOCKED.

The rows are covered without ROS in test_docking_rows.py; here the action clients, the goal fields and the
notification are checked against fake DockRobot and UndockRobot servers. Requirements: 012-R50, R53, R58."""
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from nav2_msgs.action import DockRobot, UndockRobot  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from vacuum_interfaces.msg import Notification  # noqa: E402

from ros_warmup import warm_action  # noqa: E402
from test_supervisor_dock_rows import Peer, system, wait_for  # noqa: E402,F401


class DockPeer(Peer):
    def __init__(self):
        super().__init__()
        self.dock_goals, self.undock_goals, self.dock_ids = 0, 0, []
        cb = ReentrantCallbackGroup()
        ActionServer(self, DockRobot, '/myRobot/dock', self._dock, callback_group=cb,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        ActionServer(self, UndockRobot, '/myRobot/undock', self._undock, callback_group=cb,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)

    def _dock(self, goal_handle):
        self.dock_goals += 1
        self.dock_ids.append((goal_handle.request.use_dock_id, goal_handle.request.dock_id,
                              goal_handle.request.navigate_to_staging_pose))
        goal_handle.publish_feedback(DockRobot.Feedback(state=3))
        goal_handle.succeed()
        return DockRobot.Result(success=True)

    def _undock(self, goal_handle):
        self.undock_goals += 1
        goal_handle.succeed()
        return UndockRobot.Result(success=True)


def test_012_R58_undock_first_then_cover_and_R50_R53_dock_goal_then_docked(system, monkeypatch):
    import test_supervisor_dock_rows as base
    monkeypatch.setattr(base, 'Peer', DockPeer)
    sup, peer = system(dock_goal_enabled=True, start_docked=True, dock_after_coverage=False)
    assert isinstance(peer, DockPeer)
    assert wait_for(lambda: sup._dock_goals._clients['dock'].server_is_ready()
                    and sup._dock_goals._clients['undock'].server_is_ready())
    warm_action(peer, '/myRobot/dock')
    warm_action(peer, '/myRobot/undock')
    peer.set_mode('CLEANING')                                   # a start from the dock
    assert wait_for(lambda: peer.undock_goals == 1)
    assert wait_for(lambda: peer.cover_goals == 1)              # cover_room only after the undock result
    assert peer.dock_goals == 0
    peer.set_mode('AUTODOCKING')
    assert wait_for(lambda: peer.dock_goals == 1)
    assert peer.dock_ids == [(True, 'home_dock', True)]
    assert wait_for(lambda: (Notification.INFO, 'DOCKED') in peer.codes())
    assert wait_for(lambda: peer.submode.submode == 'NONE')
    peer.set_mode('AUTODOCKING')
    peer.settle(2)
    assert peer.dock_goals == 1                                 # docked: no second goal
