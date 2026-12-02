"""Wall-clock bounds of the dock goals when the server never answers the goal request (012-R55, R59). The glue
class `DockGoals` runs against a fake node and fake action clients: no ROS graph, no sleeping."""
import logging
import os
import time
from types import SimpleNamespace

import pytest


def _need(module):
    """importorskip locally; under CI or the docker runner (DISTRO is set) a missing module is a failure."""
    if os.environ.get('CI') or os.environ.get('DISTRO'):
        return __import__(module)
    return pytest.importorskip(module)


_need('nav2_msgs')
_need('rclpy')

from vacuum_supervisor.dock_goals import DockGoals  # noqa: E402
from vacuum_supervisor.submode_machine import DOCKING, NONE, SubmodeMachine  # noqa: E402

PARAMS = {'dock_action': '/dock', 'undock_action': '/undock', 'dock_id': 'home_dock', 'dock_server_wait_s': 10.0,
          'undock_timeout_s': 60.0, 'dock_feedback_stale_s': 10.0}


class NeverAnswers:
    """A server that is ready but never answers the goal request."""

    def __init__(self):
        self.sent = 0

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.sent += 1
        return SimpleNamespace(add_done_callback=lambda callback: None)


class FakeNode:
    def __init__(self, **machine):
        self._machine = SubmodeMachine(dock_goal_enabled=True, **machine)
        self._active = True
        self.notes = []
        self.goals = DockGoals(self)
        self.client = NeverAnswers()
        self.goals._clients = {'dock': self.client, 'undock': self.client}

    def get_logger(self):
        return logging.getLogger('fake')

    def get_parameter(self, name):
        return SimpleNamespace(value=PARAMS[name])

    def create_timer(self, period, callback):
        return object()

    def destroy_timer(self, timer):
        pass

    def _apply(self, effects):
        for effect in effects:
            if effect.kind == 'notify':
                self.notes.append(effect.value[1])
            else:
                self.goals.execute(effect)


def test_012_R55_a_dock_goal_request_without_answer_ends_as_a_failed_attempt():
    node = FakeNode(dock_max_attempts=1)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    assert node.client.sent == 1 and node._machine.submode == DOCKING
    node.goals.watch(time.monotonic() + 5.0)
    assert node.notes == []
    node.goals.watch(time.monotonic() + 11.0)
    assert node.notes == ['DOCK_FAILED'] and node._machine.submode == NONE


def test_012_R59_an_undock_goal_request_without_answer_is_bounded_by_the_undock_timeout():
    node = FakeNode(start_docked=True, undock_max_attempts=1)
    node._apply(node._machine.on_mode('CLEANING'))
    assert node.client.sent == 1
    node.goals.watch(time.monotonic() + 30.0)               # no feedback by design: only the deadline counts
    assert node.notes == []
    node.goals.watch(time.monotonic() + 61.0)
    assert node.notes == ['UNDOCK_FAILED'] and node._machine.submode == NONE
    node.goals.watch(time.monotonic() + 200.0)
    assert node.notes == ['UNDOCK_FAILED']
