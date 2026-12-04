"""Node side of the bounded re-dock episodes (012-R84, R85, R86; conformance C26).

`DockGoals` (the glue of the node) runs against a fake node and a fake dock action server: no ROS graph, no sleeping.
The fake server answers every goal with the outcome the test chose; the timers are fired by hand with a fake clock.
`SupervisorNode` itself is only constructed (parameters, configure refusal): nothing is discovered or exchanged.
"""
import logging
import os
from types import SimpleNamespace

import pytest


def _need(module):
    """importorskip locally; under CI or the docker runner (DISTRO is set) a missing module is a failure."""
    if os.environ.get('CI') or os.environ.get('DISTRO'):
        return __import__(module)
    return pytest.importorskip(module)


_need('nav2_msgs')
_need('rclpy')

from action_msgs.msg import GoalStatus  # noqa: E402
from nav2_msgs.action import DockRobot  # noqa: E402

from vacuum_supervisor.dock_goals import DOCK_EFFECTS, DockGoals  # noqa: E402
from vacuum_supervisor.submode_machine import DOCKING, NONE, SubmodeMachine  # noqa: E402

NO_ROS_GRAPH = True     # nothing is discovered or exchanged: takes none of the domains of conftest.py

PARAMS = {'dock_action': '/dock', 'undock_action': '/undock', 'dock_id': 'home_dock', 'dock_server_wait_s': 10.0,
          'undock_timeout_s': 60.0, 'dock_feedback_stale_s': 10.0}


class Clock:
    def __init__(self):
        self.t = 5000.0

    def __call__(self):
        return self.t


class Future:
    def __init__(self, value=None):
        self.value, self.callbacks = value, []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)
        if self.value is not None:
            callback(self)

    def result(self):
        return self.value

    def set(self, value):
        self.value = value
        for callback in self.callbacks:
            callback(self)


class Handle:
    accepted = True

    def __init__(self):
        self.result_future = Future()

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        pass


class FakeDockServer:
    """Accepts every goal; `fail_first` goals end with FAILED_TO_CONTROL (905), later ones succeed. A server that
    always fails has `fail_first = None`. Results are delivered by `finish()` so that the test controls the order."""

    def __init__(self, fail_first=None):
        self.fail_first, self.sent, self.handles = fail_first, [], []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        self.sent.append(goal)
        handle = Handle()
        self.handles.append(handle)
        return Future(handle)

    def finish(self):
        """Delivers the result of the last goal according to the failure budget."""
        ok = self.fail_first is not None and len(self.sent) > self.fail_first
        result = DockRobot.Result(success=ok, error_code=0 if ok else 905, num_retries=0)
        status = GoalStatus.STATUS_SUCCEEDED if ok else GoalStatus.STATUS_ABORTED
        self.handles[-1].result_future.set(SimpleNamespace(status=status, result=result))


class FakeNode:
    def __init__(self, fail_first=None, **machine):
        self.clock = Clock()
        self.log = logging.getLogger('fake_episodes')
        machine.setdefault('dock_max_attempts', 2)
        machine.setdefault('dock_retry_delay_s', 3.0)
        self._machine = SubmodeMachine(dock_goal_enabled=True, clock=self.clock, logger=self.log, **machine)
        self._active = True
        self.notes, self.locks, self.timers, self.other = [], [], [], []
        self.goals = DockGoals(self)
        self.server = FakeDockServer(fail_first)
        self.goals._clients = {'dock': self.server, 'undock': self.server}

    def get_logger(self):
        return self.log

    def get_parameter(self, name):
        return SimpleNamespace(value=PARAMS[name])

    def create_timer(self, period, callback):
        timer = SimpleNamespace(period=period, callback=callback, alive=True)
        self.timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        timer.alive = False

    def _apply(self, effects):
        for effect in effects:
            if effect.kind == 'notify':
                self.notes.append(effect.value[1])
            elif effect.kind == 'lock_stop':
                self.locks.append(self._machine.locked)
            elif effect.kind in DOCK_EFFECTS:                            # the node routes exactly these to DockGoals
                self.goals.execute(effect)
            else:
                self.other.append(effect.kind)                           # coverage and escape effects: not under test

    def fire(self, period=None):
        """Fires the oldest live timer (of `period`, if given) after advancing the fake clock by its period."""
        live = [t for t in self.timers if t.alive and (period is None or t.period == period)]
        assert live, f'no live timer of period {period}: {[(t.period, t.alive) for t in self.timers]}'
        timer = live[0]
        self.clock.t += timer.period
        timer.callback()

    def live(self, period):
        return [t for t in self.timers if t.alive and t.period == period]


def run_attempts(node, failures_per_episode):
    """Finishes the goals of one episode: retry timer after each failed attempt but the last."""
    for _ in range(failures_per_episode - 1):
        node.server.finish()
        node.fire(3.0)
    node.server.finish()


def test_012_R84_c26_a_server_that_fails_the_first_goals_then_succeeds_ends_in_the_second_episode_with_docked():
    node = FakeNode(fail_first=2)                       # dock_max_attempts 2: the whole first episode fails
    node._apply(node._machine.on_mode('AUTODOCKING'))
    run_attempts(node, 2)
    assert node.notes == ['DOCK_FAILED'] and node._machine.submode == NONE
    assert len(node.live(60.0)) == 1 and len(node.server.sent) == 2
    node.fire(60.0)                                     # cool-down over: the second episode
    assert node._machine.submode == DOCKING and len(node.server.sent) == 3
    assert node.server.sent[-1].navigate_to_staging_pose is True
    node.server.finish()
    assert node.notes == ['DOCK_FAILED', 'DOCKED'] and node._machine.submode == NONE
    snap = node._machine.snapshot()
    assert snap['dock_episode'] == 0 and snap['docked'] is True and not node._machine.locked
    assert node.locks == [] and not node.live(60.0)


def test_012_R85_c26_an_always_failing_server_gets_exactly_dock_max_episodes_then_the_safe_state():
    node = FakeNode(fail_first=None, dock_max_episodes=3)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    for episode in (1, 2):
        run_attempts(node, 2)
        assert len(node.live(60.0)) == 1, f'cool-down after episode {episode}'
        node.fire(60.0)
    run_attempts(node, 2)                                # the last attempt of the last episode
    assert len(node.server.sent) == 6                    # 3 episodes of 2 attempts
    assert node.notes == ['DOCK_FAILED', 'DOCK_FAILED', 'DOCK_FAILED', 'DOCK_GAVE_UP']
    assert node.locks == [True] and node._machine.locked
    assert not node.live(60.0) and node._machine.submode == NONE
    snap = node._machine.snapshot()
    assert snap['dock_gave_up'] is True and snap['dock_episode'] == 3 and snap['dock_episodes_max'] == 3


def test_012_R85_no_goal_after_the_safe_state_even_with_the_mode_republished_at_5_hz_until_the_reset():
    node = FakeNode(fail_first=None, dock_max_episodes=1)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    run_attempts(node, 2)
    sent = len(node.server.sent)
    for _ in range(50):
        node._apply(node._machine.on_mode('AUTODOCKING'))
        node.goals.tick()
    assert len(node.server.sent) == sent and node.notes[-1] == 'DOCK_GAVE_UP'
    node._apply(node._machine.reset())
    assert node.locks == [True, False] and len(node.server.sent) == sent + 1
    assert node._machine.snapshot()['dock_episode'] == 1 and node._machine.snapshot()['dock_gave_up'] is False


def test_012_R84_a_mode_change_during_the_wait_cancels_the_timer_firing_and_consumes_no_episode():
    node = FakeNode(fail_first=None)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    run_attempts(node, 2)
    node._apply(node._machine.on_mode('CLEANING'))
    sent = len(node.server.sent)
    node.fire(60.0)                                     # the timer was not cancelled by the node: the token is stale
    assert len(node.server.sent) == sent and node._machine.snapshot()['dock_episode'] == 0


def test_012_R84_a_stale_timer_does_not_cut_a_later_wait_short():
    node = FakeNode(fail_first=None, dock_max_episodes=3)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    run_attempts(node, 2)
    node._apply(node._machine.on_mode('CLEANING'))
    node._apply(node._machine.on_mode('AUTODOCKING'))   # a new run, episode 1 again
    run_attempts(node, 2)
    live = node.live(60.0)
    assert len(live) == 1                               # the first wait's timer was destroyed with its goal path
    assert node._machine.snapshot()['dock_redock_in_s'] == 60.0


def test_012_R86_the_telemetry_keys_are_in_the_snapshot_of_the_node_publisher():
    node = FakeNode(fail_first=None)
    node._apply(node._machine.on_mode('AUTODOCKING'))
    run_attempts(node, 2)
    snap = {**node._machine.snapshot(), **node.goals.snapshot()}
    assert {'dock_episode', 'dock_episodes_max', 'dock_redock_in_s', 'dock_gave_up'} <= set(snap)
    assert snap['dock_redock_in_s'] == 60.0


# ---------------------------------------------------------------- SupervisorNode: parameters and configure
@pytest.fixture()
def rclpy_context():
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.shutdown()


def make_node(**params):
    from rclpy.parameter import Parameter
    from vacuum_supervisor.supervisor_node import SupervisorNode
    return SupervisorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


def test_012_R84_r85_the_two_parameters_are_declared_with_the_contract_defaults(rclpy_context):
    node = make_node()
    try:
        assert node.get_parameter('dock_redock_cooldown_s').value == 60.0
        assert node.get_parameter('dock_max_episodes').value == 3
        snap = node._machine.snapshot()
        assert snap['dock_episodes_max'] == 3 and node._machine._dock.redock_cooldown_s == 60.0
    finally:
        node.destroy_node()


@pytest.mark.parametrize('episodes', [0, -2])
def test_012_R85_fewer_than_one_episode_is_refused_at_configure(rclpy_context, episodes):
    from rclpy.lifecycle import TransitionCallbackReturn
    node = make_node(dock_max_episodes=episodes)
    try:
        assert node.on_configure(None) == TransitionCallbackReturn.FAILURE
    finally:
        node.destroy_node()


def test_012_R85_one_episode_is_accepted(rclpy_context):
    node = make_node(dock_max_episodes=1)
    try:
        assert node._machine.snapshot()['dock_episodes_max'] == 1
    finally:
        node.destroy_node()
