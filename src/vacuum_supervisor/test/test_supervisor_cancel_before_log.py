"""005-R34: the cancel of the Nav2 goals leaves the supervisor before any rclpy log call of the loss path.

An rclpy log call looks up its caller with filesystem calls that each release the GIL; with other Python threads busy
one call takes seconds (measured on Lyrical), which is more than the cancel budget. No graph traffic here: the node is
configured, the watchdog is armed in the past and one tick is run by hand with a recording logger and cancel client.
"""
import os
import time

import pytest


def _need(module):
    """importorskip locally; under CI or the docker runner (DISTRO is set) a missing module is a failure."""
    if os.environ.get('CI') or os.environ.get('DISTRO'):
        return __import__(module)
    return pytest.importorskip(module)


rclpy = _need('rclpy')
_need('nav2_msgs')

from vacuum_supervisor.supervisor_node import SupervisorNode  # noqa: E402

NO_ROS_GRAPH = True     # nothing is discovered or exchanged: takes none of the domains of conftest.py
CANCEL = 'cancel-all sent'


class RecordingLogger:
    def __init__(self, events, on_log):
        self._events, self._on_log = events, on_log

    def _log(self, message, **_kwargs):
        self._events.append(message)
        self._on_log()

    debug = info = warning = error = _log

    def get_child(self, _name):
        return self


class PendingCancel:
    def __init__(self):
        self.callbacks = []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def done(self):
        return False

    def result(self):
        return type('Response', (), {'return_code': 0})()


class RecordingCancelClient:
    def __init__(self, events):
        self._events = events
        self.future = PendingCancel()

    def service_is_ready(self):
        return True

    def call_async(self, _request):
        self._events.append(CANCEL)
        return self.future

    def remove_pending_request(self, _future):
        pass


@pytest.fixture()
def node(monkeypatch):
    events, hooks = [], []
    logger = RecordingLogger(events, lambda: [hook() for hook in hooks])
    monkeypatch.setattr(SupervisorNode, 'get_logger', lambda self: logger)
    rclpy.init()
    sup = SupervisorNode()
    sup.trigger_configure()
    real_client, sup._nav_cancel_client = sup._nav_cancel_client, RecordingCancelClient(events)
    try:
        yield sup, events, hooks
    finally:
        hooks.clear()
        sup._nav_cancel_client = real_client
        sup.trigger_cleanup()
        sup.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('watchdog', ['_watchdog', '_explore_watchdog'])
def test_005_R34_nothing_is_logged_before_the_nav_cancel_is_sent(node, watchdog):
    sup, events, _ = node
    getattr(sup, watchdog).arm(time.monotonic() - 60.0)
    events.clear()
    sup._watchdog_tick()
    assert CANCEL in events
    assert events[0] == CANCEL, f'logged before the cancel: {events[:events.index(CANCEL)]}'
    assert any('server lost' in event for event in events[1:]), 'the loss must still be logged (D-20)'


def test_005_R34_an_answered_cancel_closes_the_window_before_logging(node):
    sup, events, hooks = node
    sup._watchdog.arm(time.monotonic() - 60.0)
    sup._watchdog_tick()
    pending = []
    hooks.append(lambda: pending.append(sup._cancel_window.pending))
    sup._nav_cancel_client.future.callbacks[0](sup._nav_cancel_client.future)
    assert pending == [False], 'a slow log must not let the window expire on an answered cancel'
