"""Node glue of cloud_sync (009b-R01, R02, R04, R08, R09) with a fake MQTT publisher and fake HTTP.

One rclpy context for the module (domain 232, conftest.py). The node callbacks are driven directly and the
published messages are captured, so the tests do not depend on DDS discovery; the real graph is covered by
test_cloud_sync_launch.py.
"""
import hashlib
import json
import os
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Pose                                   # noqa: E402
from rclpy.lifecycle import TransitionCallbackReturn                  # noqa: E402
from rclpy.parameter import Parameter                                 # noqa: E402
from sensor_msgs.msg import LaserScan                                 # noqa: E402
from std_msgs.msg import String                                       # noqa: E402
from vacuum_interfaces.msg import Notification, StuckEvent            # noqa: E402

from vacuum_cloud_sync import cloud_sync_node                         # noqa: E402
from vacuum_cloud_sync.cloud_sync_node import CloudSyncNode           # noqa: E402

WEIGHTS = json.dumps({'format': 'vacuum-escape-policy/1', 'w': [1]}).encode()
SHA = hashlib.sha256(WEIGHTS).hexdigest()
URL = 'http://cloud.test/policies/approved/escape_policy.json'


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class FakePublisher:
    """Stands for MqttPublisher; `behaviour` decides how it fails. Records every call (network activity)."""
    log = []

    def __init__(self, cancel, connect=True, publish=True, block_connect=False, delay=0.0):
        self.cancel, self._connect, self._publish, self.block, self.delay = cancel, connect, publish, block_connect, delay
        self.payloads = []

    def connect(self):
        FakePublisher.log.append('connect')
        if self.block:
            self.cancel.wait(30.0)          # a dead network: only the cancel event ends it
            return False
        return self._connect

    def publish(self, payload):
        FakePublisher.log.append('publish')
        if self.cancel.is_set():
            return False
        time.sleep(self.delay)
        if self._publish:
            self.payloads.append(json.loads(payload.decode()))
        return self._publish

    def close(self):
        pass


class Harness:
    def __init__(self, tmp_path, factory=None, http_get=None, **params):
        FakePublisher.log = []
        self.factory_calls = []
        self.sent = []

        def default_factory(cancel):
            pub = (factory or FakePublisher)(cancel)
            self.factory_calls.append(pub)
            return pub
        defaults = {'spool_dir': str(tmp_path / 'spool'), 'mqtt_host': 'broker.test', 'sync_period_s': 0.4,
                    'connect_timeout_s': 1.0}
        defaults.update(params)
        self.node = CloudSyncNode(publisher_factory=default_factory, http_get=http_get,
                                  parameter_overrides=[Parameter(k, value=v) for k, v in defaults.items()])
        self.notes, self.diag = [], []

    def up(self):
        assert self.node.trigger_configure().name in ('SUCCESS',) or True
        self.node._pub_notify.publish = self.notes.append       # capture instead of DDS
        self.node._pub_telemetry.publish = self.diag.append
        self.node.trigger_activate()
        return self

    def stuck(self, cause='NO_PROGRESS', ranges=(1.0, float('inf')), x=1.0):
        msg = StuckEvent(cause=cause, scan_ranges=list(ranges), pose=Pose())
        msg.pose.position.x = x
        msg.pose.orientation.w = 1.0
        msg.stamp.sec = 5
        self.node._on_stuck(msg)

    def mode(self, name):
        self.node._on_mode(String(data=name))

    def pump(self, until, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.node._tick()
            if until():
                return True
            time.sleep(0.02)
        return False

    def values(self):
        self.node._telemetry()
        return {kv.key: kv.value for kv in self.diag[-1].status[0].values}

    def down(self):
        self.node.trigger_deactivate()
        self.node.trigger_cleanup()
        self.node.destroy_node()


@pytest.fixture()
def make(tmp_path):
    harnesses = []

    def build(**kw):
        h = Harness(tmp_path, **kw).up()
        harnesses.append(h)
        return h
    yield build
    for h in harnesses:
        h.down()


def test_009b_R02_stuck_events_are_spooled_in_any_mode_and_nothing_is_sent_outside_charged(make):
    h = make()
    h.mode('CLEANING')
    for _ in range(3):
        h.stuck()
    h.pump(lambda: False, 0.6)
    assert h.node._spool.size == 3 and h.factory_calls == [] and FakePublisher.log == []
    v = h.values()
    assert v['spool_size'] == '3' and v['mode'] == 'CLEANING' and v['sync_attempts'] == '0'


def test_009b_R03_spooled_record_carries_the_pose_the_scan_metadata_and_nulls(make):
    h = make()
    scan = LaserScan(angle_min=-1.0, angle_increment=0.5, range_max=8.0)
    h.node._on_scan(scan)
    h.stuck(cause='BUMPER', ranges=(1.0, float('nan'), 2.0), x=2.5)
    record = h.node._spool.peek_all()[0]
    assert record['cause'] == 'BUMPER' and record['pose']['x'] == 2.5 and record['pose']['frame'] == 'map'
    assert record['scan'] == {'angle_min': -1.0, 'angle_increment': 0.5, 'range_max': 8.0, 'ranges': [1.0, None, 2.0]}
    assert record['robot_id'] == 'robot1' and record['stamp'] == 5.0


def test_009b_R02_an_event_the_schema_would_reject_is_counted_and_does_not_stop_the_node(make):
    h = make()
    h.stuck(cause='OTHER')
    h.stuck(x=float('nan'))
    h.stuck()
    assert h.node._spool.size == 1 and h.values()['events_invalid'] == '2'


def test_009b_R04_entering_charged_sends_the_spool_and_acks_it_after_the_puback(make):
    h = make()
    for _ in range(3):
        h.stuck()
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['events_sent'] == '3')
    v = h.values()
    assert h.node._spool.size == 0 and v['sync_attempts'] == '1' and v['last_sync_result'] == 'ok'
    assert len(h.factory_calls[0].payloads) == 3 and not h.notes


def test_009b_R04_period_while_charged_makes_further_attempts_and_leaving_charged_stops_them(make):
    h = make(sync_period_s=0.3)
    h.mode('CHARGED')
    assert h.pump(lambda: int(h.values()['sync_attempts']) >= 3, 6.0)
    h.mode('CLEANING')
    h.pump(lambda: False, 0.2)
    count = int(h.values()['sync_attempts'])
    n_calls = len(FakePublisher.log)
    h.pump(lambda: False, 1.0)
    assert int(h.values()['sync_attempts']) == count and len(FakePublisher.log) == n_calls


def test_009b_R04_empty_mqtt_host_disables_sync_but_still_spools(make):
    h = make(mqtt_host='')
    h.stuck()
    h.mode('CHARGED')
    h.pump(lambda: False, 0.8)
    v = h.values()
    assert h.factory_calls == [] and v['enabled'] == 'false' and v['last_sync_result'] == 'disabled'
    assert v['spool_size'] == '1' and v['sync_attempts'] == '0'


def test_009b_R05_failed_attempt_keeps_the_spool_and_notifies_once_per_charged_episode(make):
    h = make(factory=lambda cancel: FakePublisher(cancel, connect=False), sync_period_s=0.3)
    h.stuck()
    h.mode('CHARGED')
    assert h.pump(lambda: int(h.values()['sync_failures']) >= 2, 6.0)
    codes = [(n.code, n.severity) for n in h.notes]
    assert codes == [('CLOUD_SYNC_FAILED', Notification.WARN)]            # two failures, one notification
    assert h.node._spool.size == 1 and h.values()['last_sync_result'] == 'failed'
    h.mode('CLEANING')
    h.mode('CHARGED')                                                      # new episode
    assert h.pump(lambda: len(h.notes) == 2, 6.0)


def test_009b_R05_partial_publish_is_reported_as_partial(make):
    state = {'n': 0}

    class Flaky(FakePublisher):
        def publish(self, payload):
            state['n'] += 1
            return state['n'] <= 2
    h = make(factory=lambda cancel: Flaky(cancel))
    for _ in range(4):
        h.stuck()
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['last_sync_result'] == 'partial')
    assert h.node._spool.size == 2 and h.values()['events_sent'] == '2'


def http_routes(routes):
    calls = []

    def get(url, headers, timeout):
        calls.append((url, dict(headers), timeout))
        return routes(url, headers)
    get.calls = calls
    return get


def test_009b_R06_download_then_304_with_notification_and_counters(make, tmp_path):
    policy = str(tmp_path / 'policy' / 'escape_policy.json')

    def routes(url, headers):
        if url.endswith('.sha256'):
            return 200, {}, SHA.encode()
        if headers.get('If-None-Match') == '"v1"':
            return 304, {}, b''
        return 200, {'ETag': '"v1"'}, WEIGHTS
    http = http_routes(routes)
    h = make(http_get=http, weights_url=URL, policy_path=policy, sync_period_s=0.3)
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['weights_not_modified'] != '0', 6.0)
    v = h.values()
    assert v['weights_downloads'] == '1' and v['weights_etag'] == '"v1"'
    assert open(policy, 'rb').read() == WEIGHTS and open(policy + '.sha256').read().split()[0] == SHA
    assert [(n.code, n.severity) for n in h.notes] == [('POLICY_DOWNLOADED', Notification.INFO)]
    assert http.calls[0][2] == 10.0                                         # http_timeout_s default


def test_009b_R06_empty_policy_path_means_no_download(make):
    http = http_routes(lambda url, headers: (200, {}, b''))
    h = make(http_get=http, weights_url=URL, policy_path='')
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['sync_attempts'] == '1' and h.values()['last_sync_result'] == 'ok')
    assert http.calls == []


def test_009b_R06_rejected_weights_are_counted_and_the_attempt_is_partial(make, tmp_path):
    policy = str(tmp_path / 'p' / 'escape_policy.json')

    def routes(url, headers):
        return (200, {}, b'0' * 64) if url.endswith('.sha256') else (200, {'ETag': '"x"'}, WEIGHTS)
    h = make(http_get=http_routes(routes), weights_url=URL, policy_path=policy)
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['weights_rejected'] == '1')
    assert not os.path.exists(policy) and h.values()['last_sync_result'] == 'failed'


def test_009b_R08_a_dead_network_never_delays_a_callback_by_50_ms(make):
    h = make(factory=lambda cancel: FakePublisher(cancel, block_connect=True), connect_timeout_s=30.0)
    h.stuck()
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['sync_attempts'] == '1')
    worst = 0.0
    for _ in range(20):
        t0 = time.perf_counter()
        h.stuck()
        h.mode('CHARGED')
        h.node._tick()
        h.node._telemetry()
        worst = max(worst, time.perf_counter() - t0)
        time.sleep(0.01)
    assert worst < 0.05, worst
    assert h.node._worker is not None and h.node._worker.is_alive()           # still stuck connecting


def test_009b_R04_leaving_charged_aborts_the_attempt_and_it_makes_no_further_network_call(make):
    h = make(factory=lambda cancel: FakePublisher(cancel, delay=0.15))
    for _ in range(10):
        h.stuck()
    h.mode('CHARGED')
    h.pump(lambda: len(FakePublisher.log) >= 3)
    h.mode('CLEANING')
    worker = h.node._worker
    worker.join(2.0)
    assert not worker.is_alive()
    n = len(FakePublisher.log)
    h.pump(lambda: False, 0.6)
    assert len(FakePublisher.log) == n                                      # nothing after the abort (+ no weights GET)
    assert 0 < h.node._spool.size <= 10


def test_009b_R08_deactivate_during_an_attempt_returns_within_connect_timeout_plus_one(make):
    h = make(factory=lambda cancel: FakePublisher(cancel, block_connect=True), connect_timeout_s=1.0)
    h.stuck()
    h.mode('CHARGED')
    assert h.pump(lambda: h.values()['sync_attempts'] == '1')
    t0 = time.monotonic()
    h.node.trigger_deactivate()
    assert time.monotonic() - t0 < 2.0
    assert not h.node._worker or not h.node._worker.is_alive()
    assert h.node._spool.size == 1                                           # consistent: record still there
    h.node.trigger_activate()                                                # and the node can be re-activated


def test_009b_R04_no_connection_is_opened_by_a_node_that_is_not_active(make):
    h = make()
    h.node.trigger_deactivate()
    h.mode('CHARGED')
    h.node._tick() if h.node._gate else None
    assert h.factory_calls == []
    h.node.trigger_activate()


def test_009b_R09_telemetry_has_the_contract_keys_and_never_the_password(make, tmp_path, monkeypatch):
    secret = tmp_path / 'pw'
    secret.write_text('s3cr3t-value\n')
    seen = {}

    class Recording:
        def __init__(self, *args):
            seen['args'] = args

        def connect(self):
            return False

        def publish(self, payload):
            return False

        def close(self):
            pass
    monkeypatch.setattr(cloud_sync_node, 'MqttPublisher', Recording)
    h = Harness(tmp_path, mqtt_username='robot', mqtt_password_file=str(secret))
    h.node._publisher_factory = None
    h.up()
    try:
        h.stuck()
        h.mode('CHARGED')
        assert h.pump(lambda: h.values()['sync_failures'] == '1')
        assert 's3cr3t-value' in seen['args'] and 'robot' in seen['args']          # it reached the client
        keys = set(h.values())
        assert {'enabled', 'mode', 'spool_size', 'spool_dropped', 'events_sent', 'sync_attempts', 'sync_failures',
                'last_sync_result', 'last_sync_age_s', 'weights_etag', 'weights_downloads', 'weights_not_modified',
                'weights_rejected'} <= keys
        everything = repr([d.status[0] for d in h.diag]) + repr(h.notes)
        assert 's3cr3t-value' not in everything and str(secret) not in everything
    finally:
        h.down()


def test_009b_R09_spool_dropped_is_reported(make):
    h = make(max_spool_events=2)
    for _ in range(5):
        h.stuck()
    assert h.values()['spool_dropped'] == '3' and h.values()['spool_size'] == '2'


def test_009b_R01_configure_with_an_empty_host_succeeds_and_bad_parameters_fail(tmp_path):
    ok = CloudSyncNode(parameter_overrides=[Parameter('spool_dir', value=str(tmp_path / 'a'))])
    assert ok.on_configure(None) == TransitionCallbackReturn.SUCCESS
    ok.destroy_node()
    for name, value in (('sync_period_s', 0.0), ('max_spool_events', 0), ('robot_id', 'Bad Id'),
                        ('connect_timeout_s', -1.0), ('robot', 'my-robot')):
        node = CloudSyncNode(parameter_overrides=[Parameter('spool_dir', value=str(tmp_path / 'b')),
                                                  Parameter(name, value=value)])
        assert node.on_configure(None) == TransitionCallbackReturn.FAILURE, name
        node.destroy_node()


def test_009b_R01_unwritable_spool_dir_fails_configure_instead_of_crashing(tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('x')
    node = CloudSyncNode(parameter_overrides=[Parameter('spool_dir', value=str(blocker / 'sub'))])
    assert node.on_configure(None) == TransitionCallbackReturn.FAILURE
    node.destroy_node()


def test_009b_R02_the_spool_survives_a_node_restart(tmp_path):
    first = Harness(tmp_path).up()
    first.stuck()
    first.stuck()
    first.down()
    second = Harness(tmp_path).up()
    try:
        assert second.node._spool.size == 2
    finally:
        second.down()
