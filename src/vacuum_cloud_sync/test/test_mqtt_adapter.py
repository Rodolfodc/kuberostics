"""009b-R10: one adapter for paho 1.6.1 and 2.1.0, chosen by the library, not by ROS_DISTRO. Fake modules model both
APIs; the tests with the real library FAIL (not skip) when paho is missing, because it is an exec_depend and a skip
would make R10 pass vacuously on an image without it."""
import os
import threading
import time

import pytest

from vacuum_cloud_sync import mqtt_adapter
from vacuum_cloud_sync.mqtt_adapter import MqttPublisher, make_client


class Info:
    def __init__(self, rc=0, published_after=0):
        self.rc, self._polls, self._after = rc, 0, published_after

    def is_published(self):
        self._polls += 1
        return self._polls > self._after


def fake_module(v2: bool):
    """A stand-in for paho.mqtt.client; v2=True requires callback_api_version like paho 2.x, v2=False rejects it."""
    class Client:
        instances = []

        def __init__(self, *args, **kwargs):
            if v2:
                assert kwargs.get('callback_api_version') == 'V2' and not args, kwargs
            else:
                assert 'callback_api_version' not in kwargs, kwargs
            self.kwargs, self.calls, self.connected_after = kwargs, [], 0
            self.publish_info, self.polls = Info(), 0
            Client.instances.append(self)

        def username_pw_set(self, user, password=None):
            self.calls.append(('auth', user, password))

        def connect_async(self, host, port):
            self.calls.append(('connect_async', host, port))

        def loop_start(self):
            self.calls.append('loop_start')

        def loop_stop(self):
            self.calls.append('loop_stop')

        def disconnect(self):
            self.calls.append('disconnect')

        def is_connected(self):
            self.polls += 1
            return self.polls > self.connected_after

        def publish(self, topic, payload, qos=0):
            self.calls.append(('publish', topic, payload, qos))
            return self.publish_info

    module = type('paho_mqtt_client', (), {})
    module.Client, module.MQTTv311, module.MQTT_ERR_SUCCESS = Client, 4, 0
    if v2:
        module.CallbackAPIVersion = type('CAV', (), {'VERSION2': 'V2'})
    return module


@pytest.mark.parametrize('v2', [False, True])
def test_009b_R10_client_is_built_for_the_api_the_library_has(v2):
    module = fake_module(v2)
    client = make_client('robot1-sync', mqtt=module)
    assert client.kwargs['client_id'] == 'robot1-sync' and client.kwargs['protocol'] == 4
    assert ('clean_session' in client.kwargs) == (not v2)


def test_009b_R10_the_choice_does_not_read_ros_distro(monkeypatch):
    for distro in ('jazzy', 'lyrical', None):
        if distro:
            monkeypatch.setenv('ROS_DISTRO', distro)
        else:
            monkeypatch.delenv('ROS_DISTRO', raising=False)
        make_client('c', mqtt=fake_module(True))
        make_client('c', mqtt=fake_module(False))
    import inspect
    assert 'ROS_DISTRO' not in inspect.getsource(mqtt_adapter).replace('not ROS_DISTRO', '').replace('ROS_DISTRO,', '')


@pytest.mark.parametrize('v2', [False, True])
def test_009b_R05_connect_publish_qos1_and_close(v2):
    module = fake_module(v2)
    pub = MqttPublisher('h', 1883, 'vacuum/robot1/stuck/v1', 'cid', 'user', 'pw', 1.0, 1.0, mqtt=module,
                        sleep=lambda s: None)
    client_calls = lambda: module.Client.instances[-1].calls
    assert pub.connect() is True
    assert pub.publish(b'{}') is True
    pub.close()
    calls = client_calls()
    assert ('auth', 'user', 'pw') in calls and ('connect_async', 'h', 1883) in calls
    assert ('publish', 'vacuum/robot1/stuck/v1', b'{}', 1) in calls
    assert calls.index('loop_start') < calls.index(('publish', 'vacuum/robot1/stuck/v1', b'{}', 1)) < calls.index('loop_stop')
    assert 'disconnect' in calls


def test_009b_R05_no_credentials_means_no_auth_call():
    module = fake_module(True)
    pub = MqttPublisher('h', 1883, 't', 'cid', mqtt=module, sleep=lambda s: None)
    pub.connect()
    assert not any(isinstance(c, tuple) and c[0] == 'auth' for c in module.Client.instances[-1].calls)


def test_009b_R05_connect_timeout_returns_false_after_about_the_timeout():
    module = fake_module(True)
    pub = MqttPublisher('h', 1883, 't', 'cid', connect_timeout_s=0.2, mqtt=module)
    module.Client.connected_after = None
    original = module.Client.is_connected
    module.Client.is_connected = lambda self: False
    t0 = time.monotonic()
    assert pub.connect() is False
    assert 0.15 <= time.monotonic() - t0 < 1.0
    module.Client.is_connected = original
    pub.close()                                           # closes the loop it started, no exception


def test_009b_R05_no_puback_within_the_timeout_is_a_failure():
    module = fake_module(True)
    pub = MqttPublisher('h', 1883, 't', 'cid', publish_timeout_s=0.2, mqtt=module)
    pub.connect()
    module.Client.instances[-1].publish_info = Info(published_after=10 ** 9)
    t0 = time.monotonic()
    assert pub.publish(b'x') is False
    assert time.monotonic() - t0 < 1.0


def test_009b_R05_publish_rc_error_and_queue_error_are_failures():
    module = fake_module(True)
    pub = MqttPublisher('h', 1883, 't', 'cid', mqtt=module, sleep=lambda s: None)
    pub.connect()
    client = module.Client.instances[-1]
    client.publish_info = Info(rc=4)
    assert pub.publish(b'x') is False

    class Raising(Info):
        def is_published(self):
            raise ValueError('Message is not queued due to ERR_QUEUE_SIZE')
    client.publish_info = Raising()
    assert pub.publish(b'x') is False


def test_009b_R08_cancel_interrupts_the_wait_for_the_connection_and_the_puback():
    module = fake_module(True)
    cancel = threading.Event()
    pub = MqttPublisher('h', 1883, 't', 'cid', connect_timeout_s=30.0, publish_timeout_s=30.0, cancel=cancel,
                        mqtt=module)
    module.Client.is_connected = lambda self: False
    threading.Timer(0.1, cancel.set).start()
    t0 = time.monotonic()
    assert pub.connect() is False
    assert time.monotonic() - t0 < 2.0


def test_009b_R05_close_without_connect_is_harmless():
    MqttPublisher('h', 1883, 't', 'cid', mqtt=fake_module(True)).close()


# ---- the real library (Jazzy image: 1.6.1, Lyrical image: 2.1.0) ----

def test_009b_R10_real_paho_is_installed_and_has_what_the_adapter_uses():
    import paho.mqtt.client as mqtt                       # ImportError fails the test on purpose
    for name in ('Client', 'MQTTv311', 'MQTT_ERR_SUCCESS', 'MQTTMessageInfo'):
        assert hasattr(mqtt, name), name
    assert hasattr(mqtt.MQTTMessageInfo, 'is_published')
    for name in ('connect_async', 'loop_start', 'loop_stop', 'is_connected', 'publish', 'disconnect',
                 'username_pw_set'):
        assert hasattr(mqtt.Client, name), name


def test_009b_R10_real_paho_client_is_built_whatever_its_version():
    import paho.mqtt.client as mqtt
    client = make_client('vacuum-test')
    assert isinstance(client, mqtt.Client)
    assert client.is_connected() is False


def test_009b_R10_real_paho_connect_to_a_closed_port_times_out_or_fails_without_hanging():
    pub = MqttPublisher('127.0.0.1', 1, 'vacuum/robot1/stuck/v1', 'vacuum-test', connect_timeout_s=0.5)
    t0 = time.monotonic()
    assert pub.connect() is False
    pub.close()
    assert time.monotonic() - t0 < 3.0


class TinyBroker:
    """A minimal MQTT 3.1.1 broker on localhost: CONNACK, PUBACK for QoS 1 (optionally withheld), PINGRESP."""

    def __init__(self, ack=True):
        import socket
        self.ack, self.received = ack, []
        self.server = socket.socket()
        self.server.bind(('127.0.0.1', 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    @staticmethod
    def _read(conn, n):
        data = b''
        while len(data) < n:
            chunk = conn.recv(n - len(data))
            if not chunk:
                raise EOFError
            data += chunk
        return data

    def _serve(self):
        try:
            conn, _ = self.server.accept()
            while True:
                first = self._read(conn, 1)[0]
                length, shift = 0, 0
                while True:
                    byte = self._read(conn, 1)[0]
                    length |= (byte & 0x7F) << shift
                    shift += 7
                    if not byte & 0x80:
                        break
                body = self._read(conn, length)
                kind = first >> 4
                if kind == 1:
                    conn.sendall(b'\x20\x02\x00\x00')
                elif kind == 3:
                    topic_len = int.from_bytes(body[:2], 'big')
                    topic = body[2:2 + topic_len].decode()
                    pid = body[2 + topic_len:4 + topic_len]
                    self.received.append((topic, body[4 + topic_len:], (first >> 1) & 3))
                    if self.ack:
                        conn.sendall(b'\x40\x02' + pid)
                elif kind == 12:
                    conn.sendall(b'\xd0\x00')
                elif kind == 14:
                    return
        except (EOFError, OSError):
            pass

    def close(self):
        self.server.close()


def test_009b_R10_real_paho_publishes_qos1_and_sees_the_puback_from_a_tiny_broker():
    broker = TinyBroker()
    pub = MqttPublisher('127.0.0.1', broker.port, 'vacuum/robot1/stuck/v1', 'vacuum-test', connect_timeout_s=5.0,
                        publish_timeout_s=5.0)
    try:
        assert pub.connect() is True
        assert pub.publish(b'{"a": 1}') is True and pub.publish(b'{"b": 2}') is True
    finally:
        pub.close()
        broker.close()
    assert broker.received == [('vacuum/robot1/stuck/v1', b'{"a": 1}', 1), ('vacuum/robot1/stuck/v1', b'{"b": 2}', 1)]


def test_009b_R05_real_paho_without_a_puback_is_a_failure_after_the_timeout():
    broker = TinyBroker(ack=False)
    pub = MqttPublisher('127.0.0.1', broker.port, 'vacuum/robot1/stuck/v1', 'vacuum-test', connect_timeout_s=5.0,
                        publish_timeout_s=0.5)
    try:
        assert pub.connect() is True
        t0 = time.monotonic()
        assert pub.publish(b'{}') is False
        assert 0.4 <= time.monotonic() - t0 < 3.0
    finally:
        pub.close()
        broker.close()
