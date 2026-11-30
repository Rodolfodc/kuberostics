"""paho-mqtt adapter (spec 009b-R05, R10): one code path for paho 1.6.1 (Jazzy image) and 2.1.0 (Lyrical image).

The library VERSION decides the API, not ROS_DISTRO: paho 2.x requires `callback_api_version` in `Client(...)`,
1.6.1 has no `CallbackAPIVersion`, so the adapter passes it when the module has it. It registers no callback (their
signatures differ between the two) and does not use `wait_for_publish`: it starts the network loop thread and
POLLS `is_connected()` and `MQTTMessageInfo.is_published()` against its own deadlines and the cancel event, so a
slow broker never holds the caller beyond `connect_timeout_s` / `publish_timeout_s`. `paho` is imported lazily so
the pure cores run without it.
"""
import threading
import time
from typing import Optional

POLL_S = 0.02


def _import_paho():
    import paho.mqtt.client as mqtt
    return mqtt


def make_client(client_id: str, mqtt=None):
    """A paho Client with a clean MQTT 3.1.1 session, built for whichever paho API is installed."""
    mqtt = mqtt or _import_paho()
    kwargs = {'client_id': client_id, 'protocol': mqtt.MQTTv311}
    if hasattr(mqtt, 'CallbackAPIVersion'):                  # paho 2.x
        kwargs['callback_api_version'] = mqtt.CallbackAPIVersion.VERSION2
    else:                                                    # paho 1.x: the clean session is a constructor argument
        kwargs['clean_session'] = True
    return mqtt.Client(**kwargs)


class MqttPublisher:
    """The publisher of sync_job.run_attempt: connect() -> bool, publish(bytes) -> bool, close()."""

    def __init__(self, host: str, port: int, topic: str, client_id: str, username: str = '', password: str = '',
                 connect_timeout_s: float = 5.0, publish_timeout_s: float = 5.0,
                 cancel: Optional[threading.Event] = None, mqtt=None, clock=time.monotonic, sleep=time.sleep):
        self._host, self._port, self._topic = host, port, topic
        self._client_id, self._username, self._password = client_id, username, password
        self._connect_timeout, self._publish_timeout = connect_timeout_s, publish_timeout_s
        self._cancel = cancel or threading.Event()
        self._mqtt, self._clock, self._sleep = mqtt, clock, sleep
        self._client = None
        self._loop_started = False

    def _wait(self, predicate, timeout_s: float) -> bool:
        end = self._clock() + timeout_s
        while not predicate():
            if self._cancel.is_set() or self._clock() >= end:
                return False
            self._sleep(POLL_S)
        return True

    def connect(self) -> bool:
        mqtt = self._mqtt or _import_paho()
        self._client = make_client(self._client_id, mqtt)
        if self._username:
            self._client.username_pw_set(self._username, self._password or None)
        self._client.connect_async(self._host, self._port)   # never blocks, unlike connect()
        self._client.loop_start()
        self._loop_started = True
        return self._wait(self._client.is_connected, self._connect_timeout)

    def publish(self, payload: bytes) -> bool:
        """QoS 1; True only when the PUBACK arrived within publish_timeout_s and nothing was cancelled."""
        mqtt = self._mqtt or _import_paho()
        info = self._client.publish(self._topic, payload, qos=1)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            return False
        try:
            return self._wait(info.is_published, self._publish_timeout) and info.rc == mqtt.MQTT_ERR_SUCCESS
        except ValueError:                                   # paho 2.x: message not queued (queue size)
            return False

    def close(self) -> None:
        client, self._client = self._client, None
        if client is None:
            return
        try:
            if self._loop_started:
                client.disconnect()
        except Exception:
            pass
        finally:
            try:
                client.loop_stop()
            except Exception:
                pass
