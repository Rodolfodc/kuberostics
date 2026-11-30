"""`cloud_sync` LifecycleNode (spec 009b): thin glue over the cores of this package.

Service node (Art. III.4): it publishes no motion and exposes nothing to escape_server (D-32: the weights go to
`policy_path` as files). It records every StuckEvent in the spool and, only while the mode is CHARGED, runs one
sync attempt (publish the spool over MQTT QoS 1, then GET the approved weights) on a WORKER THREAD, so a slow or
absent network never delays a ROS callback and the robot cleans without the cloud (Art. VII).
"""
import os
import threading
import time
from typing import Callable, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
# RCLError is not re-exported by a public rclpy module on Jazzy; this path works on Jazzy and Lyrical.
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vacuum_interfaces.msg import Notification, StuckEvent

from vacuum_cloud_sync.mqtt_adapter import MqttPublisher
from vacuum_cloud_sync.paths import resolve_policy_path, resolve_spool_dir
from vacuum_cloud_sync.payload import event_record, valid_robot, valid_robot_id, yaw_from_quaternion
from vacuum_cloud_sync.spool import Spool
from vacuum_cloud_sync.sync_gate import SyncGate
from vacuum_cloud_sync.sync_job import CANCELLED, FAILED, OK, PARTIAL, AttemptResult, run_attempt
from vacuum_cloud_sync.weights import DOWNLOADED, NOT_MODIFIED, REJECTED, WeightsFetcher, urllib_get

QOS_IA368II = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
TICK_S = 0.5


def read_secret(path: str) -> str:
    """Contents of a password file, stripped; '' when unset or unreadable. Never logged (009b-R09)."""
    if not path:
        return ''
    try:
        with open(os.path.expanduser(path), encoding='utf-8') as handle:
            return handle.read().strip()
    except OSError:
        return ''


class CloudSyncNode(LifecycleNode):
    def __init__(self, node_name: str = 'cloud_sync', publisher_factory: Optional[Callable] = None,
                 http_get: Optional[Callable] = None, **kwargs):
        """`publisher_factory(cancel_event)` and `http_get` are injected by the tests (fake broker and HTTP)."""
        super().__init__(node_name, **kwargs)
        # Defaults and meaning: specs/000-system/contracts/topics.yaml (parameters: cloud_sync).
        for name, default in (
                ('robot_id', 'robot1'), ('robot', 'myrobot'), ('stuck_topic', '/myRobot/stuck'),
                ('mode_topic', '/myRobot/behaviour/mode'), ('scan_topic', '/scan'), ('spool_dir', ''),
                ('max_spool_events', 500), ('mqtt_host', ''), ('mqtt_port', 1883), ('mqtt_username', ''),
                ('mqtt_password_file', ''), ('sync_period_s', 60.0), ('connect_timeout_s', 5.0),
                ('publish_timeout_s', 5.0), ('weights_url', ''), ('http_timeout_s', 10.0), ('policy_path', ''),
                ('telemetry_rate_hz', 1.0)):
            self.declare_parameter(name, default)
        self._publisher_factory = publisher_factory
        self._http_get = http_get or urllib_get
        self._active = False
        self._spool = None
        self._gate = None
        self._scan_meta = None
        self._mode = ''
        self._worker: Optional[threading.Thread] = None
        self._cancel = threading.Event()
        self._done: Optional[AttemptResult] = None
        self._done_lock = threading.Lock()
        self._notified_episode = 0
        self._reset_counters()

    def _reset_counters(self) -> None:
        self._c = {'events_sent': 0, 'events_invalid': 0, 'sync_attempts': 0, 'sync_failures': 0,
                   'weights_downloads': 0, 'weights_not_modified': 0, 'weights_rejected': 0}
        self._last_result = 'none'
        self._last_done_at: Optional[float] = None
        self._etag = ''

    def _param(self, name):
        return self.get_parameter(name).value

    # ---- lifecycle ----

    def on_configure(self, state) -> TransitionCallbackReturn:
        log = self.get_logger()
        try:
            self._check_parameters()
            self._spool = Spool(os.path.join(resolve_spool_dir(self._param('spool_dir')), 'stuck_spool.jsonl'),
                                int(self._param('max_spool_events')), logger=log.warning)
        except (ValueError, OSError) as error:
            log.error(f'configure failed: {error}')
            return TransitionCallbackReturn.FAILURE
        self._reset_counters()
        self._notified_episode = 0
        self._pub_notify = self.create_lifecycle_publisher(Notification, '/myRobot/notifications', 10)
        self._pub_telemetry = self.create_lifecycle_publisher(
            DiagnosticArray, '/myRobot/telemetry/cloud_sync', 10)
        self._sub_stuck = self.create_subscription(StuckEvent, self._param('stuck_topic'), self._on_stuck, 10)
        self._sub_mode = self.create_subscription(String, self._param('mode_topic'), self._on_mode, QOS_IA368II)
        self._sub_scan = self.create_subscription(LaserScan, self._param('scan_topic'), self._on_scan,
                                                  qos_profile_sensor_data)
        enabled = bool(self._param('mqtt_host'))
        log.info(f"configured: sync {'enabled' if enabled else 'disabled (mqtt_host is empty)'}, "
                 f'spool {self._spool.size} record(s)')
        return TransitionCallbackReturn.SUCCESS

    def _check_parameters(self) -> None:
        if not valid_robot_id(self._param('robot_id')):
            raise ValueError('robot_id must match ^[a-z0-9_-]{1,32}$')
        if not valid_robot(self._param('robot')):
            raise ValueError('robot must match ^[a-z0-9_]{1,32}$')
        if int(self._param('max_spool_events')) < 1:
            raise ValueError('max_spool_events must be >= 1')
        for name in ('sync_period_s', 'connect_timeout_s', 'publish_timeout_s', 'http_timeout_s',
                     'telemetry_rate_hz'):
            if not float(self._param(name)) > 0.0:
                raise ValueError(f'{name} must be > 0')

    def on_activate(self, state) -> TransitionCallbackReturn:
        super().on_activate(state)
        self._gate = SyncGate(float(self._param('sync_period_s')), enabled=bool(self._param('mqtt_host')))
        self._active = True
        self._timer_tick = self.create_timer(TICK_S, self._tick)
        self._timer_telemetry = self.create_timer(1.0 / float(self._param('telemetry_rate_hz')), self._telemetry)
        self.get_logger().info('activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state) -> TransitionCallbackReturn:
        self._active = False
        self.destroy_timer(self._timer_tick)
        self.destroy_timer(self._timer_telemetry)
        self._stop_worker()
        super().on_deactivate(state)
        self.get_logger().info('deactivated')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state) -> TransitionCallbackReturn:
        for sub in (self._sub_stuck, self._sub_mode, self._sub_scan):
            self.destroy_subscription(sub)
        self.destroy_publisher(self._pub_notify)
        self.destroy_publisher(self._pub_telemetry)
        self._spool = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state) -> TransitionCallbackReturn:
        self._active = False
        self._stop_worker()
        return TransitionCallbackReturn.SUCCESS

    def _stop_worker(self) -> None:
        """Abort a running attempt (R08): it makes no further network call and returns within connect_timeout_s + 1."""
        self._cancel.set()
        worker = self._worker
        if worker is not None and worker.is_alive():
            worker.join(timeout=float(self._param('connect_timeout_s')) + 1.0)
            if worker.is_alive():
                self.get_logger().warning('sync worker did not stop in time; it is a daemon thread and will end alone')
        self._worker = None

    # ---- inputs (executor thread) ----

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_meta = {'angle_min': msg.angle_min, 'angle_increment': msg.angle_increment,
                           'range_max': msg.range_max}

    def _on_stuck(self, msg: StuckEvent) -> None:
        if not self._active:
            return
        pose = msg.pose
        try:
            record = event_record(
                stamp_s=msg.stamp.sec + msg.stamp.nanosec * 1e-9, cause=msg.cause,
                pose=(pose.position.x, pose.position.y, yaw_from_quaternion(
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)),
                frame='map', scan_meta=self._scan_meta, ranges=list(msg.scan_ranges),
                robot_id=self._param('robot_id'), robot=self._param('robot'), spooled_at=time.time())
            dropped = self._spool.append(record)
        except ValueError as error:                      # an event the schema would reject: counted, not fatal
            self._c['events_invalid'] += 1
            self.get_logger().warning(f'stuck event not spooled: {error}')
            return
        except OSError as error:
            self.get_logger().error(f'spool write failed: {error}')
            return
        self.get_logger().info(f"stuck event {record['event_id'][:8]} spooled ({msg.cause}), "
                               f'{self._spool.size} waiting' + (f', dropped {dropped}' if dropped else ''))

    def _on_mode(self, msg: String) -> None:
        if not self._active:
            return
        self._mode = msg.data
        action = self._gate.on_mode(msg.data, time.monotonic())
        if msg.data != 'CHARGED' and action == 'cancel':
            self.get_logger().info(f'mode {msg.data}: aborting the sync attempt')
            self._cancel.set()
        elif action == 'start':
            self._start_attempt()

    def _tick(self) -> None:
        self._harvest()
        if self._active and self._gate.tick(time.monotonic()) == 'start':
            self._start_attempt()

    # ---- the attempt ----

    def _start_attempt(self) -> None:
        self._cancel = cancel = threading.Event()
        self._gate.attempt_started(time.monotonic())
        self._c['sync_attempts'] += 1
        self._worker = threading.Thread(target=self._work, args=(cancel,), name='cloud_sync_attempt', daemon=True)
        self.get_logger().info(f'sync attempt {self._c["sync_attempts"]} started')
        self._worker.start()

    def _work(self, cancel: threading.Event) -> None:
        """Worker thread: no ROS calls, only the cores; the result is picked up by the executor (_harvest)."""
        try:
            publisher = self._make_publisher(cancel)
            url, path = self._param('weights_url'), self._param('policy_path')
            fetcher = (WeightsFetcher(self._http_get, resolve_policy_path(path), float(self._param('http_timeout_s')),
                                      cancel=cancel) if url and path else None)
            result = run_attempt(self._spool, publisher, fetcher, url if fetcher else '', cancel)
        except Exception as error:                       # never let a worker die silently
            result = AttemptResult(FAILED, publish_error=f'{type(error).__name__}: {error}')
        with self._done_lock:
            self._done = result

    def _make_publisher(self, cancel: threading.Event):
        if self._publisher_factory:
            return self._publisher_factory(cancel)
        robot_id = self._param('robot_id')
        return MqttPublisher(
            self._param('mqtt_host'), int(self._param('mqtt_port')), f'vacuum/{robot_id}/stuck/v1',
            f'vacuum-{robot_id}-sync', self._param('mqtt_username'), read_secret(self._param('mqtt_password_file')),
            float(self._param('connect_timeout_s')), float(self._param('publish_timeout_s')), cancel)

    def _harvest(self) -> None:
        with self._done_lock:
            result, self._done = self._done, None
        if result is None:
            return
        if self._gate is not None:
            self._gate.attempt_finished(time.monotonic())
        self._worker = None
        self._c['events_sent'] += result.sent
        if result.weights == NOT_MODIFIED:
            self._c['weights_not_modified'] += 1
        elif result.weights == REJECTED:
            self._c['weights_rejected'] += 1
        elif result.weights == DOWNLOADED:
            self._c['weights_downloads'] += 1
            self._etag = (result.etag or '')[:12]
        log = self.get_logger()
        if result.result == CANCELLED:
            log.info(f'sync attempt cancelled after {result.sent} record(s)')
            return
        self._last_result, self._last_done_at = result.result, time.monotonic()
        log.info(f'sync attempt {result.result}: sent {result.sent}, weights {result.weights}'
                 + (f' ({result.weights_reason})' if result.weights_reason else '')
                 + (f', {result.publish_error}' if result.publish_error else ''))
        if result.weights == DOWNLOADED:
            self._notify(Notification.INFO, 'POLICY_DOWNLOADED', 'new escape policy weights downloaded')
        if result.result in (FAILED, PARTIAL):
            self._c['sync_failures'] += 1
            if self._gate is not None and self._notified_episode != self._gate.episode:
                self._notified_episode = self._gate.episode
                self._notify(Notification.WARN, 'CLOUD_SYNC_FAILED', 'cloud sync failed; the spool is kept')

    def _notify(self, severity: int, code: str, text: str) -> None:
        msg = Notification(severity=severity, source=self.get_name(), code=code, text=text)
        msg.stamp = self.get_clock().now().to_msg()
        self._pub_notify.publish(msg)

    def _telemetry(self) -> None:
        enabled = bool(self._param('mqtt_host'))
        age = -1.0 if self._last_done_at is None else time.monotonic() - self._last_done_at
        values = {
            'enabled': str(enabled).lower(), 'mode': self._mode or 'none', 'spool_size': self._spool.size,
            'spool_dropped': self._spool.dropped, 'events_sent': self._c['events_sent'],
            'events_invalid': self._c['events_invalid'], 'sync_attempts': self._c['sync_attempts'],
            'sync_failures': self._c['sync_failures'],
            'last_sync_result': self._last_result if enabled else 'disabled',
            'last_sync_age_s': f'{age:.1f}', 'weights_etag': self._etag,
            'weights_downloads': self._c['weights_downloads'], 'weights_not_modified': self._c['weights_not_modified'],
            'weights_rejected': self._c['weights_rejected']}
        status = DiagnosticStatus(name=self.get_name(), hardware_id='vacuum', level=DiagnosticStatus.OK,
                                  message='syncing' if enabled else 'disabled',
                                  values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self._pub_telemetry.publish(array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CloudSyncNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node._stop_worker()
            node.destroy_node()
        except RCLError:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
