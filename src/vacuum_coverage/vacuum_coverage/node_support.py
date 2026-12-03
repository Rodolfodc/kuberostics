"""ROS glue shared by the real stuck_detector and escape_server nodes (spec 005-R26, R27): QoS profiles of the
contract, telemetry message, the redundant-transition guard and a resilient spin. No decisions here."""
import contextlib
import faulthandler
import functools
import os
import sys
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# profiles of specs/000-system/contracts/topics.yaml
QOS_IA368II = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
QOS_DEFAULT = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
# subscriber side of /scan: contract profile `default` (reliable); a best-effort subscriber would also match a
# best-effort publisher, so this is the stricter one and matches the 2025S2 bridge on both distros.
QOS_SCAN = QOS_DEFAULT


def build_diagnostics(node, message: str, values: dict, level=DiagnosticStatus.OK) -> DiagnosticArray:
    status = DiagnosticStatus(
        name=node.get_name(), hardware_id='vacuum', level=level, message=message,
        values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
    array = DiagnosticArray(status=[status])
    array.header.stamp = node.get_clock().now().to_msg()
    return array


def guarded_change_state(node, parent_call, request, response):
    """A redundant or impossible lifecycle transition answers success=false instead of raising out of the service
    callback (Jazzy's rclpy raises, which used to end the process; same guard as coverage_server)."""
    try:
        with _TRACER.span('change_state service', request=request.transition.id):
            return parent_call(request, response)
    except Exception as exc:  # noqa: BLE001
        node.get_logger().warning(f'transition {request.transition.id} refused: {type(exc).__name__}')
        response.success = False
        return response


# ---- DEBUG ONLY (branch debug/jazzy-trace): diagnostic tracing, active only with VACUUM_TRACE=1 ----
class _NullTracer:
    enabled = False

    def event(self, point, **values):
        pass

    def span(self, point, **values):
        return contextlib.nullcontext()

    def timed_log(self, logger, message):
        logger.info(message)

    def start_background(self, executor=None):
        pass


class Tracer:
    """Appends monotonic-timestamped lines to $VACUUM_TRACE_DIR/<name>.trace (flushed per line), mirrors them to
    the node logger when one is attached, runs a 1 s heartbeat and a faulthandler stack watchdog."""
    WATCHDOG_S = 20

    def __init__(self, name, directory):
        os.makedirs(directory, exist_ok=True)
        self.name, self.directory = name, directory
        self._file = open(os.path.join(directory, f'{name}.trace'), 'a', buffering=1)
        self._stacks = open(os.path.join(directory, f'{name}.stacks'), 'a', buffering=1)
        self._lock = threading.Lock()
        self.logger = None
        self._first_log_done = False

    def event(self, point, **values):
        line = '%.6f [%s] %s %s' % (
            time.monotonic(), threading.current_thread().name, point,
            ' '.join(f'{k}={v!r}' for k, v in values.items()))
        with self._lock:
            self._file.write(line + '\n')
            self._file.flush()
        if self.logger is not None and self._first_log_done:
            self.logger.info('TRACE ' + line)

    @contextlib.contextmanager
    def span(self, point, **values):
        t0 = time.monotonic()
        self.event(point + ' ENTER', **values)
        try:
            yield
        except BaseException as exc:
            self.event(point + ' RAISED', error=f'{type(exc).__name__}: {exc}', dt=round(time.monotonic() - t0, 4))
            raise
        self.event(point + ' EXIT', dt=round(time.monotonic() - t0, 4))

    def timed_log(self, logger, message):
        """A log call with its duration; the first one is the suspect (rclpy caller lookup)."""
        label = 'first_log_call' if not self._first_log_done else 'log_call'
        with self.span(label, message=message[:80]):
            logger.info(message)
        self._first_log_done = True

    def _thread_cpu(self):
        """Per-thread CPU seconds from /proc (utime+stime), keyed by thread name, plus process CPU time."""
        ticks, out = os.sysconf('SC_CLK_TCK'), {}
        for tid in os.listdir('/proc/self/task'):
            try:
                with open(f'/proc/self/task/{tid}/stat') as f:
                    stat = f.read()
                comm = stat[stat.index('(') + 1:stat.rindex(')')]
                fields = stat[stat.rindex(')') + 2:].split()
                out[f'{comm}/{tid}'] = round((int(fields[11]) + int(fields[12])) / ticks, 2)
            except (OSError, ValueError, IndexError):
                pass
        return out

    def _heartbeat(self, executor):
        while True:
            time.sleep(1.0)
            pending = getattr(executor, '_tasks', None) if executor is not None else None
            self.event('heartbeat', process_cpu_s=round(time.process_time(), 2),
                       pending_tasks=None if pending is None else len(pending),
                       threads=threading.active_count(), thread_cpu_s=self._thread_cpu())

    def start_background(self, executor=None):
        faulthandler.dump_traceback_later(self.WATCHDOG_S, repeat=True, file=self._stacks)
        threading.Thread(target=self._heartbeat, args=(executor,), name='trace_heartbeat', daemon=True).start()
        self.event('background started', watchdog_s=self.WATCHDOG_S)


_TRACER = _NullTracer()


def init_tracer(name):
    """Called first in main(); a no-op unless VACUUM_TRACE=1."""
    global _TRACER
    if os.environ.get('VACUUM_TRACE') == '1':
        directory = os.environ.get('VACUUM_TRACE_DIR') or '/tmp/vacuum_trace'
        _TRACER = Tracer(name, directory)
        _TRACER.event('main start', pid=os.getpid(), python=sys.version.split()[0])
    return _TRACER


def get_tracer():
    return _TRACER


def traced(point):
    """Method decorator: entry (with arguments) and exit (with duration) of a lifecycle or service handler."""
    def decorate(func):
        @functools.wraps(func)
        def wrapper(*args, **kwargs):
            with _TRACER.span(point, args=repr([getattr(a, 'request', a) for a in args[1:]])[:300]):
                return func(*args, **kwargs)
        return wrapper
    return decorate
