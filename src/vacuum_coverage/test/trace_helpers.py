"""DEBUG ONLY (branch debug/jazzy-trace): test-side tracing, active with VACUUM_TRACE=1. Writes
$VACUUM_TRACE_DIR/test.trace and prints the last lines of every *.trace file when a test fails."""
import contextlib
import glob
import os

from vacuum_coverage.node_support import Tracer, _NullTracer

_tracer = None


def test_tracer():
    global _tracer
    if _tracer is None:
        if os.environ.get('VACUUM_TRACE') == '1':
            _tracer = Tracer('test', os.environ.get('VACUUM_TRACE_DIR') or '/tmp/vacuum_trace')
        else:
            _tracer = _NullTracer()
    return _tracer


def step(point, **values):
    test_tracer().event('STEP ' + point, **values)


def launch_trace_env():
    """Environment actions for the launched nodes (launch_testing restores os.environ after the description)."""
    from launch.actions import SetEnvironmentVariable
    return [SetEnvironmentVariable(k, os.environ[k]) for k in ('VACUUM_TRACE', 'VACUUM_TRACE_DIR')
            if k in os.environ]


def tail_report(lines=30):
    directory = os.environ.get('VACUUM_TRACE_DIR')
    parts = []
    for path in sorted(glob.glob(os.path.join(directory, '*.trace'))) if directory else []:
        with open(path) as f:
            tail = f.read().splitlines()[-lines:]
        parts.append(f'===== last {len(tail)} lines of {os.path.basename(path)}\n' + '\n'.join(tail))
    return '\n'.join(parts)


@contextlib.contextmanager
def dump_on_failure(name):
    step('test begin', test=name)
    try:
        yield
    except BaseException as exc:
        step('test FAILED', test=name, error=f'{type(exc).__name__}: {str(exc)[:200]}')
        print('TRACE TAILS AFTER FAILURE\n' + tail_report(), flush=True)
        raise
    step('test passed', test=name)
