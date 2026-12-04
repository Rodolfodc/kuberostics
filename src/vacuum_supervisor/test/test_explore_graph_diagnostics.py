"""Pure tests of the explore graph snapshot and its throttle (T1307, 005-R45); fake graph callables, no ROS."""
from vacuum_supervisor.explore_client_keeper import GAVE_UP, READY, WAITING
from vacuum_supervisor.explore_graph_diagnostics import ExploreGraphDiagnostics, build_snapshot

ACTION = '/myRobot/explore'


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m): self.lines.append(('info', m))
    def error(self, m): self.lines.append(('error', m))
    def warning(self, m): self.lines.append(('warning', m))


def test_005_R45_snapshot_lists_endpoints_and_services():
    pubs = {f'{ACTION}/_action/status': ['/exploration_server'], f'{ACTION}/_action/feedback': ['/exploration_server']}
    subs = {f'{ACTION}/_action/status': ['/supervisor'], f'{ACTION}/_action/feedback': []}
    services = [f'{ACTION}/_action/send_goal', f'{ACTION}/_action/cancel_goal']
    line = build_snapshot(ACTION, lambda: False, lambda t: pubs[t], lambda t: subs[t], lambda: services)
    assert 'server_is_ready=False' in line
    assert '_action/status pubs=1[/exploration_server] subs=1[/supervisor]' in line
    assert '_action/feedback pubs=1[/exploration_server] subs=0[]' in line
    assert 'send_goal=yes cancel_goal=yes get_result=no' in line
    assert '\n' not in line


def test_005_R45_snapshot_of_an_empty_graph():
    line = build_snapshot(ACTION + '/', lambda: False, lambda t: [], lambda t: [], lambda: [])
    assert 'pubs=0[] subs=0[]' in line
    assert 'send_goal=no cancel_goal=no get_result=no' in line


def test_005_R45_snapshot_survives_failing_queries():
    def boom(*_):
        raise RuntimeError('graph gone')
    line = build_snapshot(ACTION, boom, boom, boom, boom)
    assert 'server_is_ready=query failed (RuntimeError: graph gone)' in line
    assert 'pubs=query failed (RuntimeError: graph gone)' in line
    assert 'services query failed (RuntimeError: graph gone)' in line


def make(period=5.0):
    log = Log()
    calls = []

    def snap():
        calls.append(1)
        return 'G'
    return ExploreGraphDiagnostics(snap, log, period), log, calls


def test_005_R45_logs_first_poll_recreation_and_ready_with_the_graph():
    diag, log, _ = make()
    diag.on_poll(WAITING, 0, 100.0)
    diag.on_poll(WAITING, 0, 102.0)                       # nothing new
    diag.on_poll(WAITING, 1, 110.0)                       # recreation
    diag.on_poll(READY, 0, 130.0)
    assert [lv for lv, _ in log.lines] == ['info', 'info', 'info']
    assert log.lines[0][1] == 'explore server not ready (first poll); graph: G'
    assert log.lines[1][1] == 'explore client recreation #1 after 10 s; graph: G'
    assert log.lines[2][1] == 'explore server became ready after 30 s; graph: G'


def test_005_R45_ready_without_a_previous_wait_logs_nothing():
    diag, log, _ = make()
    diag.on_poll(READY, 0, 1.0)
    assert log.lines == []


def test_005_R45_giving_up_is_an_error_with_the_graph():
    diag, log, _ = make()
    diag.on_poll(WAITING, 0, 0.0)
    diag.on_poll(GAVE_UP, 0, 70.0)
    assert log.lines[-1][0] == 'error' and 'giving up' in log.lines[-1][1] and 'graph: G' in log.lines[-1][1]


def test_005_R45_at_most_one_snapshot_per_period():
    diag, log, calls = make(period=5.0)
    diag.on_poll(WAITING, 0, 0.0)
    diag.on_poll(READY, 0, 2.0)                           # inside the window: line kept, graph suppressed
    assert len(calls) == 1
    assert 'became ready after 2 s' in log.lines[-1][1] and 'throttled' in log.lines[-1][1]
    diag.on_poll(WAITING, 0, 7.0)                         # 7 s after the last snapshot: allowed again
    assert len(calls) == 2


def test_005_R45_a_failing_snapshot_never_raises():
    log = Log()

    def snap():
        raise ValueError('x')
    diag = ExploreGraphDiagnostics(snap, log)
    diag.on_poll(WAITING, 0, 0.0)
    assert any(lv == 'error' and 'ValueError' in m for lv, m in log.lines)
