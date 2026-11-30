"""Conformance rows about logs and explicit errors: C21 (log lines of the runs), C22 (a missing dependency is named in
the error text), C23 (the telemetry carries it). The fake world mutes one input at a time."""
from diagnostic_msgs.msg import DiagnosticArray

from vacuum_dock import check_graph as graph
from vacuum_dock.check_result import CheckResult
from vacuum_dock.core.strategy import StrategyError, resolve_strategy

TELEMETRY = '/myRobot/telemetry/docking_server'
BOUND_S = 25.0
# dependency name, named code, what the text must mention
CASES = (('beacon', 'NO_BEACON', '/myRobot/charging_base/strengthSignal', 'beacon_timeout_s'),
         ('tf', 'NO_TF', 'map -> base_link', 'tf_timeout_s'),
         ('odometry', 'NO_ODOM', '/myrobot/odom', 'odom_timeout_s'),
         ('docking_server', 'DOCK_SERVER_ABSENT', '/myRobot/dock', 'dock_server_wait_s'))


def log_lines(text: str) -> CheckResult:
    """Over the runs done before (a success, a cancel, a failure): the acceptance, the feedback changes, the results
    with code and duration and the cancel are in the log."""
    wanted = {'acceptance with the dock id': 'home_dock', 'acceptance': 'dock goal accepted',
              'feedback change': 'dock feedback state', 'success result': 'dock goal result: success (0)',
              'failure result': 'FAILED_TO_DETECT_DOCK (904)', 'cancel': 'dock goal canceled'}
    missing = sorted(what for what, needle in wanted.items() if needle not in text)
    return CheckResult('C21', '012-R75', 'log lines of the runs (who cancelled and "retry n of N" are the '
                       "supervisor's, not checked here)", 'all of ' + ', '.join(sorted(wanted)),
                       f'missing {missing}' if missing else 'all present', not missing)


def missing_dependencies(h, adapter) -> list:
    """C22 and C23 for each dependency in turn; the world is restored after each."""
    seen = []
    sub = h.node.create_subscription(DiagnosticArray, TELEMETRY, seen.append, 10)
    texts, fields = {}, {}
    for name, code, subject, parameter in CASES:
        values = _lose_and_read(h, adapter, name, seen)
        message = values.get('last_error_msg', '')
        texts[name] = all(part in message for part in (code, 'dock_monitor', subject, parameter, 'within', 'seen'))
        fields[name] = (values.get('missing_dependency'), values.get('last_error_code'),
                        values.get('last_error_component')) == (name, code, 'dock_monitor')
        _restore(h, adapter, name, seen)
    h.node.destroy_subscription(sub)
    bad_text = sorted(n for n, ok in texts.items() if not ok)
    bad_field = sorted(n for n, ok in fields.items() if not ok)
    return [CheckResult('C22', '012-R76, R70', 'a missing dependency gives an explicit error with a named code, and an '
                        'unknown strategy lists the names', 'all four explicit, names listed',
                        f'not explicit: {bad_text}, strategy names listed {_unknown_lists_names()}',
                        not bad_text and _unknown_lists_names()),
            CheckResult('C23', '012-R77', 'telemetry error fields after each missing dependency',
                        'missing_dependency, last_error_code, last_error_component set',
                        f'wrong for {bad_field}' if bad_field else 'set for all four', not bad_field)]


def _values(seen) -> dict:
    return {kv.key: kv.value for kv in seen[-1].status[0].values} if seen else {}


def _lose_and_read(h, adapter, name: str, seen) -> dict:
    if name == 'docking_server':
        graph.transitions(h, graph.SERVER, graph.DOWN)
    else:
        adapter.muted.add(name)
    h.spin_for(BOUND_S, lambda: _values(seen).get('missing_dependency') == name)
    return _values(seen)


def _restore(h, adapter, name: str, seen) -> None:
    if name == 'docking_server':
        graph.transitions(h, graph.SERVER, graph.UP)
    else:
        adapter.muted.discard(name)
    h.spin_for(BOUND_S, lambda: _values(seen).get('missing_dependency') == '')


def _unknown_lists_names() -> bool:
    try:
        resolve_strategy('no_such_strategy')
    except StrategyError as exc:
        return all(name in str(exc) for name in ('opennav', 'stub', 'ia368ii'))
    return False
