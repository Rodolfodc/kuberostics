"""Conformance checks of a dock strategy against the contract of spec 012 (D-38, 012-R73, R78).

Black box: the strategy is started with `dock.launch.py` as a subprocess (its own manager, no simulator) and probed
over the ROS graph with a fake beacon. Every check returns a `CheckResult` with the id of the conformance row, the
requirement IDs, what was checked, the expected and the measured value. Rows that need the fake kinematic world
(`dock_world`: C04 over a full run, C06 to C09, C12, C13, C21 to C24) are listed in `NOT_IMPLEMENTED` and reported as
such by `dock_strategy_check`, never as passed.
"""
import os
import random
import signal
import subprocess
import time
from dataclasses import dataclass
from typing import Callable, List, Optional

NOT_IMPLEMENTED = {
    'C03': 'goal rejected while inactive (needs lifecycle control of a manager-owned node)',
    'C06': 'cancel during staging cancels the fake Nav2 goal (needs the fake NavigateToPose)',
    'C07': 'no staging and approach at once (needs the fake NavigateToPose)',
    'C08': 'feedback rate in CONTROLLING (needs the fake kinematic world)',
    'C09': 'bounded run without beam or with a hanging Nav2 (needs the fake world)',
    'C12': 'speed caps over a run (needs the fake kinematic world)',
    'C13': 'undock from the docked pose (needs the fake kinematic world)',
    'C21': 'log lines over a full run',
    'C22': 'explicit errors for missing dependencies',
    'C23': 'telemetry error fields after each failure',
    'C25': 'supervisor notifications with a failing dock server (covered by the supervisor unit tests)',
}


@dataclass(frozen=True)
class CheckResult:
    id: str
    requirements: str
    checked: str
    expected: str
    measured: str
    ok: bool

    def line(self) -> str:
        verdict = 'PASS' if self.ok else 'FAIL'
        return (f'{verdict} {self.id} [{self.requirements}] {self.checked}: expected {self.expected}, '
                f'measured {self.measured}')


def domain_in_range() -> str:
    """The ROS domain of the check: the range 190-219 of vacuum_contract_tests unless one is already set."""
    return os.environ.get('ROS_DOMAIN_ID') or str(random.SystemRandom().randrange(190, 220))


class Harness:
    """A strategy running in a subprocess plus a probe node."""

    def __init__(self, strategy: str):
        self.strategy = strategy
        self.proc: Optional[subprocess.Popen] = None
        self.node = None
        self.twists = []

    def start(self) -> None:
        import rclpy
        from geometry_msgs.msg import Twist
        os.environ['ROS_DOMAIN_ID'] = domain_in_range()
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.proc = subprocess.Popen(['ros2', 'launch', 'vacuum_dock', 'dock.launch.py',
                                      f'dock_strategy:={self.strategy}'], start_new_session=True,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        rclpy.init()
        self.node = rclpy.create_node('dock_conformance_probe')
        self.node.create_subscription(Twist, '/myRobot/mux/docking', self.twists.append, 10)
        from vacuum_dock.node_support import QOS_IA368II
        from std_msgs.msg import Float32
        self.beam = self.node.create_publisher(Float32, '/myRobot/charging_base/strengthSignal', QOS_IA368II)

    def stop(self) -> None:
        import rclpy
        if self.node is not None:
            self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if self.proc is not None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)

    def spin_for(self, seconds: float, until: Optional[Callable[[], bool]] = None) -> bool:
        import rclpy
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if until is not None and until():
                return True
        return until is None

    def publish_beam(self, strength: float, seconds: float) -> None:
        from std_msgs.msg import Float32
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.beam.publish(Float32(data=float(strength)))
            self.spin_for(0.1)

    def call(self, action_type, name: str, goal, beam_strength: float, timeout: float = 30.0):
        """Sends one goal while publishing the fake beam; returns (accepted, result wrapper or None)."""
        import rclpy
        from rclpy.action import ActionClient
        from std_msgs.msg import Float32
        client = ActionClient(self.node, action_type, name)
        if not client.wait_for_server(timeout_sec=timeout):
            return False, None
        future = client.send_goal_async(goal)
        end = time.monotonic() + timeout
        result = None
        while time.monotonic() < end:
            self.beam.publish(Float32(data=float(beam_strength)))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if future.done() and result is None:
                handle = future.result()
                if not handle.accepted:
                    return False, None
                result = handle.get_result_async()
            if result is not None and result.done():
                return True, result.result()
        return True, None


def run_checks(strategy: str) -> List[CheckResult]:
    from nav2_msgs.action import DockRobot, UndockRobot
    results: List[CheckResult] = []
    h = Harness(strategy)
    h.start()
    try:
        results += _graph_checks(h, DockRobot, UndockRobot)
    finally:
        h.stop()
    return results


def _graph_checks(h: Harness, DockRobot, UndockRobot) -> List[CheckResult]:
    from rclpy.action import get_action_names_and_types
    out: List[CheckResult] = []
    h.spin_for(30.0, lambda: '/myRobot/dock' in dict(get_action_names_and_types(h.node)))
    actions = dict(get_action_names_and_types(h.node))
    out.append(CheckResult('C02', '012-R01', 'actions /myRobot/dock and /myRobot/undock exist',
                           'DockRobot and UndockRobot',
                           f"dock {actions.get('/myRobot/dock')}, undock {actions.get('/myRobot/undock')}",
                           'nav2_msgs/action/DockRobot' in actions.get('/myRobot/dock', [])
                           and 'nav2_msgs/action/UndockRobot' in actions.get('/myRobot/undock', [])))
    h.spin_for(1.0)
    out.append(CheckResult('C05', '012-R04', 'no Twist on mux/docking while idle', '0 messages',
                           f'{len(h.twists)} messages', not h.twists))
    ok, res = h.call(DockRobot, '/myRobot/dock', DockRobot.Goal(use_dock_id=True, dock_id='home_dock'), 0.96)
    out.append(CheckResult('C10', '012-R09', 'DockRobot with the beam at contact strength succeeds',
                           'success true', _brief(ok, res), bool(res and res.result.success)))
    ok, res = h.call(DockRobot, '/myRobot/dock', DockRobot.Goal(use_dock_id=True, dock_id='home_dock'), 0.0)
    out.append(CheckResult('C11', '012-R10', 'DockRobot without beam ends with FAILED_TO_DETECT_DOCK (904)',
                           'success false, error_code 904', _brief(ok, res),
                           bool(res and not res.result.success and res.result.error_code == 904)))
    ok, res = h.call(UndockRobot, '/myRobot/undock', UndockRobot.Goal(), 0.0)
    out.append(CheckResult('C13b', '012-R12', 'UndockRobot succeeds', 'success true', _brief(ok, res),
                           bool(res and res.result.success)))
    out.append(CheckResult('C05', '012-R04', 'no Twist on mux/docking after the goals ended', '0 messages',
                           f'{len(h.twists)} messages', not h.twists))
    out.append(_telemetry_check(h))
    return out


def _brief(accepted: bool, res) -> str:
    if not accepted:
        return 'goal not accepted'
    if res is None:
        return 'no result in time'
    return f'success {res.result.success}, error_code {res.result.error_code}'


def _telemetry_check(h: Harness) -> CheckResult:
    from diagnostic_msgs.msg import DiagnosticArray
    seen = []
    h.node.create_subscription(DiagnosticArray, '/myRobot/telemetry/docking_server', seen.append, 10)
    h.spin_for(5.0, lambda: bool(seen))
    values = {kv.key: kv.value for kv in seen[-1].status[0].values} if seen else {}
    wanted = {'active', 'state', 'goals_total', 'goals_succeeded', 'goals_failed', 'last_error_code',
              'last_error_msg', 'strategy', 'missing_dependency'}
    return CheckResult('C20', '012-R72, R77', 'dock_monitor telemetry at 1 Hz with the keys and goals_total',
                       f'keys {sorted(wanted)}, goals_total 3', f'goals_total {values.get("goals_total")}, '
                       f'missing keys {sorted(wanted - set(values))}',
                       wanted <= set(values) and values.get('goals_total') == '3')
