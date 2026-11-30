"""Conformance checks of a dock strategy against the contract of spec 012 (D-38, 012-R73, R78).

Black box: the strategy is started with `dock.launch.py` as a subprocess (its own manager, no simulator) and probed
over the ROS graph with a fake beacon (stub) or, for the stock server (`opennav`), the kinematic world `DockWorld`
without Nav2 staging. Every check returns a `CheckResult` with the id of the conformance row, the
requirement IDs, what was checked, the expected and the measured value. Rows that are not run (they need a
fake `NavigateToPose`, lifecycle control or log capture) are listed in `NOT_IMPLEMENTED` and reported as such by
`dock_strategy_check`, never as passed.
"""
import math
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
    'C08': 'feedback rate in CONTROLLING',
    'C09': 'bounded run without beam or with a hanging Nav2 (needs the fake NavigateToPose)',
    'C12': 'speed caps over a run (run for opennav only: the stub never moves)',
    'C13': 'undock from the docked pose (run for opennav only; the refusing fake planner is not there)',
    'C21': 'log lines over a full run',
    'C22': 'explicit errors for missing dependencies',
    'C23': 'telemetry error fields after each failure',
    'C25': 'supervisor notifications with a failing dock server (covered by the supervisor unit tests)',
}


UNKNOWN_ERROR = 999
TF_WARMUP_ATTEMPTS = 4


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

    def call(self, action_type, name: str, goal, beam_strength: Optional[float], timeout: float = 30.0):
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
            if beam_strength is not None:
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
        results += _server_checks(h) if strategy == 'opennav' else _graph_checks(h, DockRobot, UndockRobot)
    finally:
        h.stop()
    return results


def _server_checks(h: Harness) -> List[CheckResult]:
    """The stock server without the fake kinematic world and Nav2: it starts with the generated parameters, serves
    the action pair under our names, and its only output is unstamped Twist on its mux input (D-13)."""
    out = [_action_pair_check(h)]
    def publishers():
        return h.node.get_publishers_info_by_topic('/myRobot/mux/docking')
    h.spin_for(30.0, lambda: bool(publishers()) and all('UNKNOWN' not in p.node_name for p in publishers()))
    found = [(p.node_name, p.topic_type) for p in publishers()]
    wanted = [('docking_server', 'geometry_msgs/msg/Twist')]
    out.append(CheckResult('C28', '012-R20, R21, D-13', 'docking_server is the publisher of mux/docking, unstamped',
                           str(wanted), str(found), found == wanted))
    h.spin_for(1.0)
    out.append(CheckResult('C05', '012-R04', 'no Twist on mux/docking while idle', '0 messages',
                           f'{len(h.twists)} messages', not h.twists))
    approach, goals_sent = _approach_checks(h)
    out += approach
    out.append(_telemetry_check(h, goals_total=goals_sent))
    return out


def _dock_once_tf_is_ready(h: Harness, goal, world, start):
    """Sends the dock goal, again (bounded) while the server aborts with UNKNOWN before the robot moved: its TF buffer
    has not received the fake world yet (seen under load as `"map" ... does not exist`). Returns (accepted, result,
    goals sent)."""
    from nav2_msgs.action import DockRobot
    ok, res, sent, warming_up = False, None, 0, True
    while warming_up and sent < TF_WARMUP_ATTEMPTS:
        h.spin_for(3.0)
        ok, res = h.call(DockRobot, '/myRobot/dock', goal, None, timeout=60.0)
        sent += 1
        warming_up = bool(res and res.result.error_code == UNKNOWN_ERROR and world.distance_to(start) < 0.01)
    return ok, res, sent


def _approach_checks(h: Harness):
    """Returns (results, goals sent).

    A dock and an undock of the stock server in the kinematic fake world, from the staging pose, without Nav2
    (`navigate_to_staging_pose` false)."""
    from nav2_msgs.action import DockRobot, UndockRobot
    from vacuum_sim_bridge.robot_profile import load_profile, profile_path

    from vacuum_dock.core.dock_world import DockWorld
    from vacuum_dock.dock_world_adapter import DockWorldAdapter
    dock = load_profile(profile_path('myrobot'), lambda msg: None).dock
    docked = (dock.docked_base_x, dock.docked_base_y, dock.docked_base_yaw)
    staging = (docked[0] - dock.staging_distance_m * math.cos(docked[2]),
               docked[1] - dock.staging_distance_m * math.sin(docked[2]), docked[2])
    world = DockWorld(dock, staging)
    h.world = DockWorldAdapter(h.node, world)
    goal = DockRobot.Goal(use_dock_id=True, dock_id='home_dock', navigate_to_staging_pose=False)
    ok, res, dock_goals = _dock_once_tf_is_ready(h, goal, world, staging)
    error = world.distance_to(docked)
    out = [CheckResult('C10', '012-R09', 'DockRobot from the staging pose reaches the docked pose',
                       'success true, within 0.10 m', f'{_brief(ok, res)}, {error:.3f} m away',
                       bool(res and res.result.success) and error <= 0.10)]
    world.pose = docked                   # C13 starts at the docked pose whatever the approach left
    h.spin_for(1.0)
    ok, res = h.call(UndockRobot, '/myRobot/undock', UndockRobot.Goal(dock_type='simple_charging_dock'), None,
                     timeout=60.0)
    error = world.distance_to(staging)
    out.append(CheckResult('C13', '012-R12', 'UndockRobot from the docked pose returns to the staging pose',
                           'success true, within 0.15 m', f'{_brief(ok, res)}, {error:.3f} m away',
                           bool(res and res.result.success) and error <= 0.15))
    out.append(CheckResult('C12', '012-R11', 'speed caps over the dock and undock run', '<= 0.25 m/s, <= 0.75 rad/s',
                           f'{world.max_linear:.3f} m/s, {world.max_angular:.3f} rad/s',
                           world.max_linear <= 0.2501 and world.max_angular <= 0.7501))
    return out, dock_goals + 1


def _action_pair_check(h: Harness) -> CheckResult:
    from rclpy.action import get_action_names_and_types
    wanted = {'/myRobot/dock', '/myRobot/undock'}          # the two appear one after the other
    h.spin_for(60.0, lambda: wanted <= set(dict(get_action_names_and_types(h.node))))
    actions = dict(get_action_names_and_types(h.node))
    return CheckResult('C02', '012-R01', 'actions /myRobot/dock and /myRobot/undock exist',
                       'DockRobot and UndockRobot',
                       f"dock {actions.get('/myRobot/dock')}, undock {actions.get('/myRobot/undock')}",
                       'nav2_msgs/action/DockRobot' in actions.get('/myRobot/dock', [])
                       and 'nav2_msgs/action/UndockRobot' in actions.get('/myRobot/undock', []))


def _graph_checks(h: Harness, DockRobot, UndockRobot) -> List[CheckResult]:
    out: List[CheckResult] = [_action_pair_check(h)]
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
    out.append(_telemetry_check(h, goals_total=3))
    return out


def _brief(accepted: bool, res) -> str:
    if not accepted:
        return 'goal not accepted'
    if res is None:
        return 'no result in time'
    return f'success {res.result.success}, error_code {res.result.error_code}'


def _telemetry_check(h: Harness, goals_total: int) -> CheckResult:
    from diagnostic_msgs.msg import DiagnosticArray
    seen = []
    h.node.create_subscription(DiagnosticArray, '/myRobot/telemetry/docking_server', seen.append, 10)
    h.spin_for(15.0, lambda: bool(seen) and any(kv.key == 'active' for kv in seen[-1].status[0].values))
    values = {kv.key: kv.value for kv in seen[-1].status[0].values} if seen else {}
    wanted = {'active', 'state', 'goals_total', 'goals_succeeded', 'goals_failed', 'last_error_code',
              'last_error_msg', 'strategy', 'missing_dependency'}
    return CheckResult('C20', '012-R72, R77', 'dock_monitor telemetry at 1 Hz with the keys and goals_total',
                       f'keys {sorted(wanted)}, goals_total {goals_total}', f'goals_total {values.get("goals_total")}, '
                       f'missing keys {sorted(wanted - set(values))}',
                       wanted <= set(values) and values.get('goals_total') == str(goals_total))
