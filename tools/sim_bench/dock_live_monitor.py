#!/usr/bin/env python3
"""Docking event logger (local-only, run in the full-robot container with the live graph up; ZMQ client needed for sim time).
One line per event: `wall_s sim_s EVENT`. Logs: IA368II mode (/myRobot/behaviour/mode, changes), supervisor submode, battery
(1 Hz), charging-base strength/angle (changes of the "near" flag), every mux input (first message, silence after 1 s, 1 Hz while
active, with the command), the stop lock, the final /myRobot/cmd_vel, StuckEvent, escape/cover_room status, the robot pose from the
simulator (ground truth, 1 Hz) and its distance to the DOCK pose (argument; the scene has none, so this is the start pose).
Usage: dock_live_monitor.py OUT.log DOCK_X DOCK_Y [duration_s=1800]"""
import sys, time, math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String, Float32, Bool
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray
from vacuum_interfaces.msg import StuckEvent, Submode, Notification
from vacuum_interfaces.action import CoverRoom
from diagnostic_msgs.msg import DiagnosticArray
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

out = sys.argv[1]; dx, dy = float(sys.argv[2]), float(sys.argv[3]); dur = float(sys.argv[4]) if len(sys.argv) > 4 else 1800.0
sim = RemoteAPIClient().require('sim'); robot = sim.getObject('/myRobot')
rclpy.init(); n = Node('dock_live_monitor'); t0 = time.time(); f = open(out, 'w', buffering=1); last = {}
S0 = sim.getSimulationTime()


def log(msg):
    f.write(f'{time.time() - t0:8.1f} {sim.getSimulationTime() - S0:8.1f} {msg}\n')


def change(key, value, text):
    if last.get(key) != value:
        last[key] = value; log(text)


n.create_subscription(String, '/myRobot/behaviour/mode', lambda m: change('mode', m.data, f'MODE {m.data}'), QoSProfile(depth=1))
n.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: change('sub', (m.mode, m.submode), f'SUBMODE {m.mode}/{m.submode} reason={m.reason}'), 10)
n.create_subscription(StuckEvent, '/myRobot/stuck', lambda m: log(f'STUCK cause={m.cause}'), 10)
n.create_subscription(Bool, '/myRobot/mux/lock_stop', lambda m: change('lock', m.data, f'LOCK_STOP {m.data}'), 10)
n.create_subscription(Float32, '/myRobot/charging_base/strengthSignal', lambda m: change('near', m.data > 0.8, f'BASE_NEAR {m.data > 0.8} (strength {m.data:.2f})'), QoSProfile(depth=1))
n.create_subscription(Notification, '/myRobot/notifications', lambda m: log(f'NOTIFY sev={m.severity} {m.source} {m.code}: {m.text}'), 10)
n.create_subscription(CoverRoom.Impl.FeedbackMessage, '/myRobot/cover_room/_action/feedback',
                      lambda m: change('ratio', round(m.feedback.covered_ratio, 2), f'COVERAGE ratio={m.feedback.covered_ratio:.3f}'), 10)
tele = {}


def tele_cb(name):
    def cb(m):
        tele[name] = {kv.key: kv.value for st in m.status for kv in st.values}
    return cb


for name in ('supervisor', 'coverage_server', 'stuck_detector', 'stop_guard'):
    n.create_subscription(DiagnosticArray, f'/myRobot/telemetry/{name}', tele_cb(name), 10)
bat = {}
n.create_subscription(BatteryState, '/myRobot/battery_state', lambda m: bat.__setitem__('p', (m.percentage, m.power_supply_status)), QoSProfile(depth=1))
act = {}


def mux_cb(name):
    def cb(m):
        now = time.time()
        if now - act.get(name, (0, 0))[0] > 1.0:
            log(f'MUX_ACTIVE {name} first/again cmd=({m.linear.x:.2f},{m.angular.z:.2f})')
        act[name] = (now, now)
        last['cmd_' + name] = (m.linear.x, m.angular.z)
    return cb


for name in ('teleop', 'escape', 'nav', 'coverage', 'docking', 'stop'):
    n.create_subscription(Twist, f'/myRobot/mux/{name}', mux_cb(name), 10)
n.create_subscription(Twist, '/myRobot/cmd_vel', lambda m: last.__setitem__('out', (time.time(), m.linear.x, m.angular.z)), 10)
names = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
for tag, topic in (('cover', '/myRobot/cover_room/_action/status'), ('escape', '/myRobot/escape/_action/status')):
    n.create_subscription(GoalStatusArray, topic, lambda m, tag=tag: change(tag, tuple((bytes(s.goal_info.goal_id.uuid).hex()[:6], s.status) for s in m.status_list),
                          f'{tag.upper()} ' + ' '.join(f'{bytes(s.goal_info.goal_id.uuid).hex()[:6]}:{names.get(s.status, s.status)}' for s in m.status_list)), 10)
lastp = 0; lastt = 0; was_active = set(); crossed = False
while rclpy.ok() and time.time() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.1)
    now = time.time()
    for name, (t, _) in list(act.items()):
        if name in was_active and now - t > 1.0:
            was_active.discard(name); log(f'MUX_SILENT {name}')
        elif now - t <= 1.0:
            was_active.add(name)
    if now - lastp >= 1.0:
        lastp = now
        try:
            x, y = sim.getObjectPosition(robot, -1)[:2]
        except Exception:
            continue
        o = last.get('out'); b = bat.get('p', (float('nan'), -1))
        if not crossed and b[0] <= 0.5 and b[0] == b[0]:
            crossed = True; log(f'BATTERY_CROSSED_50 batt={b[0] * 100:.1f}% pose=({x:.3f},{y:.3f}) dist_to_dock={math.hypot(x - dx, y - dy):.2f}')
        if now - lastt >= 10.0:
            lastt = now
            for k, v in tele.items():
                log(f'TELEMETRY {k} {v}')
        log(f'POSE {x:.3f} {y:.3f} dist_to_dock={math.hypot(x - dx, y - dy):.2f} batt={b[0] * 100:.0f}% status={b[1]} active={sorted(k for k in was_active)} '
            f'cmd_vel_out={"none" if o is None or now - o[0] > 1 else "(%.2f,%.2f)" % (o[1], o[2])}')
