#!/usr/bin/env python3
"""Local-only (Art. V). Mission recorder, runs INSIDE the container mission-jazzy with the stack of mission_stack.sh up. It never
commands the robot. It writes, under /out/logs_RUN/:
  timeline.csv   one row per event: wall_s, sim_s, kind, value, detail (supervisor mode/submode, IA368II mode, charging flag, goal
                 statuses of cover_room/escape/dock/undock, StuckEvent, notifications, lock_stop, docked flag, coverage ratio)
  samples.csv    one row per second: wall_s, sim_s, world x y yaw (ground truth), map->base_link x y, battery, mode, submode,
                 odom/scan Hz, min scan range, /map received, distance to /house/walls (m), wall contact flag, commands per mux
                 input (messages and moving messages since the last row), final cmd_vel
  telemetry.jsonl  the supervisor diagnostic dict once per second
Usage: mission_monitor.py RUN [duration_s=7200]   (stop with SIGINT or at the duration)"""
import csv
import json
import math
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener
from vacuum_interfaces.action import CoverRoom
from vacuum_interfaces.msg import Notification, StuckEvent, Submode

RUN = sys.argv[1]
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 7200.0
OUT = f'/out/logs_{RUN}'
MUX = ('teleop', 'escape', 'coverage', 'docking', 'stop')
STATUS = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}

truth = {}


def poll_sim():
    """Ground truth in its own thread: on a slow simulator every Remote API request waits about one step."""
    sim = RemoteAPIClient().require('sim')
    robot = sim.getObject('/myRobot')
    walls = sim.getObject('/house/walls')
    coll = sim.createCollection(0)
    sim.addItemToCollection(coll, sim.handle_tree, robot, 0)
    while True:
        try:
            x, y, _ = sim.getObjectPosition(robot, -1)
            yaw = sim.getObjectOrientation(robot, -1)[2] + math.pi / 2.0
            res, dist, _pair = sim.checkDistance(coll, walls, 0.5)
            truth.update(x=x, y=y, yaw=math.atan2(math.sin(yaw), math.cos(yaw)), sim=sim.getSimulationTime(),
                         wall_d=dist[6] if res else 0.5, contact=bool(res and dist[6] <= 0.002))
        except Exception as e:   # keep sampling, the cause goes to the timeline
            truth['err'] = repr(e)
        time.sleep(0.5)


threading.Thread(target=poll_sim, daemon=True).start()
rclpy.init()
node = rclpy.create_node('mission_monitor')
while 'sim' not in truth:
    time.sleep(0.2)
t0, s0 = time.time(), truth['sim']
with open(f'{OUT}/monitor_t0.txt', 'w') as _f:          # wall epoch of wall_s = 0, to merge this timeline with the node logs
    _f.write(f'{t0:.3f}\n')
tl = open(f'{OUT}/timeline.csv', 'w', newline='', buffering=1)
sm = open(f'{OUT}/samples.csv', 'w', newline='', buffering=1)
tj = open(f'{OUT}/telemetry.jsonl', 'w', buffering=1)
twr, swr = csv.writer(tl), csv.writer(sm)
twr.writerow(['wall_s', 'sim_s', 'kind', 'value', 'detail'])
swr.writerow(['wall_s', 'sim_s', 'world_x', 'world_y', 'world_yaw', 'map_x', 'map_y', 'battery', 'mode', 'submode', 'odom_hz', 'scan_hz',
              'min_scan', 'map_msgs', 'wall_dist', 'wall_contact', 'cmd_vel_lin', 'cmd_vel_ang'] +
             [f'mux_{m}_{k}' for m in MUX for k in ('n', 'moving')])
last = {}
counts = {'odom': 0, 'scan': 0, 'map': 0, 'contact_samples': 0, 'samples': 0}
mux = {m: [0, 0] for m in MUX}
cover = {'ratio': None}
min_scan = [99.0]
buf = Buffer()
TransformListener(buf, node)


def stamp():
    return round(time.time() - t0, 1), round(truth.get('sim', 0.0) - s0, 2)


def event(kind, value='', detail=''):
    w, s = stamp()
    twr.writerow([w, s, kind, value, detail])


def change(key, value, detail=''):
    if last.get(key) != value:
        last[key] = value
        event(key, value, detail)


def on_scan(m):
    counts['scan'] += 1
    valid = [r for r in m.ranges if m.range_min <= r <= m.range_max]
    if valid:
        min_scan[0] = min(min_scan[0], min(valid))


def on_mux(name):
    def cb(m):
        mux[name][0] += 1
        mux[name][1] += int(abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4)
    return cb


def on_status(tag):
    def cb(m):
        change(tag, ' '.join(f'{bytes(s.goal_info.goal_id.uuid).hex()[:6]}:{STATUS.get(s.status, s.status)}' for s in m.status_list))
    return cb


def on_telemetry(m):
    d = {kv.key: kv.value for st in m.status for kv in st.values}
    last['tele'] = d
    change('docked', d.get('docked'))


def on_stuck(m):
    event('StuckEvent', m.cause, f'pose=({m.pose.position.x:.2f},{m.pose.position.y:.2f}) scan_beams={len(m.scan_ranges)}')


qos1 = QoSProfile(depth=1)
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
node.create_subscription(Odometry, '/myrobot/odom', lambda m: counts.__setitem__('odom', counts['odom'] + 1), 10)
node.create_subscription(LaserScan, '/scan', on_scan, be)
node.create_subscription(OccupancyGrid, '/map', lambda m: counts.__setitem__('map', counts['map'] + 1), latched)
node.create_subscription(Twist, '/myRobot/cmd_vel', lambda m: last.__setitem__('cmd', (m.linear.x, m.angular.z)), 10)
for name in MUX:
    node.create_subscription(Twist, f'/myRobot/mux/{name}', on_mux(name), 10)
node.create_subscription(Bool, '/myRobot/map/explored', lambda m: change('explored', bool(m.data)), latched)
node.create_subscription(Bool, '/myRobot/mux/lock_stop', lambda m: change('lock_stop', bool(m.data)), 10)
node.create_subscription(String, '/myRobot/behaviour/mode', lambda m: change('ia368ii_mode', m.data), qos1)
node.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: change('submode', f'{m.mode}/{m.submode}', m.reason), 10)
node.create_subscription(BatteryState, '/myRobot/battery_state', lambda m: (
    last.__setitem__('battery', m.percentage),
    change('charging', int(m.power_supply_status) == BatteryState.POWER_SUPPLY_STATUS_CHARGING)), qos1)
node.create_subscription(StuckEvent, '/myRobot/stuck', on_stuck, 10)
node.create_subscription(Notification, '/myRobot/notifications', lambda m: event('notification', m.code, f'{m.source}: {m.text}'), 10)
node.create_subscription(DiagnosticArray, '/myRobot/telemetry/supervisor', on_telemetry, 10)
for tag, topic in (('nav_status', '/navigate_to_pose/_action/status'), ('explore_status', '/myRobot/explore/_action/status'),
                   ('cover_status', '/myRobot/cover_room/_action/status'), ('escape_status', '/myRobot/escape/_action/status'),
                   ('dock_status', '/myRobot/dock/_action/status'), ('undock_status', '/myRobot/undock/_action/status')):
    node.create_subscription(GoalStatusArray, topic, on_status(tag), 10)
node.create_subscription(CoverRoom.Impl.FeedbackMessage, '/myRobot/cover_room/_action/feedback',
                         lambda m: cover.__setitem__('ratio', round(m.feedback.covered_ratio, 4)), 10)
node.create_subscription(Float32, '/myRobot/charging_base/strengthSignal', lambda m: last.__setitem__('strength', m.data), qos1)

event('monitor_start', RUN)
next_sample, prev = time.time() + 1.0, dict(counts)
prev_t = time.time()
try:
    while rclpy.ok() and time.time() - t0 < DURATION:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.time()
        if now < next_sample:
            continue
        next_sample = now + 1.0
        dt = max(now - prev_t, 1e-3)
        try:
            tf = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            mxy = (round(tf.transform.translation.x, 3), round(tf.transform.translation.y, 3))
        except Exception:
            mxy = ('', '')
        d = last.get('tele', {})
        counts['samples'] += 1
        counts['contact_samples'] += int(truth.get('contact', False))
        w, s = stamp()
        cmd = last.get('cmd', (0.0, 0.0))
        swr.writerow([w, s, round(truth.get('x', 0.0), 3), round(truth.get('y', 0.0), 3), round(truth.get('yaw', 0.0), 3), *mxy,
                      round(last.get('battery', -1.0), 3), last.get('ia368ii_mode', ''), last.get('submode', ''),
                      round((counts['odom'] - prev['odom']) / dt, 2), round((counts['scan'] - prev['scan']) / dt, 2),
                      round(min_scan[0], 3), counts['map'], round(truth.get('wall_d', -1.0), 3), int(truth.get('contact', False)),
                      round(cmd[0], 3), round(cmd[1], 3)] + [v for m in MUX for v in mux[m]])
        tj.write(json.dumps({'wall_s': w, 'sim_s': s, 'cover_ratio': cover['ratio'], **d}) + '\n')
        for m in MUX:
            mux[m] = [0, 0]
        min_scan[0] = 99.0
        prev, prev_t = dict(counts), now
        if 'err' in truth:
            event('sim_poll_error', truth.pop('err'))
finally:
    event('monitor_end', f"contact_samples={counts['contact_samples']}/{counts['samples']}")
