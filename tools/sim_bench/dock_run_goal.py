#!/usr/bin/env python3
"""Local-only (Art. V). Runs INSIDE the simdock-jazzy container with dock_run_stack.sh up. Observes the docking graph and
optionally sends one DockRobot / UndockRobot goal. Positions are the map frame (docked base pose 0,0,0, +x into the
dock); the dock point is (0.17, 0) and the docking sensor is 0.09 m ahead of the base centre.

  dock_run_goal.py precheck
  dock_run_goal.py dock   --label NAME [--timeout 900]
  dock_run_goal.py undock --label NAME [--timeout 600] [--max-undock-s 30]
  dock_run_goal.py watch  --label NAME --timeout 300          (no goal: supervisor-driven flows)
  dock_run_goal.py start_stop --command start|stop

Writes /ws/log_run/NAME.jsonl (one sample per second plus events) and prints a summary as JSON."""
import argparse
import json
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import DockRobot, UndockRobot
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32, String
from vacuum_interfaces.msg import StuckEvent, Submode

DOCK_X = 0.17
SENSOR_FORWARD = 0.09
STATES = {0: 'NONE', 1: 'NAV_TO_STAGING_POSE', 2: 'INITIAL_PERCEPTION', 3: 'CONTROLLING', 4: 'WAIT_FOR_CHARGE', 5: 'RETRY'}

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('cmd', choices=['precheck', 'dock', 'undock', 'watch', 'start_stop'])
ap.add_argument('--label', default='run')
ap.add_argument('--timeout', type=float, default=900.0)
ap.add_argument('--max-undock-s', type=float, default=30.0)
ap.add_argument('--command', default='stop')
a = ap.parse_args()

rclpy.init()
node = rclpy.create_node('dock_run_observer')

if a.cmd == 'start_stop':
    from myrobot_interfaces.srv import StartStop
    client = node.create_client(StartStop, '/myRobot/start_stop')
    assert client.wait_for_service(30.0), 'start_stop not available'
    future = client.call_async(StartStop.Request(command=a.command))
    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
    print(future.result())
    raise SystemExit

# Simulation time and the final ground truth are polled in a thread: on a slow simulator every Remote API request waits
# about one step, which would stall the ROS spin loop.
truth = {}


def poll_sim():
    sim = RemoteAPIClient().require('sim')
    robot = sim.getObject('/myRobot')
    while True:
        truth['world'] = sim.getObjectPosition(robot, -1)[:2]
        truth['sim'] = sim.getSimulationTime()
        time.sleep(0.5)


threading.Thread(target=poll_sim, daemon=True).start()
while 'sim' not in truth:
    time.sleep(0.2)
t0, s0 = time.time(), truth['sim']
out = open(f'/ws/log_run/{a.label}.jsonl', 'w', buffering=1)
last = {}
events = []
counts = {'stuck': 0, 'dock_cmds': 0, 'dock_cmds_moving': 0, 'strength_msgs': 0, 'strength_zero': 0}
extremes = {'min_clear_side': None, 'max_abs_y': 0.0}


def now():
    return round(time.time() - t0, 1)


def sensor_distance():
    if 'pose' not in last:
        return None
    x, y, yaw = last['pose']
    return math.hypot(x + SENSOR_FORWARD * math.cos(yaw) - DOCK_X, y + SENSOR_FORWARD * math.sin(yaw))


def event(kind, **data):
    d = sensor_distance()
    rec = {'t': now(), 'sim': round(truth['sim'] - s0, 2), 'event': kind,
           'pose': [round(v, 3) for v in last.get('pose', ())], 'sensor_d': None if d is None else round(d, 3),
           'strength': last.get('strength'), **data}
    events.append(rec)
    out.write(json.dumps(rec) + '\n')


def on_odom(m):
    q = m.pose.pose.orientation
    p = m.pose.pose.position
    last['pose'] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    if -0.8 <= p.x <= 0.05:     # inside the pocket (it runs from the wall about 0.6 m toward -x)
        extremes['max_abs_y'] = max(extremes['max_abs_y'], abs(p.y))


def change(key, value, **data):
    if last.get(key) != value:
        last[key] = value
        event(key, value=value, **data)


mux_seen = {}


def on_other_mux(name):
    def cb(m):
        count = mux_seen.setdefault(name, [0, 0])
        count[0] += 1
        count[1] += int(abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4)
    return cb


def on_mux(m):
    counts['dock_cmds'] += 1
    if abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4:
        counts['dock_cmds_moving'] += 1
    last['mux_docking'] = [round(m.linear.x, 3), round(m.angular.z, 3)]


def on_stuck(m):
    counts['stuck'] += 1
    event('stuck', cause=str(m.cause))


def telemetry(name):
    def cb(m):
        last['tele_' + name] = {kv.key: kv.value for st in m.status for kv in st.values}
    return cb


qos1 = QoSProfile(depth=1)
node.create_subscription(Odometry, '/myrobot/odom', on_odom, 10)
def on_strength(m):
    counts['strength_msgs'] += 1
    counts['strength_zero'] += int(m.data == 0.0)
    last['strength'] = round(m.data, 3)
    change('near_base', m.data > 0.8)       # the rule of behaviour_server: where CHARGING would flip in AUTODOCKING


node.create_subscription(Float32, '/myRobot/charging_base/strengthSignal', on_strength, qos1)
gaps = {'detected_msgs': 0, 'max_gap_s': 0.0, 'prev': None}


def on_detected(m):
    t = time.time()
    if gaps['prev'] is not None:
        gaps['max_gap_s'] = max(gaps['max_gap_s'], round(t - gaps['prev'], 2))
    gaps['prev'] = t
    gaps['detected_msgs'] += 1
    last['detected'] = [round(m.pose.position.x, 3), round(m.pose.position.y, 3),
                        round(2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w), 3)]


node.create_subscription(PoseStamped, '/myRobot/dock/detected_pose', on_detected, 10)
node.create_subscription(Float32, '/myRobot/charging_base/relativeAngle',
                         lambda m: last.__setitem__('angle', round(m.data, 3)), qos1)
node.create_subscription(Twist, '/myRobot/mux/docking', on_mux, 10)
node.create_subscription(Twist, '/myRobot/cmd_vel', lambda m: last.__setitem__('cmd_vel', [round(m.linear.x, 3), round(m.angular.z, 3)]), 10)
node.create_subscription(StuckEvent, '/myRobot/stuck', on_stuck, 10)
for name in ('teleop', 'escape', 'nav', 'coverage', 'stop'):
    node.create_subscription(Twist, f'/myRobot/mux/{name}', on_other_mux(name), 10)
node.create_subscription(Bool, '/myRobot/mux/lock_stop', lambda m: change('lock_stop', bool(m.data)), 10)
node.create_subscription(String, '/myRobot/behaviour/mode', lambda m: change('mode', m.data), qos1)
node.create_subscription(Submode, '/myRobot/behaviour/submode',
                         lambda m: change('submode', f'{m.mode}/{m.submode}', reason=m.reason), 10)
node.create_subscription(BatteryState, '/myRobot/battery_state',
                         lambda m: change('charging', int(m.power_supply_status) == BatteryState.POWER_SUPPLY_STATUS_CHARGING), qos1)
for name in ('dock_pose_estimator', 'docking_server', 'supervisor'):
    node.create_subscription(DiagnosticArray, f'/myRobot/telemetry/{name}', telemetry(name), 10)
STATUS = {2: 'EXECUTING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
for tag, topic in (('dock_status', '/myRobot/dock/_action/status'), ('undock_status', '/myRobot/undock/_action/status')):
    node.create_subscription(GoalStatusArray, topic, lambda m, tag=tag: change(
        tag, ' '.join(f'{bytes(s.goal_info.goal_id.uuid).hex()[:6]}:{STATUS.get(s.status, s.status)}' for s in m.status_list)), 10)

sampled = [0.0]


def spin(seconds, until=None):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.time() - sampled[0] >= 1.0:
            sampled[0] = time.time()
            event('sample', cmd_vel=last.get('cmd_vel'), mux_docking=last.get('mux_docking'), angle=last.get('angle'), detected=last.get('detected'))
        if until is not None and until():
            return True
    return False


def publishers():
    return {t: sorted(i.node_name for i in node.get_publishers_info_by_topic(t)) for t in (
        '/myRobot/charging_base/strengthSignal', '/myRobot/mux/docking', '/myRobot/cmd_vel')}


spin(8.0)
if a.cmd == 'precheck':
    print(json.dumps({'publishers': publishers(), 'strength': last.get('strength'), 'angle': last.get('angle'),
                      'pose': last.get('pose'), 'mode': last.get('mode'), 'submode': last.get('submode'),
                      'lock_stop': last.get('lock_stop'), 'other_mux_inputs_total_and_moving': mux_seen,
                      'dock_pose_estimator': last.get('tele_dock_pose_estimator'),
                      'docking_server': last.get('tele_docking_server')}, indent=1))
    raise SystemExit

result = {'label': a.label, 'cmd': a.cmd, 'start_pose': last.get('pose'), 'start_strength': last.get('strength')}
if a.cmd == 'watch':
    spin(a.timeout)
else:
    if a.cmd == 'dock':
        client = ActionClient(node, DockRobot, '/myRobot/dock')
        goal = DockRobot.Goal(use_dock_id=True, dock_id='home_dock')
    else:
        client = ActionClient(node, UndockRobot, '/myRobot/undock')
        goal = UndockRobot.Goal(dock_type='simple_charging_dock', max_undocking_time=a.max_undock_s)
    assert client.wait_for_server(30.0), 'action server not available'
    phases = []

    def feedback(m):
        state = STATES.get(getattr(m.feedback, 'state', None))
        if state and (not phases or phases[-1][0] != state):
            phases.append([state, now(), truth['sim'] - s0])
            event('phase', value=state, retries=m.feedback.num_retries)

    wall0, sim0 = time.time(), truth['sim']
    future = client.send_goal_async(goal, feedback_callback=feedback)
    spin(60.0, future.done)
    handle = future.result()
    assert handle is not None and handle.accepted, 'goal not accepted'
    event('goal_accepted')
    done = handle.get_result_async()
    max_pubs = [0]

    def finished():
        max_pubs[0] = max(max_pubs[0], len(node.get_publishers_info_by_topic('/myRobot/mux/docking')))
        return done.done()

    spin(a.timeout, finished)
    if not done.done():
        cancel = handle.cancel_goal_async()
        spin(60.0, cancel.done)
        result['timed_out_and_canceled'] = True
    else:
        r = done.result().result
        result.update(success=bool(r.success), error_code=int(r.error_code), error_msg=r.error_msg,
                      status=STATUS.get(done.result().status, done.result().status),
                      num_retries=getattr(r, 'num_retries', None))
    wall1, sim1 = time.time(), truth['sim']
    times = {}
    for i, (state, t_wall, t_sim) in enumerate(phases):
        nxt = phases[i + 1] if i + 1 < len(phases) else [None, wall1 - t0, sim1 - s0]
        old = times.get(state, [0.0, 0.0])
        times[state] = [round(old[0] + nxt[1] - t_wall, 1), round(old[1] + nxt[2] - t_sim, 2)]
    result.update(total_wall_s=round(wall1 - wall0, 1), total_sim_s=round(sim1 - sim0, 2),
                  rtf=round((sim1 - sim0) / (wall1 - wall0), 3), phase_wall_sim_s=times, mux_docking_publishers=max_pubs[0])
    spin(4.0)
d = sensor_distance()
x, y = truth['world']
result.update(end_pose=[round(v, 3) for v in last.get('pose', ())], end_world=[round(x, 3), round(y, 3)],
              end_sensor_d=None if d is None else round(d, 3), end_strength=last.get('strength'), end_angle=last.get('angle'),
              max_abs_y_in_pocket=round(extremes['max_abs_y'], 3), publishers=publishers(), other_mux=mux_seen, detected_msgs=gaps['detected_msgs'], detected_max_gap_s=gaps['max_gap_s'], **counts)
result['transitions'] = [{k: e[k] for k in ('t', 'event', 'value', 'sensor_d', 'strength')} for e in events
                         if e['event'] in ('mode', 'submode', 'charging', 'phase', 'near_base', 'lock_stop')]
out.write(json.dumps({'summary': result}) + '\n')
print(json.dumps(result))
