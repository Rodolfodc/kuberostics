#!/usr/bin/env python3
"""Local-only (Art. V). Runs INSIDE the simdock-jazzy container with dock_run_stack.sh up (real stuck_detector and
escape_server, real_nodes:=true). Drives the robot into a wall with a teleop command (mux/teleop, 0.2 m/s), waits for the
StuckEvent on /myRobot/stuck, stops the command, sends one Escape goal (the supervisor's job, done here so the check is
isolated and teleop, which outranks escape in the mux, does not mask it) and logs the ground-truth world pose (Remote
API) and the mux inputs. The robot is placed on the host first: dock_run_sim.py teleport X Y --heading H.
  escape_wall_check.py LABEL [--speed 0.2] [--wait-s 900] [--escape-timeout 200]
Writes /ws/log_run/LABEL.jsonl; prints one summary line."""
import argparse
import json
import math
import threading
import time

import rclpy
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from vacuum_interfaces.action import Escape
from vacuum_interfaces.msg import StuckEvent

ap = argparse.ArgumentParser()
ap.add_argument('label')
ap.add_argument('--speed', type=float, default=0.2)
ap.add_argument('--wait-s', type=float, default=900.0)
ap.add_argument('--escape-timeout', type=float, default=200.0)
a = ap.parse_args()
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
rclpy.init()
node = rclpy.create_node('escape_wall_check')
truth, state = {}, {'phase': 'drive', 'stuck': None, 'result': None}
out = open(f'/ws/log_run/{a.label}.jsonl', 'w', buffering=1)
t0 = time.time()


def log(event, **kw):
    out.write(json.dumps(dict(t=round(time.time() - t0, 1), sim=truth.get('sim'), world=truth.get('world'), event=event, **kw)) + '\n')


def poll():
    sim = RemoteAPIClient().require('sim')
    robot = sim.getObject('/myRobot')
    while True:
        truth['world'] = [round(v, 3) for v in sim.getObjectPosition(robot, -1)[:2]]
        truth['sim'] = round(sim.getSimulationTime(), 2)
        time.sleep(0.5)


threading.Thread(target=poll, daemon=True).start()
while 'sim' not in truth:
    time.sleep(0.2)
pub = node.create_publisher(Twist, '/myRobot/mux/teleop', QOS)


def on_stuck(m):
    if state['stuck'] is None:
        state['stuck'] = m
        state['phase'] = 'escape'
        log('stuck', cause=str(m.cause), pose=[round(m.pose.position.x, 3), round(m.pose.position.y, 3)], n_scan=len(m.scan_ranges),
            min_scan=round(min([r for r in m.scan_ranges if r > 0.05] or [0]), 3))


node.create_subscription(StuckEvent, '/myRobot/stuck', on_stuck, 10)
client = ActionClient(node, Escape, '/myRobot/escape')
sent = {'goal': False}


def tick():
    if state['phase'] == 'drive':
        m = Twist()
        m.linear.x = a.speed
        pub.publish(m)
    elif state['phase'] == 'escape' and not sent['goal']:
        if not client.server_is_ready():
            return
        sent['goal'] = True
        goal = Escape.Goal(event=state['stuck'], timeout_s=a.escape_timeout)
        log('escape_goal_sent')
        fut = client.send_goal_async(goal, feedback_callback=lambda fb: log('feedback', elapsed=round(fb.feedback.elapsed_s, 1)))

        def accepted(f):
            h = f.result()
            log('escape_accepted', accepted=h.accepted)
            if not h.accepted:
                state['result'] = ('REJECTED', None)
                return
            h.get_result_async().add_done_callback(
                lambda r: (state.__setitem__('result', (r.result().status, r.result().result)), log('escape_result', status=r.result().status, success=r.result().result.success, duration=round(r.result().result.duration_s, 1), strategy=r.result().result.strategy)))
        fut.add_done_callback(accepted)


node.create_timer(0.1, tick)
node.create_timer(2.0, lambda: log('pose', phase=state['phase']))
log('start', speed=a.speed)
start_world = list(truth['world'])
while time.time() - t0 < a.wait_s and state['result'] is None:
    rclpy.spin_once(node, timeout_sec=0.2)
state['phase'] = 'done'
t_end = time.time()
while time.time() - t_end < 8:
    rclpy.spin_once(node, timeout_sec=0.2)
end_world = list(truth['world'])
stuck_world = None
log('end', start_world=start_world, end_world=end_world)
res = state['result']
print('SUMMARY stuck=%s result=%s start=%s end=%s' % (state['stuck'] is not None, None if res is None else (res[0], getattr(res[1], 'success', None)), start_world, end_world))
