#!/usr/bin/env python3
"""Local-only (Art. V). Provokes a stuck situation safely and releases the robot to the supervisor. Run in the container while the
supervisor is COVERING. It turns the robot to the map heading HEADING (default 0 = world +y, the REAL kitchen north wall about 1 m
past the coverage rectangle; the rectangle edges of the bench map are virtual and would not stop the robot) and drives at LINEAR m/s through /myRobot/mux/teleop (priority 100, above coverage 50 and escape 80, so the push is not overridden) until a
StuckEvent arrives, the supervisor leaves CLEANING/COVERING (guard: never fight the dock controller), or the push timeout. It then
stops publishing, so the supervisor's escape (priority 80) takes over, and follows for FOLLOW_S seconds. Prints one line per event.
Usage: mission_provoke_stuck.py [push_timeout_s=400] [follow_s=240] [linear=0.2] [heading_rad=0]
It waits (up to 120 s) until the robot is at map y between 0.8 and 3.1, so the push stays away from the dock pocket."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from vacuum_interfaces.msg import StuckEvent, Submode

push_timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 400.0
follow_s = float(sys.argv[2]) if len(sys.argv) > 2 else 240.0
LIN = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
HEADING = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
rclpy.init()
n = rclpy.create_node('mission_provoke_stuck')
S = {'stuck': None, 'sub': '', 'map': None}
pub = n.create_publisher(Twist, '/myRobot/mux/teleop', 10)
n.create_subscription(StuckEvent, '/myRobot/stuck', lambda m: S.__setitem__('stuck', m), 10)
n.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: S.__setitem__('sub', f'{m.mode}/{m.submode}'), 10)
n.create_subscription(OccupancyGrid, '/map', lambda m: S.__setitem__('map', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
buf = Buffer()
TransformListener(buf, n)
t0 = time.time()


def say(msg):
    print(f'[{time.time() - t0:6.1f}] {msg}', flush=True)


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def pose():
    t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
    q = t.transform.rotation
    return t.transform.translation.x, t.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ray(m, x, y, yaw, limit=6.0):
    i, step = m.info, 0.05
    d = 0.0
    while d < limit:
        d += step
        k, j = int((x + d * math.cos(yaw) - i.origin.position.x) / i.resolution), int((y + d * math.sin(yaw) - i.origin.position.y) / i.resolution)
        if not (0 <= k < i.width and 0 <= j < i.height) or m.data[j * i.width + k] != 0:
            return d
    return limit


def cmd(lin, ang):
    t = Twist()
    t.linear.x, t.angular.z = lin, ang
    pub.publish(t)


while S['map'] is None or S['sub'] == '':
    spin(0.2)
if S['sub'] != 'CLEANING/COVERING':
    say(f"refusing: submode is {S['sub']}, not CLEANING/COVERING")
    sys.exit(2)
spin(1.0)
x, y, yaw = pose()
while not 0.8 <= y <= 3.1 and time.time() - t0 < 120.0:
    spin(1.0)
    x, y, yaw = pose()
say(f'pose map ({x:.2f}, {y:.2f}, yaw {yaw:.2f}); pushing toward heading {HEADING:.2f} rad, map ray length {ray(S["map"], x, y, HEADING):.2f} m')
target = HEADING
guard_ok = True
phase = 'turn'
while rclpy.ok() and time.time() - t0 < push_timeout and S['stuck'] is None and guard_ok:
    rclpy.spin_once(n, timeout_sec=0.05)
    if S['sub'] != 'CLEANING/COVERING':
        say(f"guard: submode left COVERING ({S['sub']}), releasing")
        guard_ok = False
        break
    x, y, yaw = pose()
    err = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
    if phase == 'turn':
        cmd(0.0, max(-1.0, min(1.0, 1.5 * err)))
        if abs(err) < 0.1:
            phase = 'push'
            say(f'facing the wall, pushing at {LIN} m/s from ({x:.2f}, {y:.2f})')
    else:
        cmd(LIN, max(-0.5, min(0.5, 1.0 * err)))
    spin(0.05)
cmd(0.0, 0.0)
say(f"push over: stuck={'yes (' + S['stuck'].cause + ')' if S['stuck'] else 'no'}, submode {S['sub']}; teleop released")
last = ''
while time.time() - t0 < push_timeout + follow_s:
    spin(0.5)
    if S['sub'] != last:
        last = S['sub']
        x, y, yaw = pose()
        say(f'submode {last} at map ({x:.2f}, {y:.2f})')
say('end of follow')
