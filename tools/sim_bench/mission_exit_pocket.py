#!/usr/bin/env python3
"""Local-only (Art. V), a bench ASSIST that is reported as such. After the undock the robot faces the dock, 1 m out of the pocket, and the
first coverage waypoints fail ("RegulatedPurePursuitController detected collision ahead", see MISSION_SIM_VALIDATION.md). This waits for
the supervisor to be CLEANING/COVERING, then turns the robot to the map heading YAW (default +pi/2: world -x, into the open kitchen; straight on, map -x, runs into the non-solid cupboard block) and drives DIST m through
/myRobot/mux/teleop (priority 100), then releases. Usage: mission_exit_pocket.py [dist_m=1.1] [timeout_s=120] [yaw_rad=1.5708]"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile
from tf2_ros import Buffer, TransformListener
from vacuum_interfaces.msg import Submode

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 1.1
LIMIT = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
YAW = float(sys.argv[3]) if len(sys.argv) > 3 else math.pi / 2
rclpy.init()
n = rclpy.create_node('mission_exit_pocket')
S = {'sub': ''}
pub = n.create_publisher(Twist, '/myRobot/mux/teleop', 10)
n.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: S.__setitem__('sub', f'{m.mode}/{m.submode}'), 10)
buf = Buffer()
TransformListener(buf, n)
t0 = time.time()


def pose():
    t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
    q = t.transform.rotation
    return t.transform.translation.x, t.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cmd(lin, ang):
    t = Twist()
    t.linear.x, t.angular.z = lin, ang
    pub.publish(t)


while S['sub'] != 'CLEANING/COVERING' and time.time() - t0 < LIMIT:
    rclpy.spin_once(n, timeout_sec=0.1)
if S['sub'] != 'CLEANING/COVERING':
    print('no COVERING within the limit', flush=True)
    sys.exit(2)
x0, y0, yaw = pose()
print(f'[{time.time() - t0:.1f}] COVERING, pose ({x0:.2f}, {y0:.2f}, {yaw:.2f}); turning into the open kitchen', flush=True)
phase = 'turn'
while time.time() - t0 < LIMIT and S['sub'] == 'CLEANING/COVERING':
    rclpy.spin_once(n, timeout_sec=0.05)
    x, y, yaw = pose()
    err = math.atan2(math.sin(YAW - yaw), math.cos(YAW - yaw))
    if phase == 'turn':
        cmd(0.0, max(-1.2, min(1.2, 1.5 * err)))
        if abs(err) < 0.1:
            phase = 'drive'
    else:
        cmd(0.2, max(-0.5, min(0.5, err)))
        if math.hypot(x - x0, y - y0) >= DIST:
            break
cmd(0.0, 0.0)
x, y, yaw = pose()
print(f'[{time.time() - t0:.1f}] released at ({x:.2f}, {y:.2f}, {yaw:.2f}), submode {S["sub"]}', flush=True)
