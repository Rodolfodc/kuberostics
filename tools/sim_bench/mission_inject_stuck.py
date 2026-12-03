#!/usr/bin/env python3
"""Local-only (Art. V). SYNTHETIC StuckEvent: publishes one NO_PROGRESS event on /myRobot/stuck (pose from TF map -> base_link, scan
copied from /scan) while the supervisor is CLEANING/COVERING, so that the supervisor-driven escape (ESCAPING, Escape goal, resume COVERING)
can be rehearsed when a real wall push is impossible (a teleop push makes the coverage goal fail by skip ratio before the detector fires).
The stuck_detector is NOT exercised by this script; the escape server and the supervisor are real. Usage: mission_inject_stuck.py [delay_s=0]"""
import math
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from vacuum_interfaces.msg import StuckEvent, Submode

delay = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
rclpy.init()
n = rclpy.create_node('mission_inject_stuck')
S = {'sub': '', 'scan': None}
pub = n.create_publisher(StuckEvent, '/myRobot/stuck', 10)
n.create_subscription(Submode, '/myRobot/behaviour/submode', lambda m: S.__setitem__('sub', f'{m.mode}/{m.submode}'), 10)
n.create_subscription(LaserScan, '/scan', lambda m: S.__setitem__('scan', m), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
buf = Buffer()
TransformListener(buf, n)
t0 = time.time()
while S['sub'] != 'CLEANING/COVERING' and time.time() - t0 < 600:
    rclpy.spin_once(n, timeout_sec=0.1)
end = time.time() + delay
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
t = None
while t is None and time.time() - t0 < 700:
    rclpy.spin_once(n, timeout_sec=0.2)
    try:
        t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
    except Exception:
        t = None
m = StuckEvent()
m.stamp = n.get_clock().now().to_msg()
m.cause = StuckEvent.NO_PROGRESS
m.pose.position.x, m.pose.position.y = t.transform.translation.x, t.transform.translation.y
m.pose.orientation = t.transform.rotation
m.scan_ranges = [float(r) for r in S['scan'].ranges] if S['scan'] else []
print(f'[{time.time() - t0:.1f}] publishing synthetic StuckEvent at map ({m.pose.position.x:.2f}, {m.pose.position.y:.2f}), submode {S["sub"]}', flush=True)
for _ in range(3):
    pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.1)
time.sleep(0.5)
