#!/usr/bin/env python3
"""Does a robot turning exactly on the spot make slam_toolbox process scans? (local-only, Art. V; runs in the ROS container with the
bridges and the mapping stack up.) Turns by --angle rad on /myRobot/mux/teleop (angular only), reads the ground-truth
odometry (/myrobot/odom) for the heading and the translation drift, and counts graph nodes before and after.
Usage: slam_spot_turn.py [--angle 3.5] [--ang 0.6]"""
import argparse, math, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
ap = argparse.ArgumentParser(); ap.add_argument('--angle', type=float, default=3.5); ap.add_argument('--ang', type=float, default=0.6); a = ap.parse_args()
rclpy.init(); n = Node('spot_turn'); pub = n.create_publisher(Twist, '/myRobot/mux/teleop', 10)
st = {'odom': None, 'g': None}
n.create_subscription(Odometry, '/myrobot/odom', lambda m: st.__setitem__('odom', m), 10)
n.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', lambda m: st.__setitem__('g', m), 1)
spin = lambda s=0.1: rclpy.spin_once(n, timeout_sec=s)
nodes = lambda: sum(1 for m in st['g'].markers if m.type == 2 and m.ns == 'slam_toolbox') if st['g'] else 0
yaw = lambda m: 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)
for _ in range(60): spin()
p0 = st['odom'].pose.pose.position; y0 = yaw(st['odom']); n0 = nodes(); last = y0; turned = 0.0; drift = 0.0
print('before: nodes', n0, 'yaw', round(y0, 3), flush=True)
while turned < a.angle:
    t = Twist(); t.angular.z = a.ang; pub.publish(t); spin(0.05)
    y = yaw(st['odom']); turned += (y - last + math.pi) % (2 * math.pi) - math.pi; last = y
    p = st['odom'].pose.pose.position; drift = max(drift, math.hypot(p.x - p0.x, p.y - p0.y))
pub.publish(Twist())
for _ in range(100): spin()          # let the last scans be processed (about 10 wall s)
print(f'turned {turned:.2f} rad, max translation drift {drift * 1000:.1f} mm, nodes after {nodes()} (before {n0}), added {nodes() - n0}')
