#!/usr/bin/env python3
"""Local-only (Art. V). Prints the Nav2 local and global costmap values (0..100, -1 unknown) around a point of the map frame, for
diagnosing dock collision aborts. Run in the container. Usage: mission_costmap_dump.py X Y [half_width_m=0.7]"""
import sys, time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
x, y = float(sys.argv[1]), float(sys.argv[2]); hw = float(sys.argv[3]) if len(sys.argv) > 3 else 0.7
rclpy.init(); n = rclpy.create_node('costmap_dump'); got = {}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for name in ('/local_costmap/costmap', '/global_costmap/costmap'):
    n.create_subscription(OccupancyGrid, name, lambda m, name=name: got.__setitem__(name, m), q)
t = time.time()
while len(got) < 2 and time.time() - t < 20:
    rclpy.spin_once(n, timeout_sec=0.2)
for name, m in got.items():
    i = m.info
    print(name, 'frame', m.header.frame_id, 'origin', round(i.origin.position.x, 2), round(i.origin.position.y, 2), 'res', i.resolution, i.width, 'x', i.height)
    for j in range(int((y + hw - i.origin.position.y) / i.resolution), int((y - hw - i.origin.position.y) / i.resolution) - 1, -2):
        row = ''
        for k in range(int((x - hw - i.origin.position.x) / i.resolution), int((x + hw - i.origin.position.x) / i.resolution) + 1):
            v = m.data[j * i.width + k] if 0 <= j < i.height and 0 <= k < i.width else -1
            row += '?' if v < 0 else '#' if v >= 99 else '+' if v >= 50 else '-' if v > 0 else '.'
        print('%6.2f %s' % (i.origin.position.y + (j + .5) * i.resolution, row))
