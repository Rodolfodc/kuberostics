#!/usr/bin/env python3
"""Counts nodes and edges of the slam_toolbox pose graph (local-only, Art. V; runs in the ROS container).
Edges beyond the sequential chain (edges > nodes - 1) are loop closures. Usage: slam_graph_dump.py"""
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import MarkerArray
rclpy.init(); n = Node('graph_dump'); got = []
n.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', got.append, QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
t = time.time()
while time.time() - t < 15 and not got:
    rclpy.spin_once(n, timeout_sec=0.5)
if not got:
    print('no graph message'); raise SystemExit(1)
nodes = sum(1 for m in got[-1].markers if m.type == 2 and m.ns == 'slam_toolbox')   # one sphere per graph node
edges = sum(len(m.points) // 2 for m in got[-1].markers if m.type == 5 and m.ns == 'slam_toolbox_edges')
print('nodes', nodes, 'edges', edges, 'edges beyond the chain', edges - max(nodes - 1, 0))
