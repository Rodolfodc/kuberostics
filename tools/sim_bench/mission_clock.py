#!/usr/bin/env python3
"""Local-only (Art. V). Publishes /clock (rosgraph_msgs/Clock) from the CoppeliaSim simulation time, so a node that is switched to
use_sim_time follows the simulation instead of the wall clock. It exists for ONE node: the IA368II myrobot_server (see
mission_stack.sh), whose battery model drains per timer tick. It is bench infrastructure, not a product topic: /clock is not in
topics.yaml and nothing but /myrobot subscribes to it (every other node keeps use_sim_time false).
Runs inside the mission container. Usage: mission_clock.py [rate_hz=20]"""
import os
import sys
import threading
import time

import rclpy
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from rosgraph_msgs.msg import Clock

RATE = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
# BATTERY_CLOCK_SCALE k > 1 publishes simulation_time / k: the battery of /myrobot (one timer tick = 0.002 per 0.2 s of ITS clock) then
# drains, and charges, k times slower per simulation second (bench setting, reported in the verdict). Default 1 = simulation time.
SCALE = float(os.environ.get('BATTERY_CLOCK_SCALE', '1'))
state = {'sim': None}


def poll():
    sim = RemoteAPIClient().require('sim')
    while True:
        try:
            state['sim'] = sim.getSimulationTime()
        except Exception as exc:
            print(f'sim read failed: {exc!r}', flush=True)
        time.sleep(0.02)


rclpy.init()
node = rclpy.create_node('mission_clock')
pub = node.create_publisher(Clock, '/clock', 10)
threading.Thread(target=poll, daemon=True).start()
last = None
while rclpy.ok():
    t = state['sim']
    t = None if t is None else t / SCALE
    if t is not None and t != last:
        msg = Clock()
        msg.clock.sec = int(t)
        msg.clock.nanosec = int((t - int(t)) * 1e9)
        pub.publish(msg)
        last = t
    time.sleep(1.0 / RATE)
