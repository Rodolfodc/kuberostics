"""Isolates the in-process rclpy tests of vacuum_coverage from every other ROS graph (Art. X).

Discovery is restricted to localhost and the domain ID is picked per process before rclpy.init() reads the
environment. Range reserved for this package: 1-5, disjoint from every other allocation:
sim bridge 6-9, stubs 10-39, safety 40-69, supervisor 70-99, bringup 100-129, sequencer graph 130-159, detection 160-189,
contract tests 190-219, mapping 220-229 (230 and 231: tools/probes and sim bridge scripts, 232: vacuum_cloud_sync tests and the cloud pod; Fast DDS maximum is 232). Domain 0 is the ROS default and is kept free.
The launch_testing test of this package uses the same range through ROS_DOMAIN_ID set here.
"""
import os
import random
import sys

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('ROS_LOCALHOST_ONLY', None)
os.environ['ROS_DOMAIN_ID'] = str(random.SystemRandom().randrange(1, 6))

# Jazzy: the test process runs MultiThreadedExecutors too (fakes, probes) and their main thread busy-spins while a
# ready entity waits for a busy mutually exclusive group, so with the default 5 ms GIL switch interval the fake world
# and the probes starve (measured: 'odometry lost', a 0.2 m reverse taking 4 s, first service answer after 100+ s).
# Same tuning as vacuum_coverage.node_support.tune_gil_switch_interval (value 0.0002). Inlined on purpose: node_support
# imports rclpy at module level, and this conftest also serves the pure-Python tests that run without a ROS install.
if sys.getswitchinterval() > 0.0002:
    sys.setswitchinterval(0.0002)
