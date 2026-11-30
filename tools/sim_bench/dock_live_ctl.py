#!/usr/bin/env python3
"""Calls /myRobot/start_stop (IA368II StartStop) with the command given: `start` or `stop`. Local-only helper. Usage: dock_live_ctl.py start|stop"""
import sys, rclpy
from myrobot_interfaces.srv import StartStop
rclpy.init(); n = rclpy.create_node('dock_live_ctl'); c = n.create_client(StartStop, '/myRobot/start_stop')
assert c.wait_for_service(10.0), 'start_stop service not available'
fut = c.call_async(StartStop.Request(command=sys.argv[1])); rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
print(fut.result())
