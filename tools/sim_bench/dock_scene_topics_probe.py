#!/usr/bin/env python3
"""Local-only (Art. V), runs INSIDE a ROS 2 container: prints one line per message of the course charging-base and battery topics
(/myRobot/charging_base/strengthSignal, /myRobot/charging_base/relativeAngle, /myRobot/battery_state) with the wall time, so a
host-side pose log can be matched. Usage: dock_scene_topics_probe.py SECONDS"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32


class Probe(Node):
    def __init__(self):
        super().__init__('dock_scene_topics_probe')
        self.create_subscription(Float32, '/myRobot/charging_base/strengthSignal', lambda m: self.out('strength', m.data), 10)
        self.create_subscription(Float32, '/myRobot/charging_base/relativeAngle', lambda m: self.out('angle', m.data), 10)
        self.create_subscription(BatteryState, '/myRobot/battery_state', self.batt, 10)
        self._last_status = None

    @staticmethod
    def out(kind, value):
        print('%.3f %s %.4f' % (time.time(), kind, value), flush=True)

    def batt(self, m):
        if m.power_supply_status != self._last_status:      # print only changes (the topic is 10 Hz)
            self._last_status = m.power_supply_status
            print('%.3f battery status=%d (1 charging, 2 discharging, 3 not charging, 4 full) percentage=%.1f' % (time.time(), m.power_supply_status, m.percentage), flush=True)


def main():
    rclpy.init()
    n = Probe()
    end = time.time() + float(sys.argv[1])
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.2)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
