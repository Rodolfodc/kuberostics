#!/usr/bin/env python3
"""Drives the simulated robot along a fixed House route for the SLAM validation (local-only, Art. V).
Runs inside the ROS container (needs rclpy and coppeliasim_zmqremoteapi_client; the bridges and the mapping stack are up).
Publishes unstamped Twist (0.2 m/s, 0.6 rad/s) on /myRobot/mux/teleop, steering on the simulator ground-truth pose
(a script stand-in for a human at the keyboard; SLAM itself never sees the ground truth). Stops a leg when the front
laser range falls under --min-front. Logs ground truth, odometry and the map -> my_robot_odom TF to OUT.json.
Usage: slam_route_drive.py OUT.json [--route livingroom_kitchen]"""
import argparse, json, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

LIN, ANG = 0.2, 0.6
# World (simulator) coordinates. The robot starts in the livingroom; the doorway to the kitchen is at x 2.9..3.8, y 0
# (the open door leaf stands at x 3.85, y -0.95..-0.05); the kitchen island and stools fill x 0..2.8, y 2.7..4.0.
ROUTES = {'livingroom_kitchen': [
    (2.0, -1.75), (2.0, -0.7), (3.3, -0.7), (3.3, 0.6), (3.5, 2.0), (3.6, 4.2), (3.5, 2.0), (1.5, 2.0), (0.5, 1.5),
    (0.5, 0.6), (3.3, 0.6), (3.3, -0.7), (2.0, -0.7), (2.0, -1.75), (3.35, -1.75)],
    # second part, started where the first stopped (something west of x 0.9, y 1.4 blocks the leg south of (0.5, 1.5))
    'return': [(1.5, 2.0), (3.5, 2.0), (3.3, 0.6), (3.3, -0.7), (2.0, -0.7), (2.0, -1.75), (3.35, -1.75)]}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Driver(Node):
    def __init__(self, min_front):
        super().__init__('slam_route_drive')
        self.pub = self.create_publisher(Twist, '/myRobot/mux/teleop', 10)
        self.front = 9.9; self._prev_q = 9.9; self.odom = None; self.min_front = min_front
        self.create_subscription(LaserScan, '/scan', self._scan, QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/myrobot/odom', lambda m: setattr(self, 'odom', m), 10)
        self.tfb = Buffer(); TransformListener(self.tfb, self)
        sim = RemoteAPIClient().require('sim'); self.sim = sim; self.robot = sim.getObject('/myRobot')
        self.log = {'gt': [], 'tf': [], 'events': [], 'odom': []}

    def _scan(self, m):
        # Front range = 25th percentile of the +-15 degree sector, accepted only when two scans in a row agree
        # (one short beam among cluttered furniture does not stop the leg; --min-front 0.08 effectively disables it).
        n = len(m.ranges); c = n // 2; k = max(1, int(math.radians(15) / m.angle_increment))
        r = sorted(x for x in m.ranges[c - k:c + k + 1] if math.isfinite(x) and x > m.range_min)
        q = r[len(r) // 4] if r else 9.9
        self.front = max(q, self._prev_q); self._prev_q = q

    def gt(self):
        x, y, _ = self.sim.getObjectPosition(self.robot, -1)
        return x, y, wrap(self.sim.getObjectOrientation(self.robot, -1)[2] + math.pi / 2)

    def send(self, v, w):
        t = Twist(); t.linear.x = v; t.angular.z = w; self.pub.publish(t)

    def sample(self):
        x, y, h = self.gt(); t = time.time()
        self.log['gt'].append([t, x, y, h])
        if self.odom:
            p = self.odom.pose.pose.position; q = self.odom.pose.pose.orientation
            self.log['odom'].append([t, p.x, p.y, 2 * math.atan2(q.z, q.w)])
        try:
            tr = self.tfb.lookup_transform('map', 'my_robot_odom', rclpy.time.Time())
            q = tr.transform.rotation
            self.log['tf'].append([t, tr.transform.translation.x, tr.transform.translation.y, 2 * math.atan2(q.z, q.w)])
        except Exception:
            pass

    def spin(self, dt=0.05):
        rclpy.spin_once(self, timeout_sec=dt); self.sample()

    def stop(self, secs=1.0):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(0.0, 0.0); self.spin(0.05)

    def goto(self, wx, wy, limit=150.0):
        t_end = time.time() + limit
        while True:
            if time.time() > t_end:
                self.stop(1.0); self.log['events'].append(['leg_timeout', time.time(), wx, wy]); return False
            self.spin(); x, y, h = self.gt()
            d = math.hypot(wx - x, wy - y)
            if d < 0.08:
                self.stop(0.5); return True
            err = wrap(math.atan2(wy - y, wx - x) - h)
            if abs(err) > 0.25:                      # rotate in place first
                self.send(0.0, math.copysign(ANG, err)); continue
            if self.front < self.min_front:
                self.stop(1.0); self.log['events'].append(['front_blocked', time.time(), x, y, self.front, wx, wy])
                self.get_logger().warn(f'front {self.front:.2f} m at ({x:.2f},{y:.2f}): leg to ({wx},{wy}) abandoned')
                return False
            self.send(LIN, max(-ANG, min(ANG, 1.5 * err)))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--route', default='livingroom_kitchen')
    ap.add_argument('--min-front', type=float, default=0.30); a = ap.parse_args()
    rclpy.init(); d = Driver(a.min_front)
    for _ in range(40):
        d.spin(0.1)
    d.log['start_gt'] = d.gt(); t0 = time.time()
    for i, (wx, wy) in enumerate(ROUTES[a.route]):
        ok = d.goto(wx, wy); x, y, h = d.gt()
        print(f'wp {i} ({wx},{wy}) {"ok" if ok else "BLOCKED"} gt=({x:.2f},{y:.2f},{h:.2f}) wall {time.time() - t0:.0f}s', flush=True)
        json.dump(d.log, open(a.out, 'w'))
    d.stop(2.0); d.log['end_gt'] = d.gt(); json.dump(d.log, open(a.out, 'w')); print('DONE', flush=True)


main()
