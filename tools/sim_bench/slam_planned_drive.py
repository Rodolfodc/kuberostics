#!/usr/bin/env python3
"""Planned multi-room driver for the SLAM validation (local-only, Art. V). Replaces the fixed legs of slam_route_drive.py.
Runs inside the ROS container (rclpy + coppeliasim_zmqremoteapi_client; bridges and mapping stack up).
Plans with A* on a raster of the House walls (WALLS_TRIS.npy, see slam_map_check.py) inflated by the robot radius, and
steers on the simulator ground truth (a stand-in for a human at the keyboard; SLAM never sees it). Stuck recovery: when the
robot has gained less than --progress-m (0.10 m) towards its target, or 0.3 rad of heading error, over --stuck-s wall seconds (default 60), it
backs off 0.25 m, marks a blocked disc 0.45 m ahead of its pose in the planning grid and re-plans the leg; after
--max-retries re-plans the waypoint is skipped. Publishes unstamped Twist on /myRobot/mux/teleop.
Usage: slam_planned_drive.py OUT.json WALLS_TRIS.npy [--route NAME] [--lin 0.2] [--ang 0.6]"""
import argparse, heapq, json, math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from scipy import ndimage
from PIL import Image, ImageDraw

SLICE_Z, RES, X0, Y0, W, H = 0.2, 0.05, -2.5, -4.0, 310, 200
INFLATE_M = 0.30
ROUTES = {
    # livingroom -> doorway -> kitchen -> hall -> narrow room -> east room -> back, then a revisit of the doorway/livingroom
    'rooms': [(2.0, -1.75), (3.3, -0.6), (3.3, 0.9), (3.4, 1.8), (3.6, 4.4), (3.4, 1.8), (3.3, 0.6), (5.2, 0.9), (5.1, 3.5),
              (5.2, 0.9), (7.0, 2.6), (7.0, 0.9), (3.3, 0.6), (3.3, -0.6), (2.0, -1.75), (3.3, -1.75)],
    # in-place turn test: turns of 90 degrees at the start pose, then a short leg
    'turns': [(3.33, -1.75), (2.0, -1.75), (2.0, -0.7), (3.3, -0.7), (3.3, -1.75), (2.0, -1.75), (3.3, -1.75)],
}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def wall_grid(tris):
    ref = Image.new('L', (W, H), 0); d = ImageDraw.Draw(ref)
    for tri in tris:
        zs = tri[:, 2]
        if zs.min() > SLICE_Z or zs.max() < SLICE_Z:
            continue
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if (zs[a] - SLICE_Z) * (zs[b] - SLICE_Z) < 0:
                s = (SLICE_Z - zs[a]) / (zs[b] - zs[a]); pts.append(tri[a, :2] + s * (tri[b, :2] - tri[a, :2]))
        if len(pts) >= 2:
            d.line([((p[0] - X0) / RES, (p[1] - Y0) / RES) for p in pts[:2]], fill=255, width=1)
    return np.array(ref) > 0                      # index [row, col], row = (y - Y0) / RES


def cell(x, y):
    return int((y - Y0) / RES), int((x - X0) / RES)


def centre(r, c):
    return X0 + (c + 0.5) * RES, Y0 + (r + 0.5) * RES


def astar(blocked, start, goal):
    h = lambda a: math.hypot(a[0] - goal[0], a[1] - goal[1])
    openq = [(h(start), 0.0, start, None)]; came = {}; best = {start: 0.0}
    while openq:
        _, g, cur, par = heapq.heappop(openq)
        if cur in came:
            continue
        came[cur] = par
        if cur == goal:
            path = [cur]
            while came[path[-1]] is not None:
                path.append(came[path[-1]])
            return path[::-1]
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if not (dr or dc):
                    continue
                n = (cur[0] + dr, cur[1] + dc)
                if not (0 <= n[0] < H and 0 <= n[1] < W) or blocked[n]:
                    continue
                if dr and dc and (blocked[cur[0] + dr, cur[1]] or blocked[cur[0], cur[1] + dc]):
                    continue
                ng = g + math.hypot(dr, dc)
                if ng < best.get(n, 1e9):
                    best[n] = ng; heapq.heappush(openq, (ng + h(n), ng, n, cur))
    return None


def simplify(path, blocked, free_dist):
    """Greedy line-of-sight shortcut keeping clear of blocked cells."""
    def clear(a, b):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 1.0) + 1
        for i in range(n + 1):
            r = round(a[0] + (b[0] - a[0]) * i / n); c = round(a[1] + (b[1] - a[1]) * i / n)
            if blocked[r, c]:
                return False
        return True
    out = [path[0]]; i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not clear(path[i], path[j]):
            j -= 1
        out.append(path[j]); i = j
    return out


class Driver(Node):
    def __init__(self, walls, lin, ang, stuck_s, progress_m, max_retries):
        super().__init__('slam_planned_drive')
        self.lin, self.ang, self.stuck_s, self.progress_m, self.max_retries = lin, ang, stuck_s, progress_m, max_retries
        self.leg_cap_s = 600.0
        self.pub = self.create_publisher(Twist, '/myRobot/mux/teleop', 10)
        self.front = 9.9; self._prev_q = 9.9; self.odom = None
        self.create_subscription(LaserScan, '/scan', self._scan, QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/myrobot/odom', lambda m: setattr(self, 'odom', m), 10)
        self.tfb = Buffer(); TransformListener(self.tfb, self)
        sim = RemoteAPIClient().require('sim'); self.sim = sim; self.robot = sim.getObject('/myRobot')
        self.log = {'gt': [], 'tf': [], 'events': [], 'odom': []}
        thick = ndimage.binary_dilation(walls, iterations=2)          # close the 0.1-0.2 m gaps of the wall slice
        self.base = ndimage.distance_transform_edt(~thick) * RES < INFLATE_M
        self.extra = np.zeros_like(self.base)

    def _scan(self, m):
        n = len(m.ranges); c = n // 2; k = max(1, int(math.radians(15) / m.angle_increment))
        r = sorted(x for x in m.ranges[c - k:c + k + 1] if math.isfinite(x) and x > m.range_min)
        q = r[len(r) // 4] if r else 9.9
        self.front = max(q, self._prev_q); self._prev_q = q

    def gt(self):
        x, y, _ = self.sim.getObjectPosition(self.robot, -1)
        return x, y, wrap(self.sim.getObjectOrientation(self.robot, -1)[2] + math.pi / 2)

    def send(self, v, w):
        t = Twist(); t.linear.x = float(v); t.angular.z = float(w); self.pub.publish(t)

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

    def hold(self, v, w, secs):
        t_end = time.time() + secs
        while time.time() < t_end:
            self.send(v, w); self.spin(0.05)

    def free_cell(self, x, y):
        """Nearest unblocked cell to (x, y) (a waypoint or the robot may sit inside an inflated margin)."""
        blocked = self.base | self.extra
        r0, c0 = cell(x, y)
        for rad in range(0, 12):
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    r, c = r0 + dr, c0 + dc
                    if 0 <= r < H and 0 <= c < W and not blocked[r, c]:
                        return (r, c)
        return None

    def follow(self, pts, wp):
        """Follow the polyline pts; returns 'ok', 'stuck' or 'timeout'. Progress is only what brings the robot closer to
        its current target (distance down by progress_m, or heading error down by 0.3 rad): wiggling in place is not progress."""
        t_leg = time.time(); ref_t = t_leg; ref_d = ref_e = None
        for (px, py) in pts:
            ref_d = ref_e = None
            while True:
                self.spin(); x, y, h = self.gt(); now = time.time()
                d = math.hypot(px - x, py - y); err = wrap(math.atan2(py - y, px - x) - h)
                if ref_d is None:
                    ref_d, ref_e, ref_t = d, abs(err), now
                if d < ref_d - self.progress_m or abs(err) < ref_e - 0.3:
                    ref_d, ref_e, ref_t = min(d, ref_d), min(abs(err), ref_e), now
                elif now - ref_t > self.stuck_s:
                    self.send(0, 0); return 'stuck'
                if now - t_leg > self.leg_cap_s:
                    self.send(0, 0); return 'timeout'
                if d < 0.12:
                    break
                if abs(err) > 0.25:
                    self.send(0.0, math.copysign(self.ang, err)); continue
                self.send(self.lin, max(-self.ang, min(self.ang, 1.5 * err)))
        return 'ok'

    def goto(self, wx, wy):
        for attempt in range(self.max_retries + 1):
            x, y, h = self.gt(); blocked = self.base | self.extra
            s = self.free_cell(x, y); g = self.free_cell(wx, wy)
            path = astar(blocked, s, g) if s and g else None
            if path is None:
                self.log['events'].append(['no_path', time.time(), x, y, wx, wy]); self.get_logger().warn(f'no path to ({wx},{wy})')
                return False
            pts = [centre(*p) for p in simplify(path, blocked, None)][1:]
            res = self.follow(pts, (wx, wy))
            if res == 'ok':
                self.send(0, 0); self.hold(0, 0, 0.5); return True
            if res == 'timeout':
                self.log['events'].append(['leg_timeout', time.time(), wx, wy]); return False
            x, y, h = self.gt()
            self.log['events'].append(['stuck', time.time(), x, y, h, wx, wy, attempt])
            self.get_logger().warn(f'stuck at ({x:.2f},{y:.2f}) towards ({wx},{wy}), attempt {attempt}: back off and re-plan')
            self.hold(-0.1, 0.0, 12.0)                     # about 0.2 m back (12 wall s = 2 s of robot time at a real-time factor 0.17)
            self.hold(0, 0, 0.5)
            bx, by, bh = self.gt()
            ox, oy = bx + 0.45 * math.cos(bh), by + 0.45 * math.sin(bh)     # the obstacle that stopped us is ahead
            rr, cc = cell(ox, oy); yy, xx = np.ogrid[:H, :W]
            self.extra |= (yy - rr) ** 2 + (xx - cc) ** 2 <= 8 ** 2
        self.send(0, 0); return False


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('walls'); ap.add_argument('--route', default='rooms')
    ap.add_argument('--lin', type=float, default=0.2); ap.add_argument('--ang', type=float, default=0.6)
    ap.add_argument('--stuck-s', type=float, default=60.0); ap.add_argument('--progress-m', type=float, default=0.10)
    ap.add_argument('--max-retries', type=int, default=3); a = ap.parse_args()
    rclpy.init(); d = Driver(wall_grid(np.load(a.walls)), a.lin, a.ang, a.stuck_s, a.progress_m, a.max_retries)
    for _ in range(40):
        d.spin(0.1)
    d.log['start_gt'] = d.gt(); t0 = time.time()
    for i, (wx, wy) in enumerate(ROUTES[a.route]):
        ok = d.goto(wx, wy); x, y, h = d.gt()
        print(f'wp {i} ({wx},{wy}) {"ok" if ok else "BLOCKED"} gt=({x:.2f},{y:.2f},{h:.2f}) wall {time.time() - t0:.0f}s', flush=True)
        json.dump(d.log, open(a.out, 'w'))
    d.hold(0, 0, 2.0); d.log['end_gt'] = d.gt(); json.dump(d.log, open(a.out, 'w')); print('DONE', flush=True)


main()
