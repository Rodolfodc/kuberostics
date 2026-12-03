#!/usr/bin/env python3
"""Local-only (Art. V). Timed ENVIRONMENT events for the autonomous mission run. It acts on the scene only, the way a person would
put a toy or a door stop on the floor in front of a vacuum cleaner; it never commands the robot (no Twist, no StuckEvent, no ROS).

Event 1 (obstacle): when the supervisor reports CLEANING/COVERING, the robot has moved at least MIN_TRAVEL m from the dock and is
driving (speed above MIN_SPEED m/s), a static, respondable low box is created in its direction of travel, AHEAD m in front of the
robot centre. The box is LOW (HEIGHT m): its top is below the laser plane (z 0.24) so the costmap never sees it and Nav2 keeps pushing
into it, but it is taller than the chassis underside (z 0.03) and the wheel axle (0.05), so the robot physically stops. That is the
case the real stuck_detector exists for (command without motion). Only the scene is changed; the scene file is not touched.
Event 2 (pick-up): after the supervisor leaves CLEANING/ESCAPING for CLEANING/COVERING ("escape succeeded") the box is removed
(the person picks the toy up), so the coverage can go on. `--keep` leaves it in place.

The supervisor state is read from <logs>/timeline.csv, written by mission_monitor.py (a recorder, it commands nothing).
Events are appended to <logs>/scene_events.csv (wall_s, sim_s, event, detail).
Usage: mission_scene_events.py LOGS_DIR [--ahead 0.32] [--height 0.08] [--width 0.40] [--depth 0.12] [--min-travel 1.0]
                               [--delay 0] [--keep] [--timeout 1500]"""
import argparse
import csv
import math
import os
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ap = argparse.ArgumentParser()
ap.add_argument('logs')
ap.add_argument('--ahead', type=float, default=0.32)
ap.add_argument('--height', type=float, default=0.08)
ap.add_argument('--width', type=float, default=0.40)
ap.add_argument('--depth', type=float, default=0.12)
ap.add_argument('--min-travel', type=float, default=1.0)
ap.add_argument('--min-speed', type=float, default=0.15)
ap.add_argument('--delay', type=float, default=0.0, help='sim seconds to wait after the conditions hold')
ap.add_argument('--keep', action='store_true')
ap.add_argument('--timeout', type=float, default=1500.0)
args = ap.parse_args()

sim = RemoteAPIClient().require('sim')
robot = sim.getObject('/myRobot')
t0 = time.time()
events = open(os.path.join(args.logs, 'scene_events.csv'), 'a', newline='', buffering=1)
ev = csv.writer(events)
if events.tell() == 0:
    ev.writerow(['wall_s', 'sim_s', 'event', 'detail'])


def log(event, detail=''):
    ev.writerow([round(time.time() - t0, 1), round(sim.getSimulationTime(), 2), event, detail])
    print(f'[{time.time() - t0:7.1f}] {event} {detail}', flush=True)


def submodes():
    """The list of (value, detail) of the submode rows of the timeline, in order."""
    path = os.path.join(args.logs, 'timeline.csv')
    try:
        with open(path, newline='') as f:
            return [(r[3], r[4]) for r in csv.reader(f) if len(r) >= 5 and r[2] == 'submode']
    except OSError:
        return []


def pose():
    x, y, _ = sim.getObjectPosition(robot, -1)
    return x, y, sim.getSimulationTime()


def forward_yaw():
    """World direction of the robot's front (the model's front is +y of its frame, as in mission_monitor.py)."""
    return sim.getObjectOrientation(robot, -1)[2] + math.pi / 2.0


def wait(cond, what, step=0.5):
    while time.time() - t0 < args.timeout:
        if cond():
            return True
        time.sleep(step)
    log('timeout', what)
    return False


dock = pose()[:2]
log('waiting', 'for CLEANING/COVERING')
if not wait(lambda: any(v == 'CLEANING/COVERING' for v, _ in submodes()), 'covering'):
    raise SystemExit(2)
state = {'moving': None}


def driving_away():
    """Robot at least min-travel from the dock and moving: remember the direction of motion over the last samples."""
    (x1, y1, s1) = pose()
    time.sleep(2.0)
    (x2, y2, s2) = pose()
    dist = math.hypot(x2 - x1, y2 - y1)
    speed = dist / max(s2 - s1, 1e-3)
    far = math.hypot(x2 - dock[0], y2 - dock[1]) >= args.min_travel
    heading = math.atan2(y2 - y1, x2 - x1)
    aligned = abs(math.atan2(math.sin(heading - forward_yaw()), math.cos(heading - forward_yaw()))) < 0.35   # driving straight ahead, not turning
    if far and speed >= args.min_speed and dist > 1e-3 and aligned:
        state['moving'] = (x2, y2, heading, speed)
        return True
    return False


if not wait(driving_away, 'driving away from the dock'):
    raise SystemExit(2)
if args.delay > 0:
    end = sim.getSimulationTime() + args.delay
    while sim.getSimulationTime() < end:
        time.sleep(0.5)
x, y, heading, speed = state['moving']
x, y, _ = pose()                                   # fresh position, the heading is the direction of travel measured above
bx, by = x + args.ahead * math.cos(heading), y + args.ahead * math.sin(heading)
box = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [args.depth, args.width, args.height], 0)
sim.setObjectAlias(box, 'floor_obstacle')
sim.setObjectPosition(box, -1, [bx, by, args.height / 2.0])
sim.setObjectOrientation(box, -1, [0.0, 0.0, heading])
sim.setObjectInt32Param(box, sim.shapeintparam_static, 1)
sim.setObjectInt32Param(box, sim.shapeintparam_respondable, 1)
sim.resetDynamicObject(box)
log('obstacle_placed', f'box {args.depth}x{args.width}x{args.height} m at ({bx:.2f}, {by:.2f}) heading {heading:.2f} rad, '
                       f'robot at ({x:.2f}, {y:.2f}) moving {speed:.2f} m/s, {args.ahead} m ahead of the robot centre')
if args.keep:
    raise SystemExit(0)

seen_escape = {'n': len([1 for v, _ in submodes() if v == 'CLEANING/ESCAPING'])}


def escape_over():
    rows = submodes()
    escapes = [i for i, (v, _) in enumerate(rows) if v == 'CLEANING/ESCAPING']
    return len(escapes) > seen_escape['n'] and rows[-1][0] == 'CLEANING/COVERING' and escapes[-1] < len(rows) - 1


log('waiting', 'for the escape to finish (CLEANING/ESCAPING then CLEANING/COVERING)')
if wait(escape_over, 'escape over'):
    time.sleep(2.0)
    sim.removeObjects([box])
    log('obstacle_removed', 'a person picks the box up after the escape')
