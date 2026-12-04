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
ap.add_argument('--height', type=float, default=None, help='box height (m); default 0.08 for the low box (below the laser plane), 0.30 for --trap')
ap.add_argument('--width', type=float, default=0.40)
ap.add_argument('--depth', type=float, default=0.12)
ap.add_argument('--min-travel', type=float, default=1.0)
ap.add_argument('--min-speed', type=float, default=0.15)
ap.add_argument('--delay', type=float, default=0.0, help='sim seconds to wait after the conditions hold')
ap.add_argument('--keep', action='store_true')
ap.add_argument('--timeout', type=float, default=1500.0)
ap.add_argument('--trap', action='store_true',
                help='U-shaped trap of 3 TALL static boxes the laser sees, open behind the robot, instead of the one low box')
ap.add_argument('--gap', type=float, default=0.46, help='trap: inner width between the two arms (m); the robot is about 0.36 m wide')
ap.add_argument('--front', type=float, default=0.30, help='trap: distance from the robot centre to the inner face of the front wall (m)')
ap.add_argument('--back', type=float, default=0.25, help='trap: how far the arms reach behind the robot centre (m)')
ap.add_argument('--thick', type=float, default=0.05)
ap.add_argument('--max-sim-s', type=float, default=150.0, help='boxes are taken away at the latest this many simulation seconds after they were placed')
ap.add_argument('--check-clean', action='store_true', help='only report whether any floor_obstacle/trap box is left in the scene; exit 1 if so')
args = ap.parse_args()
if args.height is None:
    args.height = 0.30 if args.trap else 0.08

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




def leftovers():
    out = []
    for alias in ('floor_obstacle', 'trap_front', 'trap_left', 'trap_right'):
        try:
            out.append(sim.getObject('/' + alias))
        except Exception:
            pass
    return out


if args.check_clean:
    left = leftovers()
    print('boxes left in the scene:', len(left))
    raise SystemExit(1 if left else 0)
dock = pose()[:2]
log('waiting', 'for CLEANING/COVERING or CLEANING/EXPLORING')
ACTIVE = ('CLEANING/COVERING', 'CLEANING/EXPLORING')       # the robot is driving its job (cleaning rows or the exploration)
if not wait(lambda: any(v in ACTIVE for v, _ in submodes()), 'covering or exploring'):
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
boxes = []
import signal
signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))      # kill = clean up the boxes too


def add_box(alias, size, wx, wy, yaw):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size, 0)
    sim.setObjectAlias(h, alias)
    sim.setObjectPosition(h, -1, [wx, wy, size[2] / 2.0])
    sim.setObjectOrientation(h, -1, [0.0, 0.0, yaw])
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
    sim.resetDynamicObject(h)
    boxes.append(h)


def to_world(fx, fy):
    """Robot-frame point (x along the travel direction, y to the left) to world, around the robot position (x, y)."""
    return x + fx * math.cos(heading) - fy * math.sin(heading), y + fx * math.sin(heading) + fy * math.cos(heading)


if args.trap:
    # U trap in the robot frame (x ahead, y left), open behind: front wall with its inner face `front` ahead of the robot centre,
    # two arms with inner faces +-gap/2 from the axis, from `back` behind the centre to the front wall. All TALL (above the laser
    # plane z 0.24), static and respondable.
    t, g, hgt = args.thick, args.gap, args.height
    arm_len = args.front + args.back + t
    arm_cx = (args.front + t - args.back) / 2.0
    wx, wy = to_world(args.front + t / 2.0, 0.0)
    add_box('trap_front', [t, g + 2 * t, hgt], wx, wy, heading)
    for alias, side in (('trap_left', 1.0), ('trap_right', -1.0)):
        wx, wy = to_world(arm_cx, side * (g / 2.0 + t / 2.0))
        add_box(alias, [arm_len, t, hgt], wx, wy, heading)
    log('trap_placed', f'U trap: inner width {g} m, front wall {args.front} m ahead of the robot centre, arms {args.back} m behind it, '
                       f'{hgt} m high, {t} m thick, opening behind; robot at ({x:.2f}, {y:.2f}) heading {heading:.2f} rad moving {speed:.2f} m/s')
else:
    bx, by = x + args.ahead * math.cos(heading), y + args.ahead * math.sin(heading)
    add_box('floor_obstacle', [args.depth, args.width, args.height], bx, by, heading)
    log('obstacle_placed', f'box {args.depth}x{args.width}x{args.height} m at ({bx:.2f}, {by:.2f}) heading {heading:.2f} rad, '
                           f'robot at ({x:.2f}, {y:.2f}) moving {speed:.2f} m/s, {args.ahead} m ahead of the robot centre')
if args.keep:
    raise SystemExit(0)

seen_escape = {'n': len([1 for v, _ in submodes() if v == 'CLEANING/ESCAPING'])}
placed_at = sim.getSimulationTime()


def escape_over():
    rows = submodes()
    escapes = [i for i, (v, _) in enumerate(rows) if v == 'CLEANING/ESCAPING']
    return len(escapes) > seen_escape['n'] and rows[-1][0] in ACTIVE and escapes[-1] < len(rows) - 1


def take_away_now():
    """The escape is over, or the robot is on its way to the dock (a box must never be left near the dock pocket), or time ran out."""
    rows = submodes()
    docking = bool(rows) and rows[-1][0].startswith('AUTODOCKING')
    return escape_over() or docking or sim.getSimulationTime() - placed_at > args.max_sim_s


log('waiting', 'for the escape to finish (or the dock, or the time limit)')
try:
    reason = 'escape over' if wait(take_away_now, 'escape over') else 'timeout'
    if reason == 'escape over':
        time.sleep(2.0)
        rows = submodes()
        reason = 'dock' if rows and rows[-1][0].startswith('AUTODOCKING') else (
            'escape over' if escape_over() else 'time limit')
finally:
    sim.removeObjects([h for h in boxes if sim.isHandle(h)])
    log('obstacle_removed', f'{len(boxes)} box(es) taken away ({reason if "reason" in dir() else "interrupted"}); '
                            f'left in the scene: {len(leftovers())}')
