#!/usr/bin/env python3
"""Local-only (Art. V). Drives the robot into the kitchen north wall in stepping mode, the same way the wheel bridge does
(float signals <handle>leftVel / <handle>rightVel, consumed by /myRobot/python_controler) and logs pose and speed every step.
Needs /myRobot loaded (bridge_live_setup.py --no-start) and the stopped simulation of tools/sim.sh. Never saves a scene.
Usage: wall_stop_check.py [--solid] [--x 2.0 --y 4.3 --heading 90 --speed 0.2 --seconds 20] [--csv OUT]
Prints steps/s, the final pose, the maximum speed and the plateau y; exits 1 when the final y is above --max-y
(default: not checked, exit 0). The wheel signals are set back to 0 before the simulation stops."""
import argparse, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from solid_walls import ensure_solid_walls

ap = argparse.ArgumentParser()
ap.add_argument('--solid', action='store_true'); ap.add_argument('--x', type=float, default=2.0); ap.add_argument('--y', type=float, default=4.3)
ap.add_argument('--heading', type=float, default=90.0); ap.add_argument('--speed', type=float, default=0.2); ap.add_argument('--seconds', type=float, default=20.0)
ap.add_argument('--max-y', type=float); ap.add_argument('--sign', type=float, default=1.0); ap.add_argument('--csv')
a = ap.parse_args()
sim = RemoteAPIClient().require('sim')
robot = sim.getObject('/myRobot')
if sim.getSimulationState() != sim.simulation_stopped:
    raise SystemExit('stop the simulation first')
if a.solid:
    print('solid walls:', ensure_solid_walls(sim))
sim.setObjectPosition(robot, -1, [a.x, a.y, 0.08]); sim.setObjectOrientation(robot, -1, [0, 0, math.radians(a.heading - 90)])
sim.setStepping(True); sim.startSimulation()
rows, t0 = [], time.time()
try:
    prev = None
    for i in range(int(a.seconds / sim.getSimulationTimeStep())):
        sim.setFloatSignal(f'{robot}leftVel', a.sign * a.speed); sim.setFloatSignal(f'{robot}rightVel', a.sign * a.speed)
        sim.step()
        p = sim.getObjectPosition(robot, -1); t = sim.getSimulationTime()
        v = 0.0 if prev is None else math.hypot(p[0] - prev[0], p[1] - prev[1]) / (t - prev[3])
        prev = (p[0], p[1], p[2], t)
        rows.append((t, p[0], p[1], p[2], v))
finally:
    for n in ('leftVel', 'rightVel'):
        sim.setFloatSignal(f'{robot}{n}', 0.0)
    sim.stopSimulation(); time.sleep(1); sim.setStepping(False)
wall = time.time() - t0
if a.csv:
    open(a.csv, 'w').write('t,x,y,z,speed\n' + ''.join('%.3f,%.4f,%.4f,%.4f,%.4f\n' % r for r in rows))
for r in rows[::20]: print('t %.2f x %.3f y %.3f z %.3f v %.3f' % r)
ys = [r[2] for r in rows]; zs = [r[3] for r in rows]; vs = [r[4] for r in rows]
print('steps/s %.1f, final y %.3f, max y %.3f, z range %.3f..%.3f, max speed %.3f, last-3s mean speed %.3f' % (
    len(rows) / wall, ys[-1], max(ys), min(zs), max(zs), max(vs), sum(vs[-60:]) / len(vs[-60:])))
if a.max_y is not None and ys[-1] > a.max_y:
    raise SystemExit(1)
