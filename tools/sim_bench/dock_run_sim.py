#!/usr/bin/env python3
"""Local-only (Art. V) simulator control for the docking validation, on the tools/sim.sh working copy only (nothing saves
a scene). Needs /chargingBase (dock_scene_setup.py add) for `table`. World frame is the simulator one; `--heading` is
the world direction of the robot front in degrees (the model front is local +y, so model yaw = heading - 90).

  dock_run_sim.py load-robot [--model .sim/myRobotLaserFixed.ttm]   (simulation stopped)
  dock_run_sim.py state | start-paused | pause | resume | stop | rtf [--seconds 20]
  dock_run_sim.py display on|off
  dock_run_sim.py pose
  dock_run_sim.py teleport X Y --heading H
  dock_run_sim.py collide X Y [X Y ...]   (robot-sized cylinder against /house, simulation stopped)
  dock_run_sim.py table                   (beacon strength vs distance and angle, stepping, ends stopped)
"""
import argparse
import math
import os
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
PORT = 23000
ROBOT_Z = 0.08

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('cmd', choices=['load-robot', 'state', 'start-paused', 'pause', 'resume', 'stop', 'rtf', 'display', 'pose',
                                'teleport', 'collide', 'table'])
ap.add_argument('values', nargs='*')
ap.add_argument('--heading', type=float, default=90.0)
ap.add_argument('--seconds', type=float, default=20.0)
ap.add_argument('--model', default=os.path.join(REPO, '.sim', 'myRobotLaserFixed.ttm'))
a = ap.parse_args()
sim = RemoteAPIClient(port=PORT).require('sim')
opened = os.path.realpath(sim.getStringParam(sim.stringparam_scene_path_and_name))
if opened != os.path.realpath(os.path.join(REPO, '.sim', f'scene-{PORT}.ttt')):
    raise SystemExit(f'refusing: the open scene is {opened}, not the working copy')


def find(path):
    try:
        return sim.getObject(path)
    except Exception:
        return None


def need_stopped():
    if sim.getSimulationState() != sim.simulation_stopped:
        raise SystemExit('stop the simulation first')


def describe_pose():
    robot = sim.getObject('/myRobot')
    x, y, _ = sim.getObjectPosition(robot, sim.handle_world)
    heading = math.degrees(sim.getObjectOrientation(robot, sim.handle_world)[2]) + 90.0
    return 'world x %.3f y %.3f heading %.1f deg, simulation state %d, t %.2f s' % (
        x, y, (heading + 180) % 360 - 180, sim.getSimulationState(), sim.getSimulationTime())


def place(x, y, heading_deg):
    robot = sim.getObject('/myRobot')
    sim.setObjectPosition(robot, sim.handle_world, [x, y, ROBOT_Z])
    sim.setObjectOrientation(robot, sim.handle_world, [0.0, 0.0, math.radians(heading_deg - 90.0)])
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.resetDynamicObject(robot | sim.handleflag_model)


def beacon_table():
    need_stopped()
    robot, beam = sim.getObject('/myRobot'), sim.getObject('/chargingBase/ir_beam')
    origin = sim.getObjectPosition(beam, sim.handle_world)
    m = sim.getObjectMatrix(beam, sim.handle_world)
    axis = (m[2], m[6])
    left = (-axis[1], axis[0])
    offset = sim.getObjectPosition(sim.getObject('/myRobot/dockingSensor'), robot)[1]
    facing = math.degrees(math.atan2(-axis[1], -axis[0]))
    cases = [(d, 0.0, 0.0) for d in (0.2, 0.5, 1.0, 1.5, 2.0)]
    cases += [(d, t, 0.0) for d in (0.5, 1.0, 1.5) for t in (5.0, 10.0)]
    cases += [(1.0, 15.0, 0.0), (1.0, 20.0, 0.0), (1.0, 30.0, 0.0), (2.2, 0.0, 0.0)]
    cases += [(1.0, 0.0, 10.0), (1.0, 0.0, -10.0)]
    name = str(robot)
    sim.setStepping(True)
    sim.startSimulation()
    print('| sensor distance d (m) | bearing off beam axis (deg) | robot heading error (deg) | 1 - d/2 | strength | relative angle (rad) |')
    print('|---|---|---|---|---|---|')
    try:
        for d, bearing, err in cases:
            t = math.radians(bearing)
            along, side = d * math.cos(t), d * math.sin(t)
            sx = origin[0] + axis[0] * along + left[0] * side
            sy = origin[1] + axis[1] * along + left[1] * side
            heading = facing + err
            h = math.radians(heading)
            place(sx - math.cos(h) * offset, sy - math.sin(h) * offset, heading)
            sim.clearFloatSignal(name + 'StrengthSignal')
            sim.clearFloatSignal(name + 'RelativeAngle')
            for _ in range(3):
                sim.setInt32Signal('Beacon', robot)
                sim.step()
            s, ang = sim.getFloatSignal(name + 'StrengthSignal'), sim.getFloatSignal(name + 'RelativeAngle')
            print('| %.2f | %.0f | %.0f | %.3f | %s | %s |' % (
                d, bearing, err, 1 - d / 2, 'none' if s is None else '%.3f' % s, 'none' if ang is None else '%.3f' % ang))
    finally:
        sim.stopSimulation()
        sim.setStepping(False)      # a client that leaves with stepping on freezes the next run and the Remote API


if a.cmd == 'load-robot':
    need_stopped()
    if find('/myRobot') is None:
        sim.loadModel(os.path.abspath(a.model))
    print('robot loaded; realtime=%s display=%s' % (sim.getBoolParam(sim.boolparam_realtime_simulation),
                                                    sim.getBoolParam(sim.boolparam_display_enabled)))
elif a.cmd == 'state':
    print(describe_pose() if find('/myRobot') is not None else 'state %d' % sim.getSimulationState())
elif a.cmd == 'start-paused':
    sim.startSimulation()
    time.sleep(1.0)
    sim.pauseSimulation()
    time.sleep(1.0)
    print(describe_pose())
elif a.cmd == 'pause':
    sim.pauseSimulation()
    time.sleep(3.0)
    print(describe_pose())
elif a.cmd == 'resume':
    sim.startSimulation()
    time.sleep(2.0)
    print(describe_pose())
elif a.cmd == 'stop':
    sim.stopSimulation()
    time.sleep(2.0)
    print(describe_pose())
elif a.cmd == 'rtf':
    s0, w0 = sim.getSimulationTime(), time.time()
    time.sleep(a.seconds)
    print('rtf %.3f (sim %.2f s in %.1f wall s), display=%s' % (
        (sim.getSimulationTime() - s0) / (time.time() - w0), sim.getSimulationTime() - s0, time.time() - w0,
        sim.getBoolParam(sim.boolparam_display_enabled)))
elif a.cmd == 'display':
    sim.setBoolParam(sim.boolparam_display_enabled, a.values[0] == 'on')
    print('display', sim.getBoolParam(sim.boolparam_display_enabled))
elif a.cmd == 'pose':
    print(describe_pose())
elif a.cmd == 'teleport':
    place(float(a.values[0]), float(a.values[1]), a.heading)
    time.sleep(2.0)
    print(describe_pose())
elif a.cmd == 'collide':
    need_stopped()
    col = sim.createCollection(0)
    sim.addItemToCollection(col, sim.handle_tree, sim.getObject('/house'), 0)
    cyl = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.36, 0.36, 0.1])
    sim.setObjectInt32Param(cyl, sim.shapeintparam_static, 1)
    try:
        pts = [float(v) for v in a.values]
        for x, y in zip(pts[0::2], pts[1::2]):
            sim.setObjectPosition(cyl, sim.handle_world, [x, y, ROBOT_Z])
            r = sim.checkCollision(cyl, col)
            print('(%.2f, %.2f) radius 0.18: %s' % (x, y, 'COLLIDES' if (r[0] if isinstance(r, (list, tuple)) else r) else 'free'))
    finally:
        sim.removeObjects([cyl])
        sim.destroyCollection(col)
elif a.cmd == 'table':
    beacon_table()
