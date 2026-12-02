#!/usr/bin/env python3
"""Local-only (Art. V), host side of the live dock check: teleports the robot to a start pose on the working copy scene, starts the
simulation if it is stopped and logs, every ~0.5 s of wall time, the wall time, the simulation time and the position of the docking
sensor in the dock frame (d along the beam axis, lateral l). The robot is driven by a Twist stream elsewhere (the ROS container).
Usage: dock_scene_drive_log.py SECONDS [--start-d 2.4] [--lat 0.0] [--port 23000]
The start pose faces the dock: docking sensor at distance start-d along the beam axis, lateral offset lat."""
import argparse
import math
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ap = argparse.ArgumentParser()
ap.add_argument('seconds', type=float)
ap.add_argument('--start-d', type=float, default=2.4)
ap.add_argument('--lat', type=float, default=0.0)
ap.add_argument('--rel-deg', type=float, default=0.0, help='initial robot heading relative to facing the dock (+ = counter-clockwise)')
ap.add_argument('--port', type=int, default=23000)
a = ap.parse_args()
sim = RemoteAPIClient(port=a.port).require('sim')
robot = sim.getObject('/myRobot'); beam = sim.getObject('/chargingBase/ir_beam'); ds = sim.getObject('/myRobot/dockingSensor')
bp = sim.getObjectPosition(beam, sim.handle_world); bm = sim.getObjectMatrix(beam, sim.handle_world)
ax = (bm[2], bm[6]); nx = (-ax[1], ax[0])
off = sim.getObjectPosition(ds, robot)[1]
heading = math.atan2(ax[1], ax[0]) + math.pi + math.radians(a.rel_deg)
yaw = heading - math.pi / 2
sx, sy = bp[0] + ax[0] * a.start_d + nx[0] * a.lat, bp[1] + ax[1] * a.start_d + nx[1] * a.lat
if sim.getSimulationState() == sim.simulation_stopped:
    sim.startSimulation(); time.sleep(1.0)
sim.setObjectPosition(robot, sim.handle_world, [sx + math.sin(yaw) * off, sy - math.cos(yaw) * off, 0.08])
sim.setObjectOrientation(robot, sim.handle_world, [0.0, 0.0, yaw])
print('start: sensor d=%.2f lat=%.2f, robot heading %.1f deg' % (a.start_d, a.lat, math.degrees(heading)), flush=True)
end = time.time() + a.seconds
while time.time() < end:
    p = sim.getObjectPosition(ds, sim.handle_world)
    dx, dy = p[0] - bp[0], p[1] - bp[1]
    print('%.3f pose simt=%.2f d=%.3f lat=%.3f' % (time.time(), sim.getSimulationTime(), dx * ax[0] + dy * ax[1], dx * nx[0] + dy * nx[1]), flush=True)
    time.sleep(0.5)
