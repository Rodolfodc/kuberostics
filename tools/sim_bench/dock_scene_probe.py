#!/usr/bin/env python3
"""Local-only probe (Art. V) of the course charging dock in the House scene copy: acts like the course charging_base_node
(sets the Int32 signal 'Beacon' to the robot handle, reads '<handle>StrengthSignal' and '<handle>RelativeAngle') while the
robot is teleported to chosen poses relative to the dock, in stepping mode. Loads the robot model when /myRobot is absent.
Needs dock_scene_setup.py add first. Usage: dock_scene_probe.py [--model PATH] [--port 23000]
Prints one line per pose: distance along the beam axis d, lateral offset l (both of the docking sensor, m), the heading of the
robot relative to facing the dock (deg), expected formula values and the signals read back (None = signal absent)."""
import argparse
import math
import os

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
ap = argparse.ArgumentParser()
ap.add_argument('--model', default=os.path.join(REPO, 'models', 'myRobot.ttm'))
ap.add_argument('--port', type=int, default=23000)
a = ap.parse_args()
sim = RemoteAPIClient(port=a.port).require('sim')


def get(path):
    try:
        return sim.getObject(path)
    except Exception:
        return None


robot = get('/myRobot')
if robot is None:
    robot = sim.loadModel(os.path.abspath(a.model))
dock = sim.getObject('/chargingBase')
beam = sim.getObject('/chargingBase/ir_beam')
ds = sim.getObject('/myRobot/dockingSensor')
dp = sim.getObjectPosition(beam, sim.handle_world)
bm = sim.getObjectMatrix(beam, sim.handle_world)
ax = (bm[2], bm[6])                      # beam axis (sensing direction) in the world xy plane
nx = (-ax[1], ax[0])                     # left normal
bearing = math.atan2(ax[1], ax[0])
off = sim.getObjectPosition(ds, robot)   # docking sensor position in the robot frame
print('beam origin', [round(v, 3) for v in dp], 'axis', [round(v, 3) for v in ax], 'sensor offset in robot frame', [round(v, 3) for v in off])
sim.setStepping(True)
if sim.getSimulationState() == sim.simulation_stopped:
    sim.startSimulation()


def teleport(d, lat, rel_deg):
    """Docking sensor at distance d along the beam axis and lateral offset lat; robot front (local +y) pointing at
    the dock rotated by rel_deg (positive = counter-clockwise)."""
    sx = dp[0] + ax[0] * d + nx[0] * lat
    sy = dp[1] + ax[1] * d + nx[1] * lat
    heading = bearing + math.pi + math.radians(rel_deg)      # world direction of the robot front
    yaw = heading - math.pi / 2                              # robot local +y -> world heading
    # robot origin = sensor position minus the sensor offset (0, off_y) rotated by yaw
    ox = sx - (-math.sin(yaw) * off[1])
    oy = sy - (math.cos(yaw) * off[1])
    sim.setObjectPosition(robot, sim.handle_world, [ox, oy, 0.08])
    sim.setObjectOrientation(robot, sim.handle_world, [0.0, 0.0, yaw])
    sim.resetDynamicObject(robot) if hasattr(sim, 'resetDynamicObject') else None


def read(n_steps=4):
    name = str(robot)
    sim.clearFloatSignal(name + 'StrengthSignal'); sim.clearFloatSignal(name + 'RelativeAngle')
    for _ in range(n_steps):
        sim.setInt32Signal('Beacon', robot)
        sim.step()
    return sim.getFloatSignal(name + 'StrengthSignal'), sim.getFloatSignal(name + 'RelativeAngle')


print('%6s %6s %7s | %9s | %9s %9s | %s' % ('d', 'lat', 'rel', 'exp 1-d/2', 'strength', 'relAngle', 'note'))
cases = [(d, 0.0, 0.0) for d in (0.05, 0.10, 0.5, 1.0, 1.5, 1.9, 2.2)]
cases += [(1.0, l, 0.0) for l in (0.03, 0.05, 0.10, 0.20)]
cases += [(1.0, 0.0, r) for r in (-90.0, -30.0, 30.0, 90.0, 180.0)]
cases += [(1.5, 0.0, 30.0), (1.5, 0.1, -20.0)]
for d, lat, rel in cases:
    teleport(d, lat, rel)
    s, ang = read()
    note = ''
    if s is not None:
        note = 'dist=%.3f' % ((1 - s) * 2.0)
    print('%6.2f %6.2f %7.1f | %9.3f | %9s %9s | %s' % (d, lat, rel, 1 - d / 2, None if s is None else round(s, 3), None if ang is None else round(ang, 3), note))
# a non-robot object in the beam must give no signal: park the robot away and put a detectable cuboid on the beam axis
temps = []
for d in (0.5, 1.2):
    cub = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [0.1, 0.1, 0.1])
    sim.setObjectPosition(cub, sim.handle_world, [dp[0] + ax[0] * d, dp[1] + ax[1] * d, 0.13])
    sim.setObjectInt32Param(cub, sim.shapeintparam_static, 1)
    temps.append(cub)
sim.setObjectPosition(robot, sim.handle_world, [dp[0] + ax[0] * 1.8 + nx[0] * 1.0, dp[1] + ax[1] * 1.8 + nx[1] * 1.0, 0.08])   # robot well outside the beam
s, ang = read()
print('non-robot cuboids on the beam axis at 0.5 m and 1.2 m, robot outside the beam: strength %s relAngle %s (expected None None)' % (s, ang))
sim.removeObjects(temps)
sim.stopSimulation()
