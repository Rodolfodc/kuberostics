#!/usr/bin/env python3
"""Local-only (Art. V): renders three pictures of the dock and the robot in the House scene copy with a TEMPORARY vision sensor (explicit
handling) and temporary marker shapes (beam wedge lines, a red post on the dock), all removed at the end; the simulation stays stopped,
no editor setting is touched. Writes OUT_DIR/dock_kitchen_topdown.png, dock_oblique.png, dock_house_topdown.png.
Usage: dock_scene_shots.py OUT_DIR [--port 23000]"""
import math
import os
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

out = sys.argv[1]
port = int(sys.argv[sys.argv.index('--port') + 1]) if '--port' in sys.argv else 23000
os.makedirs(out, exist_ok=True)
sim = RemoteAPIClient(port=port).require('sim')
if sim.getSimulationState() != sim.simulation_stopped:
    raise SystemExit('stop the simulation first')
base = sim.getObject('/chargingBase'); beam = sim.getObject('/chargingBase/ir_beam')
bp = sim.getObjectPosition(beam, -1); m = sim.getObjectMatrix(beam, -1); ax = math.atan2(m[6], m[2])
temps = []


def box(size, pos, yaw, rgb):
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size)
    sim.setObjectPosition(h, -1, pos); sim.setObjectOrientation(h, -1, [0, 0, yaw])
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, rgb)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectSpecialProperty(h, 0) if hasattr(sim, 'setObjectSpecialProperty') else None
    temps.append(h)


half = math.atan(0.225 / 2.0)        # beam half angle (0.25 m half width at 2 m minus 2.5 cm at the origin, about 6.4 deg)
for sgn, rgb in ((0, [1, 0, 0]), (1, [1, 0.6, 0]), (-1, [1, 0.6, 0])):
    yaw = ax + sgn * half
    L = 2.0
    c = [bp[0] + math.cos(yaw) * L / 2, bp[1] + math.sin(yaw) * L / 2, 0.02]
    box([L, 0.02, 0.01], c, yaw, rgb)
box([0.12, 0.12, 1.2], [bp[0], bp[1], 0.6], 0.0, [1, 0, 0])       # post on the dock, visible from above and aside
vs = sim.createVisionSensor(3, [1000, 750, 0, 0], [0.05, 40.0, math.radians(60), 0.1, 0, 0, 0, 0, 0, 0, 0])
temps.append(vs)


def look(pos, target, up=(0, 0, 1)):
    z = np.array(target, float) - np.array(pos, float); z /= np.linalg.norm(z)
    x = np.cross(up, z)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross((0, 1, 0), z)
    x /= np.linalg.norm(x); y = np.cross(z, x)
    sim.setObjectMatrix(vs, [x[0], y[0], z[0], pos[0], x[1], y[1], z[1], pos[1], x[2], y[2], z[2], pos[2]], -1)


def shot(name):
    sim.handleVisionSensor(vs)
    img, (w, h) = sim.getVisionSensorImg(vs)
    a = np.frombuffer(img, np.uint8).reshape(h, w, 3)[::-1]
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    p = os.path.join(out, name)
    plt.imsave(p, a)
    print('saved', p, 'mean %.1f std %.1f' % (a.mean(), a.std()))


try:
    look((2.5, 3.9, 5.5), (2.5, 3.9, 0.0), up=(0, 1, 0)); shot('dock_kitchen_topdown.png')
    look((bp[0] - 0.8, bp[1] - 2.6, 1.5), (bp[0], bp[1] - 0.4, 0.15)); shot('dock_oblique.png')
    # a flat magenta disc and a ring above the dock mark it in the wide view (the post is too small from 14 m)
    for r, col in ((0.45, [1, 0, 1]), (0.3, [1, 1, 0])):
        d = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [2 * r, 2 * r, 0.02])
        sim.setObjectPosition(d, -1, [bp[0], bp[1] - 0.1, 2.3 + (0.01 if r < 0.4 else 0)])
        sim.setShapeColor(d, None, sim.colorcomponent_ambient_diffuse, col)
        sim.setObjectInt32Param(d, sim.shapeintparam_static, 1); temps.append(d)
    look((5.8, 1.0, 14.0), (5.8, 1.0, 0.0), up=(0, 1, 0)); shot('dock_house_topdown.png')
finally:
    sim.removeObjects(temps)
    print('temporary objects removed:', len(temps))
