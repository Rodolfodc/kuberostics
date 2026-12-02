#!/usr/bin/env python3
"""Local-only (Art. V): writes a Nav2 map (room.pgm + room.yaml, 0.05 m cells, origin at the box corner, trinary) of a rectangle of the House
scene copy from collision probes (a 4 cm static cylinder at z 0.1 moved over the /house tree; the temporary objects are removed). Cells that
collide are occupied (0); the rest of the box is free (254) only inside the coverage rectangle, everything outside it is occupied, so the
coverage region is exactly that rectangle minus furniture. Needs a stopped simulation.
Usage: dock_scene_map.py OUT_DIR BX0 BY0 BX1 BY1 CX0 CY0 CX1 CY1 [--port 23000]   (B = map box, C = coverage rectangle, world metres)"""
import os
import sys

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

out = sys.argv[1]
bx0, by0, bx1, by1, cx0, cy0, cx1, cy1 = map(float, sys.argv[2:10])
port = int(sys.argv[sys.argv.index('--port') + 1]) if '--port' in sys.argv else 23000
RES = 0.05
sim = RemoteAPIClient(port=port).require('sim')
if sim.getSimulationState() != sim.simulation_stopped:
    raise SystemExit('stop the simulation first')
w, h = int(round((bx1 - bx0) / RES)), int(round((by1 - by0) / RES))
col = sim.createCollection(0)
sim.addItemToCollection(col, sim.handle_tree, sim.getObject('/house'), 0)
cyl = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.04, 0.04, 0.2])
sim.setObjectInt32Param(cyl, sim.shapeintparam_static, 1)
img = np.zeros((h, w), np.uint8)          # row j = y index from the bottom
try:
    for j in range(h):
        for i in range(w):
            x, y = bx0 + (i + 0.5) * RES, by0 + (j + 0.5) * RES
            if not (cx0 <= x <= cx1 and cy0 <= y <= cy1):
                continue
            sim.setObjectPosition(cyl, sim.handle_world, [x, y, 0.1])
            if not sim.checkCollision(cyl, col)[0]:
                img[j, i] = 254
finally:
    sim.removeObjects([cyl])
    sim.destroyCollection(col)
os.makedirs(out, exist_ok=True)
open(os.path.join(out, 'room.pgm'), 'wb').write(b'P5\n%d %d\n255\n' % (w, h) + np.flipud(img).tobytes())
open(os.path.join(out, 'room.yaml'), 'w').write('image: room.pgm\nmode: trinary\nresolution: %.2f\norigin: [%.4f, %.4f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' % (RES, bx0, by0))
print('map %dx%d cells, free %d cells = %.2f m2 -> %s' % (w, h, int((img == 254).sum()), (img == 254).sum() * RES * RES, out))
