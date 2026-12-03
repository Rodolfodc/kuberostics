#!/usr/bin/env python3
"""Local-only (Art. V). Re-expresses a world-frame Nav2 map (dock_scene_map.py output: room.pgm + room.yaml) in the odometry-start frame
of the docked robot, which is the map frame of the stack (identity map -> my_robot_odom, the dock database is written in that frame, so a map
in the world frame fails the dock staging goal). The docked pose is the world pose X Y with heading H degrees (the robot front is +x of the
odometry frame): world = (X, Y) + R(H) * local. Nearest-neighbour resampling, same resolution.
Usage: mission_map_rotate.py IN_DIR OUT_DIR [--pose X Y H]   (default 4.10 5.216 90)"""
import math
import os
import sys

import numpy as np

src, out = sys.argv[1], sys.argv[2]
X, Y, H = (float(v) for v in sys.argv[sys.argv.index('--pose') + 1:sys.argv.index('--pose') + 4]) if '--pose' in sys.argv else (4.10, 5.216, 90.0)
meta = dict(line.split(': ', 1) for line in open(os.path.join(src, 'room.yaml')).read().splitlines())
ox, oy = (float(v) for v in meta['origin'].strip('[]').split(',')[:2])
res = float(meta['resolution'])
raw = open(os.path.join(src, 'room.pgm'), 'rb').read().split(b'\n', 3)
w, h = map(int, raw[1].split())
world = np.flipud(np.frombuffer(raw[3], np.uint8).reshape(h, w))       # row 0 = min y
c, s = math.cos(math.radians(H)), math.sin(math.radians(H))
corners = [(ox, oy), (ox + w * res, oy), (ox, oy + h * res), (ox + w * res, oy + h * res)]
local = [(c * (x - X) + s * (y - Y), -s * (x - X) + c * (y - Y)) for x, y in corners]     # world -> odometry-start frame
mx0, mx1 = min(p[0] for p in local), max(p[0] for p in local)
my0, my1 = min(p[1] for p in local), max(p[1] for p in local)
mw, mh = int(math.ceil((mx1 - mx0) / res)), int(math.ceil((my1 - my0) / res))
new = np.zeros((mh, mw), np.uint8)                                      # unknown outside the source = occupied
for j in range(mh):
    for i in range(mw):
        xm, ym = mx0 + (i + 0.5) * res, my0 + (j + 0.5) * res
        xw, yw = X + c * xm - s * ym, Y + s * xm + c * ym
        wi, wj = int(math.floor((xw - ox) / res)), int(math.floor((yw - oy) / res))
        if 0 <= wi < w and 0 <= wj < h:
            new[j, i] = world[wj, wi]
os.makedirs(out, exist_ok=True)
open(os.path.join(out, 'room.pgm'), 'wb').write(b'P5\n%d %d\n255\n' % (mw, mh) + np.flipud(new).tobytes())
open(os.path.join(out, 'room.yaml'), 'w').write(
    f'image: room.pgm\nmode: trinary\nresolution: {res}\norigin: [{mx0:.4f}, {my0:.4f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
print(f'{mw}x{mh} cells, origin ({mx0:.3f}, {my0:.3f}), free {(new == 254).sum()} cells = {(new == 254).sum() * res * res:.2f} m2 -> {out}')
