#!/usr/bin/env python3
"""Local-only (Art. V). The coverage rectangle of dock_scene_map.py stops before the dock pocket, so the map marks the docked robot cell
and the last 0.4 m of the pocket occupied. This copies the free ym extent (|ym| < 0.3) of the pocket column at xm = -0.50 (odometry-start frame, the
dock channel the robot drives in) into the columns up to xm = 0.10, in place. Usage: mission_map_open_pocket.py MAP_DIR"""
import sys

import numpy as np

d = sys.argv[1]
meta = dict(line.split(': ', 1) for line in open(d + '/room.yaml').read().splitlines())
ox, oy = (float(v) for v in meta['origin'].strip('[]').split(',')[:2])
res = float(meta['resolution'])
raw = open(d + '/room.pgm', 'rb').read().split(b'\n', 3)
w, h = map(int, raw[1].split())
img = np.flipud(np.frombuffer(raw[3], np.uint8).reshape(h, w)).copy()          # row 0 = min y
ref = int((-0.50 - ox) / res)
rows = [j for j in range(h) if img[j, ref] == 254 and abs(oy + (j + 0.5) * res) < 0.3]
for i in range(ref, int((0.10 - ox) / res) + 1):
    for j in rows:
        img[j, i] = 254
open(d + '/room.pgm', 'wb').write(b'P5\n%d %d\n255\n' % (w, h) + np.flipud(img).tobytes())
print('pocket rows ym', round(oy + rows[0] * res, 2), 'to', round(oy + (rows[-1] + 1) * res, 2), 'opened up to xm 0.10')
