#!/usr/bin/env python3
"""Local-only (Art. V): is a place reachable by a round robot in the House scene copy? Builds a free-space grid by moving a temporary
static cylinder (robot footprint) over the /house tree and testing collisions (the temporary objects are removed at the end), then
breadth-first searches from START to GOAL. Prints the free/blocked cell counts, whether the goal is reachable, the grid path length and the
narrowest passage on the path (the largest inflation radius the path survives is NOT computed: run it with several --radius values).
Usage: dock_scene_reach.py --start X Y --goal X Y [--radius 0.16] [--cell 0.1] [--box X0 X1 Y0 Y1] [--ascii OUT.txt] [--port 23000]
Needs a stopped simulation on the tools/sim.sh working copy; the robot model (if loaded) is not part of the obstacles."""
import argparse
import collections
import math

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ap = argparse.ArgumentParser()
ap.add_argument('--start', type=float, nargs=2, required=True)
ap.add_argument('--goal', type=float, nargs=2, required=True)
ap.add_argument('--radius', type=float, default=0.16)
ap.add_argument('--cell', type=float, default=0.1)
ap.add_argument('--box', type=float, nargs=4, default=[-0.5, 8.0, -4.6, 5.6])
ap.add_argument('--ascii')
ap.add_argument('--port', type=int, default=23000)
a = ap.parse_args()
sim = RemoteAPIClient(port=a.port).require('sim')
if sim.getSimulationState() != sim.simulation_stopped:
    raise SystemExit('stop the simulation first')
col = sim.createCollection(0)
sim.addItemToCollection(col, sim.handle_tree, sim.getObject('/house'), 0)
d = 2 * a.radius
cyl = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [d, d, 0.1])
sim.setObjectInt32Param(cyl, sim.shapeintparam_static, 1)
x0, x1, y0, y1 = a.box
nx, ny = int((x1 - x0) / a.cell) + 1, int((y1 - y0) / a.cell) + 1
blocked = [[False] * ny for _ in range(nx)]
try:
    for i in range(nx):
        for j in range(ny):
            sim.setObjectPosition(cyl, sim.handle_world, [x0 + i * a.cell, y0 + j * a.cell, 0.08])
            r = sim.checkCollision(cyl, col)
            blocked[i][j] = bool(r[0] if isinstance(r, (list, tuple)) else r)
finally:
    sim.removeObjects([cyl])
    sim.destroyCollection(col)
cell = lambda p: (round((p[0] - x0) / a.cell), round((p[1] - y0) / a.cell))
s, g = cell(a.start), cell(a.goal)
print('grid %dx%d cells of %.2f m, radius %.2f m: free %d, blocked %d' % (nx, ny, a.cell, a.radius, sum(not b for c in blocked for b in c), sum(b for c in blocked for b in c)))
print('start cell blocked:', blocked[s[0]][s[1]], 'goal cell blocked:', blocked[g[0]][g[1]])
prev = {s: None}
q = collections.deque([s])
while q:
    c = q.popleft()
    if c == g:
        break
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            n = (c[0] + di, c[1] + dj)
            if (di or dj) and 0 <= n[0] < nx and 0 <= n[1] < ny and not blocked[n[0]][n[1]] and n not in prev:
                prev[n] = c
                q.append(n)
if g in prev:
    path, c = [], g
    while c is not None:
        path.append(c); c = prev[c]
    path.reverse()
    length = sum(math.hypot(p[0] - q_[0], p[1] - q_[1]) for p, q_ in zip(path, path[1:])) * a.cell
    print('REACHABLE: grid path %.1f m (8-connected, no smoothing), %d cells' % (length, len(path)))
else:
    print('NOT reachable on this grid (%d cells reachable from the start)' % len(prev))
if a.ascii:
    path_set = set(path) if g in prev else set()
    with open(a.ascii, 'w') as f:
        for j in range(ny - 1, -1, -1):
            f.write(''.join('S' if (i, j) == s else 'G' if (i, j) == g else '*' if (i, j) in path_set else '#' if blocked[i][j] else '.' for i in range(nx)) + '\n')
