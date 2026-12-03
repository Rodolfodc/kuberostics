#!/usr/bin/env python3
"""Ground truth of the House floor plan as the 2D laser sees it (local-only, Art. V; read-only on the simulator, any state).
The wall mesh is read through the Remote API and sliced at the laser plane (z 0.24); every other /house shape that crosses the plane
is added as the footprint of its oriented bounding box (getShapeMesh hangs the simulator on compound shapes such as /house/tv_stand,
and collision probes do not see the walls: the wall mesh is respondable but not "collidable"). Rasterised at 0.1 m.
Writes OUT.npz (occupied bool grid, origin, resolution) and OUT.json: free floor area inside the building footprint
and the area reachable for a robot of radius R (obstacles inflated by R, components under 1 m2 dropped). Nothing is modified.
Usage: house_truth_map.py OUT_PREFIX [--box x0 y0 x1 y1] [--dock X Y] [--radius 0.18] [--plane 0.24] [--port 23000]"""
import argparse
import json
import sys
import time

import numpy as np

RES = 0.1


def flood(free, seed):
    """4-connected flood fill of a bool grid from seed (row, col); returns the reached mask (pure, no simulator)."""
    h, w = free.shape
    seen = np.zeros_like(free)
    if not free[seed]:
        return seen
    stack = [seed]
    seen[seed] = True
    while stack:
        r, c = stack.pop()
        for rr, cc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= rr < h and 0 <= cc < w and free[rr, cc] and not seen[rr, cc]:
                seen[rr, cc] = True
                stack.append((rr, cc))
    return seen


def drop_small_components(mask, min_cells):
    """Removes the 4-connected components of a bool grid that have fewer than min_cells cells (pure)."""
    out = np.zeros_like(mask)
    todo = mask.copy()
    for r, c in zip(*np.nonzero(mask)):
        if todo[r, c]:
            comp = flood(todo, (r, c))
            todo &= ~comp
            if comp.sum() >= min_cells:
                out |= comp
    return out


def inflate(occ, radius_m):
    n = int(round(radius_m / RES))
    out = occ.copy()
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            if dr * dr + dc * dc <= n * n:
                out |= np.roll(np.roll(occ, dr, 0), dc, 1)
    return out


def slice_triangles(verts, tris, z):
    """Segments (N, 2, 2) where the triangles of a mesh (world coordinates) cross the plane at height z (pure)."""
    v = np.asarray(verts, float).reshape(-1, 3)
    t = np.asarray(tris, int).reshape(-1, 3)
    segs = []
    for tri in t:
        p = v[tri]
        d = p[:, 2] - z
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if (d[a] > 0) != (d[b] > 0):
                k = d[a] / (d[a] - d[b])
                pts.append((p[a] + k * (p[b] - p[a]))[:2])
        if len(pts) == 2:
            segs.append(pts)
    return np.array(segs).reshape(-1, 2, 2)


def rasterize(segs, x0, y0, w, h, res=RES):
    """Bool grid (row = y from the bottom) with the cells touched by the segments (sampled every res/3)."""
    occ = np.zeros((h, w), bool)
    for p, q in segs:
        n = max(2, int(np.linalg.norm(q - p) / (res / 3)) + 1)
        pts = p + (q - p) * np.linspace(0, 1, n)[:, None]
        i = np.floor((pts[:, 0] - x0) / res).astype(int)
        j = np.floor((pts[:, 1] - y0) / res).astype(int)
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        occ[j[ok], i[ok]] = True
    return occ


def _convex_hull(points):
    pts = sorted(map(tuple, points))

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0]) <= 0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(pts), half(reversed(pts))
    return np.array(lower[:-1] + upper[:-1])


def fill_box(corners, x0, y0, w, h, res=RES):
    """Bool grid of the cells whose centre lies in the convex hull of the xy of the 8 box corners (pure, numpy only)."""
    hull = _convex_hull(np.array(corners, float)[:, :2])
    gx, gy = np.meshgrid(x0 + (np.arange(w) + 0.5) * res, y0 + (np.arange(h) + 0.5) * res)
    inside = np.ones((h, w), bool)
    for k in range(len(hull)):
        p, q = hull[k], hull[(k + 1) % len(hull)]
        inside &= (q[0] - p[0]) * (gy - p[1]) - (q[1] - p[1]) * (gx - p[0]) >= -res * 0.5
    return inside


def _world(m, v):
    return np.stack([m[0] * v[:, 0] + m[1] * v[:, 1] + m[2] * v[:, 2] + m[3], m[4] * v[:, 0] + m[5] * v[:, 1] + m[6] * v[:, 2] + m[7],
                     m[8] * v[:, 0] + m[9] * v[:, 1] + m[10] * v[:, 2] + m[11]], 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--box', type=float, nargs=4, default=[-2.0, -3.8, 12.7, 5.7])
    ap.add_argument('--building', type=float, nargs=4, default=[-0.1, -3.65, 12.5, 5.55], help='x0 y0 x1 y1 of the building footprint')
    ap.add_argument('--radius', type=float, default=0.18)
    ap.add_argument('--plane', type=float, default=0.24, help='height of the laser plane (m)')
    ap.add_argument('--port', type=int, default=23000)
    a = ap.parse_args()
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    sim = RemoteAPIClient(port=a.port).require('sim')
    x0, y0, x1, y1 = a.box
    w, h = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
    t0 = time.time()
    hd = sim.getObject('/house/walls')
    v, idx, _n = sim.getShapeMesh(hd)
    verts = _world(sim.getObjectMatrix(hd, sim.handle_world), np.asarray(v, float).reshape(-1, 3))
    occ = rasterize(slice_triangles(verts, idx, a.plane), x0, y0, w, h)
    used = 0
    for hd in sim.getObjectsInTree(sim.getObject('/house'), sim.object_shape_type, 0):
        if sim.getObjectAlias(hd, 1) in ('/house/walls', '/house/floor', '/house/roof'):
            continue
        bb = [sim.getObjectFloatParam(hd, k) for k in range(sim.objfloatparam_objbbox_min_x, sim.objfloatparam_objbbox_max_z + 1)]
        corners = _world(sim.getObjectMatrix(hd, sim.handle_world),
                         np.array([[x, y, z] for x in (bb[0], bb[3]) for y in (bb[1], bb[4]) for z in (bb[2], bb[5])]))
        if corners[:, 2].min() <= a.plane <= corners[:, 2].max():
            used += 1
            occ |= fill_box(corners, x0, y0, w, h)
    # the building footprint (outer wall extents; the garden and the backyard fence are outside): the walls are not closed at the
    # laser plane (open doorways, gaps of the mesh), so a flood fill from the dock would leak into the garden
    gx, gy = np.meshgrid(x0 + (np.arange(w) + 0.5) * RES, y0 + (np.arange(h) + 0.5) * RES)
    building = (gx >= a.building[0]) & (gx <= a.building[2]) & (gy >= a.building[1]) & (gy <= a.building[3])
    inside = building & ~occ
    reach = building & ~inflate(occ, a.radius)
    reach = drop_small_components(reach, int(1.0 / (RES * RES)))
    info = {'box': a.box, 'resolution': RES, 'plane_z': a.plane, 'box_shapes_crossing_plane': used, 'probe_s': round(time.time() - t0, 1),
            'occupied_m2': round(float(occ.sum()) * RES * RES, 2), 'free_inside_walls_m2': round(float(inside.sum()) * RES * RES, 2),
            f'reachable_r{a.radius}_m2': round(float(reach.sum()) * RES * RES, 2), 'building': a.building}
    np.savez(a.out + '.npz', occ=occ, inside=inside, reach=reach, origin=np.array([x0, y0]), res=RES)
    json.dump(info, open(a.out + '.json', 'w'), indent=1)
    print(json.dumps(info))


if __name__ == '__main__':
    sys.exit(main())
