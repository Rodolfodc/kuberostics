#!/usr/bin/env python3
"""Checks a saved SLAM map against the House walls and the driven route (local-only, Art. V; host Python, numpy+scipy+PIL).
Usage: slam_map_check.py MAP.yaml RUN.json WALLS_TRIS.npy [OUT.png]
  MAP.yaml        map written by /myRobot/map/save (nav2 map_saver)
  RUN.json        log of slam_route_drive.py (ground truth, odometry, map -> my_robot_odom TF)
  WALLS_TRIS.npy  triangles (N,3,3) of /house/walls in world coordinates (see the validation note for how it is dumped)
The map frame starts on the odometry origin = the robot start pose, so world = R(start heading) * map + start xy."""
import json, math, os, sys
import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage

SLICE_Z, REF_RES, REF_X0, REF_Y0, REF_W, REF_H = 0.2, 0.05, -2.5, -4.0, 310, 200


def wall_raster(tris):
    ref = Image.new('L', (REF_W, REF_H), 0); d = ImageDraw.Draw(ref)
    for tri in tris:
        zs = tri[:, 2]
        if zs.min() > SLICE_Z or zs.max() < SLICE_Z:
            continue
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if (zs[a] - SLICE_Z) * (zs[b] - SLICE_Z) < 0:
                s = (SLICE_Z - zs[a]) / (zs[b] - zs[a]); pts.append(tri[a, :2] + s * (tri[b, :2] - tri[a, :2]))
        if len(pts) >= 2:
            d.line([((p[0] - REF_X0) / REF_RES, (p[1] - REF_Y0) / REF_RES) for p in pts[:2]], fill=255, width=1)
    return np.array(ref) > 0


def main(map_yaml, run_json, tris_npy, out_png=None):
    meta = yaml.safe_load(open(map_yaml)); res = meta['resolution']; ox, oy, _ = meta['origin']
    img = np.array(Image.open(os.path.join(os.path.dirname(map_yaml), meta['image'])))
    if meta.get('negate', 0):
        img = 255 - img
    p = (255 - img) / 255.0
    occ = p > meta['occupied_thresh']; free = p < meta['free_thresh']; unk = ~(occ | free)
    h, w = img.shape[:2]
    print(f'map {w}x{h} cells, resolution {res} m, origin ({ox:.2f},{oy:.2f}), extent {w * res:.2f} x {h * res:.2f} m')
    print(f'cells: occupied {occ.sum()} ({occ.mean():.1%}), free {free.sum()} ({free.mean():.1%}), unknown {unk.sum()} ({unk.mean():.1%}); '
          f'pixel values {sorted(set(np.unique(img).tolist()))[:6]}')
    print(f'known area {(occ | free).sum() * res * res:.1f} m2, occupied cells {occ.sum()}')
    run = json.load(open(run_json)); sx, sy, sh = run['start_gt']
    walls = wall_raster(np.load(tris_npy)); wd = ndimage.distance_transform_edt(~walls) * REF_RES
    # map cells -> world
    rows, cols = np.nonzero(occ[::-1])                      # PGM row 0 is the top (max y)
    mx = ox + (cols + 0.5) * res; my = oy + (rows + 0.5) * res
    c, s = math.cos(sh), math.sin(sh)
    wx = sx + c * mx - s * my; wy = sy + s * mx + c * my
    ci = ((wx - REF_X0) / REF_RES).astype(int); ri = ((wy - REF_Y0) / REF_RES).astype(int)
    ok = (ci >= 0) & (ci < REF_W) & (ri >= 0) & (ri < REF_H)
    dist = np.full(len(mx), 9.9); dist[ok] = wd[ri[ok], ci[ok]]
    print(f'occupied cell to nearest House wall: median {np.median(dist):.3f} m, p90 {np.percentile(dist, 90):.3f} m; '
          f'within 0.10 m: {(dist <= 0.10).mean():.1%}, 0.10-0.30 m: {((dist > 0.10) & (dist <= 0.30)).mean():.1%}, >0.30 m: {(dist > 0.30).mean():.1%}')
    # reverse: wall cells of the reference that the map knows (free or occupied nearby) and whether they are occupied
    known_w = ndimage.binary_dilation(free | occ, iterations=2)
    occ_d = ndimage.distance_transform_edt(~occ[::-1]) * res
    rj, ri2 = np.nonzero(walls)
    wxs = REF_X0 + (ri2 + 0.5) * REF_RES; wys = REF_Y0 + (rj + 0.5) * REF_RES
    dx, dy = wxs - sx, wys - sy
    mxs = c * dx + s * dy; mys = -s * dx + c * dy                    # world -> map
    cc = ((mxs - ox) / res).astype(int); rr = ((mys - oy) / res).astype(int)
    inside = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
    knownflag = np.zeros(len(cc), bool); knownflag[inside] = known_w[::-1][rr[inside], cc[inside]]
    near = np.zeros(len(cc), bool); near[inside] = occ_d[rr[inside], cc[inside]] <= 0.10
    print(f'reference wall cells {len(cc)}; inside the known area {knownflag.sum()}; of those with an occupied map cell within 0.10 m: '
          f'{near[knownflag].mean() if knownflag.any() else float("nan"):.1%}')
    # TF and odometry
    tf = np.array(run['tf']); gt = np.array(run['gt']); od = np.array(run['odom'])
    if len(tf):
        step = np.hypot(np.diff(tf[:, 1]), np.diff(tf[:, 2]))
        yaw = np.unwrap(tf[:, 3])
        print(f'map->my_robot_odom TF: {len(tf)} samples, first ({tf[0, 1]:.3f},{tf[0, 2]:.3f},{tf[0, 3]:.3f}), last ({tf[-1, 1]:.3f},{tf[-1, 2]:.3f},{tf[-1, 3]:.3f}); '
              f'max translation range {np.ptp(tf[:, 1]):.3f} x {np.ptp(tf[:, 2]):.3f} m, max step {step.max():.3f} m, yaw range {np.ptp(yaw):.3f} rad')
        big = np.nonzero(step > 0.05)[0]
        print(f'TF steps > 5 cm: {len(big)} at t+{[round(tf[i, 0] - tf[0, 0]) for i in big[:10]]} s')
    if len(od):
        # odometry versus ground truth in the start frame
        gx = gt[:, 1] - sx; gy = gt[:, 2] - sy
        lx = c * gx + s * gy; ly = -s * gx + c * gy
        n = min(len(od), len(gt)); err = np.hypot(od[:n, 1] - np.interp(od[:n, 0], gt[:, 0], lx), od[:n, 2] - np.interp(od[:n, 0], gt[:, 0], ly))
        print(f'odometry vs ground truth (start frame): max error {err.max():.3f} m, final {err[-1]:.3f} m')
    if len(tf) and len(gt):
        # SLAM pose = map->odom * odom pose; compare with ground truth in the start frame at the end
        k = len(tf) - 1; t = tf[k, 0]; j = int(np.argmin(abs(od[:, 0] - t)))
        a = tf[k, 3]; px = tf[k, 1] + math.cos(a) * od[j, 1] - math.sin(a) * od[j, 2]; py = tf[k, 2] + math.sin(a) * od[j, 1] + math.cos(a) * od[j, 2]
        jg = int(np.argmin(abs(gt[:, 0] - t))); gx = gt[jg, 1] - sx; gy = gt[jg, 2] - sy
        print(f'final SLAM pose ({px:.3f},{py:.3f}) vs ground truth in start frame ({c * gx + s * gy:.3f},{-s * gx + c * gy:.3f})')
    print('events:', run.get('events'))
    if out_png:
        rgb = np.stack([np.where(unk[::-1], 205, np.where(occ[::-1], 0, 255))] * 3, -1).astype(np.uint8)
        im = Image.fromarray(rgb).resize((w * 3, h * 3), Image.NEAREST); d = ImageDraw.Draw(im)
        for x, y in zip(wxs[~near & knownflag], wys[~near & knownflag]):
            ddx, ddy = x - sx, y - sy; u = c * ddx + s * ddy; v = -s * ddx + c * ddy
            d.point(((u - ox) / res * 3, (h - (v - oy) / res) * 3), fill=(255, 0, 0))
        im.save(out_png)


main(*sys.argv[1:5])
