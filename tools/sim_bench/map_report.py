#!/usr/bin/env python3
"""Local-only report of a demo-map.sh run (host side, no simulator needed). Reads <OUT>/logs_RUN (timeline.csv, samples.csv, skeleton.log),
<OUT>/maps_RUN (house.pgm, house.yaml written by map_saver) and the ground truth <OUT>/map/truth.npz (house_truth_map.py), and writes
into <OUT>/logs_RUN: map_final.png (SLAM map with the trajectory from map->base_link, next to the coverage against the ground truth),
metrics.json and verdict.md (the verdict table, also printed).
Pure helpers (parse_pgm, kabsch, path_length, count_goals) are unit-tested in test_map_report.py.
Usage: map_report.py OUT RUN"""
import csv
import json
import math
import os
import re
import sys

import numpy as np

FREE, OCC, UNK = 'free', 'occupied', 'unknown'

# Rooms of the House scene: the /house/<room> dummies of the scene (world x, y); the kitchen dummy sits at the origin, so its centre is
# the middle of the kitchen (cabinets x 0.3..4.1, y 2.6..5.2). A reachable cell belongs to the nearest centre (Voronoi): an approximation
# used only to say which parts of the house were mapped, never by the robot. The backyard is outside the walls.
ROOMS = {
    'kitchen': (2.3, 3.7), 'livingroom': (3.35, -1.75), 'diningroom': (2.55, 0.6), 'corridor': (6.2, 0.7), 'entrance': (6.7, -0.76),
    'entrance_ramp': (10.73, 0.7), 'bedroom': (10.6, 2.4), 'bathroom': (8.0, 4.4), 'toilet': (5.19, 4.15), 'backyard': (-0.75, 1.5),
}


def room_index(wx, wy):
    """Index (into list(ROOMS)) of the nearest room centre for every cell (arrays of the same shape)."""
    centres = np.array(list(ROOMS.values()))
    d = (wx[..., None] - centres[:, 0]) ** 2 + (wy[..., None] - centres[:, 1]) ** 2
    return d.argmin(-1)


def parse_pgm(path):
    """Binary PGM (P5, 8 bit) -> uint8 array, row 0 = TOP row of the image."""
    data = open(path, 'rb').read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w)


def read_map(yaml_path):
    """-> (classes, resolution, origin_xy): classes is an int8 grid, row 0 = BOTTOM (y up): 1 free, 0 unknown, -1 occupied."""
    meta = {}
    for line in open(yaml_path):
        key, _, value = line.partition(':')
        meta[key.strip()] = value.strip()
    img = parse_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
    grid = np.zeros(img.shape, np.int8)
    grid[img >= 250] = 1
    grid[img <= 100] = -1
    origin = [float(v) for v in meta['origin'].strip('[]').split(',')]
    return np.flipud(grid), float(meta['resolution']), (origin[0], origin[1])


def kabsch(src, dst):
    """Rigid 2D fit dst ~ R src + t. Returns (R 2x2, t, residuals per point)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    cs, cd = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    rot = vt.T @ np.diag([1.0, d]) @ u.T
    t = cd - rot @ cs
    return rot, t, np.linalg.norm(src @ rot.T + t - dst, axis=1)


def path_length(xy, max_step=1.0):
    """Length of a polyline sampled at 1 Hz; steps above max_step (a teleport, a log gap) are ignored."""
    xy = np.asarray(xy, float)
    steps = np.linalg.norm(np.diff(xy, axis=0), axis=1) if len(xy) > 1 else np.array([])
    return float(steps[steps <= max_step].sum())


def count_goals(timeline_rows, kind):
    """Goal ids seen in the status rows of `kind` ('nav_status' ...) -> {id: last status}."""
    last = {}
    for row in timeline_rows:
        if row['kind'] == kind:
            for item in row['value'].split():
                gid, _, status = item.partition(':')
                last[gid] = status
    return last


def read_csv_rows(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def count_log(path, patterns):
    text = open(path, errors='replace').read() if os.path.isfile(path) else ''
    return {name: len(re.findall(rx, text)) for name, rx in patterns.items()}


def main(out, run):
    logs = os.path.join(out, f'logs_{run}')
    maps = os.path.join(out, f'maps_{run}')
    tl = read_csv_rows(os.path.join(logs, 'timeline.csv'))
    sm = read_csv_rows(os.path.join(logs, 'samples.csv'))
    m = {'run': run}
    world = np.array([[float(r['world_x']), float(r['world_y'])] for r in sm]) if sm else np.zeros((0, 2))
    pair = [(float(r['map_x']), float(r['map_y']), float(r['world_x']), float(r['world_y'])) for r in sm if r['map_x'] != '']
    m['wall_s'] = float(sm[-1]['wall_s']) if sm else 0.0
    m['sim_s'] = float(sm[-1]['sim_s']) if sm else 0.0
    m['path_length_m'] = round(path_length(world), 1)
    # teleop messages: the verdict of the earlier rounds
    m['teleop_msgs'] = int(sum(int(r['mux_teleop_n']) for r in sm))
    m['moving_msgs'] = {k: int(sum(int(r[f'mux_{k}_moving']) for r in sm)) for k in ('escape', 'coverage', 'docking')}
    # goals
    nav = count_goals(tl, 'nav_status')
    exp = count_goals(tl, 'explore_status')
    m['nav_goals'] = {'sent': len(nav), **{s: sum(1 for v in nav.values() if v == s) for s in ('SUCCEEDED', 'ABORTED', 'CANCELED')}}
    m['explore_goals'] = {'sent': len(exp), **{s: sum(1 for v in exp.values() if v == s) for s in ('SUCCEEDED', 'ABORTED', 'CANCELED')}}
    skel = os.path.join(logs, 'skeleton.log')
    m['log_counts'] = count_log(skel, {
        'collision_ahead': r'collision ahead', 'recovery_behaviors': r'Running (?:backup|spin|wait|drive_on_heading|assisted_teleop)',
        'new_paths': r'Passing new path to controller', 'planner_failed': r'(?:Failed to create a plan|Planning algorithm failed)',
        'goal_succeeded': r'Goal succeeded', 'costmap_clear': r'[Cc]lear(?:ing)? (?:costmap|local costmap|global costmap)',
        'stuck_warn': r'stuck:', 'loop_closure': r'[Ll]oop closure', 'pocket_exit_ok': r'pocket exit succeeded',
        'pocket_exit_failed': r'pocket exit failed'})
    m['log_counts'].update({'explore_' + k: v for k, v in count_log(os.path.join(logs, 'exploration_server.log'), {
        'frontier_sent': r'frontier .*sent|sending frontier|goal to \(', 'blacklisted': r'blacklist', 'timeouts': r'timed out'}).items()})
    modes = [(float(r['wall_s']), r['value']) for r in tl if r['kind'] == 'ia368ii_mode']
    m['modes'] = [v for _, v in modes]
    m['battery_cycles'] = sum(1 for (_, a), (_, b) in zip(modes, modes[1:]) if a == 'CHARGING' and b == 'CLEANING')
    m['battery_docks'] = sum(1 for (_, a), (_, b) in zip(modes, modes[1:]) if a != 'AUTODOCKING' and b == 'AUTODOCKING')
    subs = [(float(r['wall_s']), r['value'], r['detail']) for r in tl if r['kind'] == 'submode']
    m['explore_entries'] = sum(1 for _, v, _ in subs if v.endswith('/EXPLORING'))
    m['stuck_events'] = sum(1 for r in tl if r['kind'] == 'StuckEvent')
    m['notifications'] = {}
    for r in tl:
        if r['kind'] == 'notification':
            m['notifications'][r['value']] = m['notifications'].get(r['value'], 0) + 1
    ended = [d for _, _, d in subs if re.search(r'explore (succeeded|failed)', d)]
    m['explore_end'] = ended[-1] if ended else 'not ended'
    m['sim_contact_samples'] = next((r['value'] for r in tl if r['kind'] == 'monitor_end'), '')

    # map vs ground truth
    yaml_path = os.path.join(maps, 'house.yaml')
    truth_path = os.path.join(out, 'map', 'truth.npz')
    cls = None
    if os.path.isfile(yaml_path):
        cls, res, org = read_map(yaml_path)
        m['map_free_m2'] = round(float((cls == 1).sum()) * res * res, 1)
        m['map_occupied_m2'] = round(float((cls == -1).sum()) * res * res, 1)
        m['map_cells'] = list(cls.shape[::-1])
    if cls is not None and len(pair) > 10:
        pa = np.array(pair)
        rot, t, resid = kabsch(pa[:, :2], pa[:, 2:])
        m['map_to_world'] = {'yaw_deg': round(math.degrees(math.atan2(rot[1, 0], rot[0, 0])), 2), 't': [round(float(v), 3) for v in t]}
        m['frame_residual_m'] = {'mean': round(float(resid.mean()), 3), 'p95': round(float(np.percentile(resid, 95)), 3),
                                 'max': round(float(resid.max()), 3), 'final': round(float(resid[-1]), 3)}
        if os.path.isfile(truth_path):
            tz = np.load(truth_path)
            occ, inside, reach, o, tres = tz['occ'], tz['inside'], tz['reach'], tz['origin'], float(tz['res'])
            jj, ii = np.indices(occ.shape)
            wx, wy = o[0] + (ii + 0.5) * tres, o[1] + (jj + 0.5) * tres
            pw = np.stack([wx.ravel(), wy.ravel()], 1)
            pm = (pw - t) @ rot                       # world -> map frame (rot is orthogonal)
            ci = np.floor((pm[:, 0] - org[0]) / res).astype(int)
            cj = np.floor((pm[:, 1] - org[1]) / res).astype(int)
            ok = (ci >= 0) & (ci < cls.shape[1]) & (cj >= 0) & (cj < cls.shape[0])
            val = np.zeros(len(pw), np.int8)
            val[ok] = cls[cj[ok], ci[ok]]
            val = val.reshape(occ.shape)
            known_free = val == 1
            m['truth'] = {'free_inside_walls_m2': round(float(inside.sum()) * tres * tres, 1),
                          'reachable_m2': round(float(reach.sum()) * tres * tres, 1)}
            m['coverage'] = {'mapped_free_of_inside': round(float((known_free & inside).sum() / max(inside.sum(), 1)), 3),
                             'mapped_free_of_reachable': round(float((known_free & reach).sum() / max(reach.sum(), 1)), 3),
                             'mapped_free_inside_m2': round(float((known_free & inside).sum()) * tres * tres, 1)}
            wallcells = occ & ~inside & _near(inside, 3)       # wall cells next to the inside region
            map_occ = val == -1
            m['coverage']['wall_cells_with_map_occupied_within_0.10m'] = round(
                float((wallcells & _near(map_occ, 2)).sum() / max(wallcells.sum(), 1)), 3)
            zones = {}
            ridx = room_index(wx, wy)
            for k, name in enumerate(ROOMS):
                sel = ridx == k
                area = (sel & reach).sum()
                zones[name] = {'reachable_m2': round(float(area) * tres * tres, 1),
                               'mapped_pct': round(100.0 * float((sel & reach & known_free).sum()) / max(area, 1), 1),
                               'visited': bool(_visited(world, ROOMS[name], 1.5, ridx, wx, wy, k))}
            m['zones'] = zones
            _plot(out, run, cls, res, org, pa, (rot, t), (occ, inside, reach, o, tres, known_free), os.path.join(logs, 'map_final.png'), m)
    json.dump(m, open(os.path.join(logs, 'metrics.json'), 'w'), indent=1)
    text = verdict(m, tl)
    open(os.path.join(logs, 'verdict.md'), 'w').write(text)
    print(text)


def _near(mask, n):
    out = mask.copy()
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            out |= np.roll(np.roll(mask, dr, 0), dc, 1)
    return out


def _visited(world, centre, _r, ridx, wx, wy, k):
    """True when a trajectory sample lies in the Voronoi cell of room k."""
    if not len(world):
        return False
    return bool((room_index(world[:, 0], world[:, 1]) == k).any())


def _plot(out, run, cls, res, org, pa, tf, tr, path, m):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rot, t = tf
    occ, inside, reach, o, tres, known_free = tr
    fig, ax = plt.subplots(1, 2, figsize=(18, 8))
    h, w = cls.shape
    img = np.full((h, w, 3), 0.80)
    img[cls == 1] = (1, 1, 1)
    img[cls == -1] = (0, 0, 0)
    ext = [org[0], org[0] + w * res, org[1], org[1] + h * res]
    ax[0].imshow(img, origin='lower', extent=ext, interpolation='nearest')
    sc = ax[0].scatter(pa[:, 0], pa[:, 1], c=np.arange(len(pa)), s=3, cmap='plasma')
    ax[0].plot(pa[0, 0], pa[0, 1], 'g^', ms=10, label='dock / start')
    ax[0].plot(pa[-1, 0], pa[-1, 1], 'rs', ms=7, label='end')
    ax[0].set_title(f'SLAM map (map frame) and trajectory (map->base_link), run {run}\n'
                    f'free {m.get("map_free_m2")} m2, path {m["path_length_m"]} m, sim {m["sim_s"]:.0f} s, wall {m["wall_s"]:.0f} s')
    ax[0].legend(loc='lower right')
    fig.colorbar(sc, ax=ax[0], label='sample index (1 per wall s)')
    # truth panel in the world frame: reachable and mapped (green), reachable not mapped (red), other free (light), walls (black)
    th, tw = occ.shape
    ti = np.full((th, tw, 3), 0.92)
    ti[inside & ~reach] = (0.80, 0.85, 0.95)
    ti[reach & ~known_free] = (0.90, 0.30, 0.30)
    ti[reach & known_free] = (0.35, 0.75, 0.35)
    ti[occ] = (0, 0, 0)
    ax[1].imshow(ti, origin='lower', extent=[o[0], o[0] + tw * tres, o[1], o[1] + th * tres], interpolation='nearest')
    for name, (cx, cy) in ROOMS.items():
        z = m['zones'][name]
        ax[1].text(cx, cy, f"{name}\n{z['mapped_pct']}%", fontsize=8, color='blue', ha='center', va='center')
    wp = np.array([(r[2], r[3]) for r in pa])
    ax[1].plot(wp[:, 0], wp[:, 1], 'k-', lw=0.4, alpha=0.6)
    c = m['coverage']
    ax[1].set_title('Ground truth (world frame): green = reachable and mapped, red = reachable and NOT mapped,\n'
                    f'blue-grey = inside walls but not reachable for the robot; reachable mapped {100 * c["mapped_free_of_reachable"]:.0f} %')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def verdict(m, tl):
    def has(kind, pat):
        return any(r['kind'] == kind and re.search(pat, r['value'] + ' ' + r['detail']) for r in tl)
    c = m.get('coverage', {})
    rows = [
        ('Boot: recorder saw CHARGED, docked robot', 'yes (start)', has('ia368ii_mode', 'CHARGED')),
        ('Undock then EXPLORING', 'yes', m.get('explore_entries', 0) >= 1),
        ('Pocket exit succeeded', 'yes', m['log_counts'].get('pocket_exit_ok', 0) >= 1),
        ('Nav2 goals reached (>= 5)', 'yes', m['nav_goals']['SUCCEEDED'] >= 5),
        ('Battery cycle: dock, CHARGING, back to CLEANING', 'yes', m.get('battery_cycles', 0) >= 1),
        ('Supervisor resumed EXPLORING after charging', 'yes', m.get('explore_entries', 0) >= 2 and m.get('battery_cycles', 0) >= 1),
        ('Exploration ended on its own ("explore succeeded")', 'yes', 'succeeded' in m.get('explore_end', '')),
        ('Teleop messages reaching the mux', 'n/a', m['teleop_msgs'] == 0),
        ('Map saved (house.pgm)', 'yes', 'map_free_m2' in m),
        ('Reachable area mapped >= 80 %', 'yes', c.get('mapped_free_of_reachable', 0) >= 0.8),
    ]
    out = [f'# Mapping run {m["run"]}', '', '| Check | Autonomous | Result |', '|---|---|---|']
    out += [f'| {n} | {a} | {"PASS" if ok else "FAIL"} |' for n, a, ok in rows]
    out += ['', '| Metric | Value |', '|---|---|']
    flat = [('wall s / sim s', f'{m["wall_s"]:.0f} / {m["sim_s"]:.0f}'), ('path length m', m['path_length_m']),
            ('nav goals', m['nav_goals']), ('explore goals', m['explore_goals']), ('log counts', m['log_counts']),
            ('battery docks / cycles', f'{m["battery_docks"]} / {m["battery_cycles"]}'), ('stuck events', m['stuck_events']),
            ('notifications', m['notifications']), ('explore end', m['explore_end']), ('teleop msgs', m['teleop_msgs']),
            ('map free / occupied m2', f'{m.get("map_free_m2")} / {m.get("map_occupied_m2")}'), ('truth', m.get('truth')),
            ('coverage', c), ('frame residual (drift vs ground truth)', m.get('frame_residual_m')), ('zones', m.get('zones'))]
    out += [f'| {k} | {v} |' for k, v in flat]
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
