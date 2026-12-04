"""Pure tests of the bench helpers of the whole-house mapping run (no simulator). Run: python3 -m pytest tools/sim_bench/test_map_report.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import house_truth_map as ht  # noqa: E402
import map_report as mr  # noqa: E402


def test_kabsch_recovers_rotation_and_translation():
    rng = np.random.default_rng(1)
    src = rng.uniform(-5, 5, (50, 2))
    th = 0.7
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    dst = src @ rot.T + np.array([2.0, -1.0])
    r, t, resid = mr.kabsch(src, dst)
    assert np.allclose(r, rot, atol=1e-9) and np.allclose(t, [2.0, -1.0], atol=1e-9) and resid.max() < 1e-9


def test_path_length_ignores_jumps():
    assert mr.path_length([[0, 0], [0.5, 0], [10, 0], [10.5, 0]]) == 1.0


def test_count_goals_keeps_last_status():
    rows = [{'kind': 'nav_status', 'value': 'aa:EXECUTING'}, {'kind': 'nav_status', 'value': 'aa:SUCCEEDED bb:ACCEPTED'}]
    assert mr.count_goals(rows, 'nav_status') == {'aa': 'SUCCEEDED', 'bb': 'ACCEPTED'}


def test_parse_pgm_and_classes(tmp_path):
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# c\n3 2\n255\n' + bytes([0, 205, 254, 254, 0, 205]))
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n')
    cls, res, org = mr.read_map(str(tmp_path / 'm.yaml'))
    assert cls.shape == (2, 3) and res == 0.05 and org == (-1.0, -2.0)
    assert cls[0].tolist() == [1, -1, 0] and cls[1].tolist() == [-1, 0, 1]      # row 0 is the bottom (y up)


def test_flood_and_inflate():
    free = np.ones((10, 10), bool)
    free[:, 5] = False
    assert ht.flood(free, (0, 0)).sum() == 50
    occ = np.zeros((20, 20), bool)
    occ[10, 10] = True
    assert ht.inflate(occ, 0.10).sum() > 1


def test_fill_box_and_slice():
    corners = [[x, y, z] for x in (0.0, 0.4) for y in (0.0, 0.2) for z in (0.0, 0.5)]
    g = ht.fill_box(corners, -0.05, -0.05, 10, 10)
    assert 6 <= g.sum() <= 40
    segs = ht.slice_triangles([[0, 0, 0], [1, 0, 1], [0, 1, 1]], [[0, 1, 2]], 0.5)
    assert segs.shape == (1, 2, 2)
