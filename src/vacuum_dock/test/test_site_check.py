"""check_dock_site (pure). Requirements: 012-R41."""
import numpy as np

from vacuum_dock.core.site_check import check_dock_site
from vacuum_grid.grid_view import GridView
from vacuum_sim_bridge.dock_profile import DockProfile

DOCK = DockProfile()


def room(res=0.05):
    """4 x 3 m free room around the map origin with the dock on a wall at x = 0.25 (cells behind the beam origin)."""
    cells = np.zeros((60, 80), dtype=np.int8)
    grid = GridView(cells, res, origin_x=-2.0, origin_y=-1.5)
    r, c = grid.world_to_cell(0.25, 0.0)
    cells[:, c:] = 100                                   # wall and everything behind it
    return grid, cells


def test_012_R41_free_staging_corridor_and_dock_on_a_wall_pass():
    grid, _ = room()
    assert check_dock_site(grid, DOCK, 0.18) == []


def test_012_R41_blocked_staging_pose_is_reported():
    grid, cells = room()
    r, c = grid.world_to_cell(-1.0, 0.0)
    cells[r - 2:r + 3, c - 2:c + 3] = 100
    problems = check_dock_site(grid, DOCK, 0.18)
    assert any('staging pose' in p for p in problems)


def test_012_R41_an_obstacle_in_the_corridor_is_reported_with_its_place():
    grid, cells = room()
    r, c = grid.world_to_cell(-0.5, 0.0)
    cells[r - 1:r + 2, c - 1:c + 2] = 100
    problems = check_dock_site(grid, DOCK, 0.18)
    assert any('corridor' in p for p in problems)


def test_012_R41_a_dock_in_free_space_is_reported():
    grid, cells = room()
    cells[:, :] = 0
    problems = check_dock_site(grid, DOCK, 0.18)
    assert any('dock' in p and 'occupied' in p for p in problems)


def test_012_R41_a_dock_outside_the_grid_is_reported():
    grid = GridView(np.zeros((10, 10), dtype=np.int8), 0.05, origin_x=10.0, origin_y=10.0)
    assert any('outside' in p for p in check_dock_site(grid, DOCK, 0.18))
