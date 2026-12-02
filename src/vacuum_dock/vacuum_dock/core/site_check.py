"""Dock site check on a saved map (spec 012-R41). Pure Python (numpy through `GridView`), no ROS.

Verifies that the staging pose and the corridor from it to the docked base pose are free for a robot of radius
`robot_radius_m`, and that the dock stands on an occupied or unknown cell. Returns the problems as text; the caller
decides what to do with them.
"""
import math
from typing import List

from vacuum_grid.grid_view import OCCUPIED, GridView
from vacuum_sim_bridge.dock_profile import DockProfile

BEHIND_BEAM_ORIGIN_M = (0.05, 0.10, 0.15)     # where the dock body is expected, behind the beam origin


def check_dock_site(grid: GridView, dock: DockProfile, robot_radius_m: float) -> List[str]:
    problems: List[str] = []
    blocked = grid.inflated_obstacles(robot_radius_m)
    heading = dock.docked_base_yaw
    step = grid.resolution
    length = dock.staging_distance_m
    count = max(1, int(math.ceil(length / step)))
    for i in range(count + 1):
        along = length * (1.0 - i / count)                     # from the staging pose to the docked base
        x = dock.docked_base_x - along * math.cos(heading)
        y = dock.docked_base_y - along * math.sin(heading)
        problem = _cell_problem(grid, blocked, x, y)
        if problem:
            where = 'staging pose' if i == 0 else 'corridor'
            problems.append(f'{where} at map ({x:.2f}, {y:.2f}): {problem}')
            if i > 0:
                break                                           # one corridor finding is enough
    problems.extend(_dock_problems(grid, dock))
    return problems


def _cell_problem(grid: GridView, blocked, x: float, y: float) -> str:
    row, col = grid.world_to_cell(x, y)
    if not grid.in_bounds(row, col):
        return 'outside the grid'
    if blocked[row, col]:
        return 'within the robot radius of an obstacle'
    return ''


def _dock_problems(grid: GridView, dock: DockProfile) -> List[str]:
    row, col = grid.world_to_cell(dock.x, dock.y)
    if not grid.in_bounds(row, col):
        return [f'dock at map ({dock.x:.2f}, {dock.y:.2f}) is outside the grid']
    behind = [(dock.x - d * math.cos(dock.yaw), dock.y - d * math.sin(dock.yaw)) for d in BEHIND_BEAM_ORIGIN_M]
    for x, y in behind:
        r, c = grid.world_to_cell(x, y)
        if grid.in_bounds(r, c) and grid.cells[r, c] != 0:     # occupied or unknown (the border)
            return []
    return [f'dock at map ({dock.x:.2f}, {dock.y:.2f}): no occupied or unknown cell within '
            f'{BEHIND_BEAM_ORIGIN_M[-1]} m behind the beam origin']
