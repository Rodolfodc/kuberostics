"""Pure test of the wall plan; no simulator needed (pytest tools/sim_bench/test_solid_walls.py)."""
from solid_walls import SOLID_ALIASES, missing, plan_solid


def rec(alias, respondable, static=True):
    return {'alias': alias, 'static': static, 'respondable': respondable}


def test_walls_are_planned_when_not_respondable():
    assert plan_solid([rec('/house/walls', False), rec('/house/floor', False)]) == ['/house/walls']


def test_idempotent_when_already_solid():
    assert plan_solid([rec('/house/walls', True)]) == []


def test_minimum_set_leaves_floor_roof_doors_furniture():
    assert SOLID_ALIASES == ('/house/walls',)
    others = [rec(a, False) for a in ('/house/floor', '/house/roof', '/house/door_entrance_corridor/door', '/house/sofa[0]')]
    assert plan_solid(others + [rec('/house/walls', True)]) == []


def test_missing_shape_reported_not_planned():
    assert plan_solid([rec('/house/floor', False)]) == []
    assert missing([rec('/house/floor', False)]) == ['/house/walls']
