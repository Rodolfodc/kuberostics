"""Makes the House walls solid in the RUNNING simulator (local-only helper, Art. V).

The House scene ships with /house/walls static and NOT respondable, so nothing stops the robot at a wall (stuck detection,
escape and the RL policy cannot be exercised). This module sets the respondable flag of the minimum set of shapes at run
time, through the Remote API, on the working copy that tools/sim.sh makes. The original scene file is never touched and
nothing here saves a scene.

Pure part (no simulator): plan_solid(records) -> aliases whose respondable flag must be switched on. Idempotent: records
that are already solid give an empty plan.
Simulator part: ensure_solid_walls(sim) applies the plan and, when the simulation is running, resets the dynamic object so
the physics engine sees the change.
"""

# Minimum set: only the wall mesh. The floor is not needed (/ResizableFloorLarge/element is already static and respondable
# and carries the robot); doors, furniture and the roof stay as they are.
SOLID_ALIASES = ('/house/walls',)


def plan_solid(records, wanted=SOLID_ALIASES):
    """records: iterable of dicts with 'alias', 'static' (bool) and 'respondable' (bool).
    Returns the sorted list of aliases (from `wanted`) that exist and are not respondable yet.
    A wanted shape that is not static is returned too (a respondable dynamic wall would fall), flagged by the caller."""
    by_alias = {r['alias']: r for r in records}
    return sorted(a for a in wanted if a in by_alias and not by_alias[a]['respondable'])


def missing(records, wanted=SOLID_ALIASES):
    present = {r['alias'] for r in records}
    return sorted(a for a in wanted if a not in present)


def read_record(sim, alias):
    h = sim.getObject(alias)
    return {'alias': alias, 'handle': h,
            'static': bool(sim.getObjectInt32Param(h, sim.shapeintparam_static)),
            'respondable': bool(sim.getObjectInt32Param(h, sim.shapeintparam_respondable))}


def ensure_solid_walls(sim, wanted=SOLID_ALIASES):
    """Switches the wall shapes to respondable. Returns {alias: respondable after the call}. Raises if a wanted shape is
    missing (wrong scene) or not static."""
    records = []
    for alias in wanted:
        try:
            records.append(read_record(sim, alias))
        except Exception as exc:
            raise RuntimeError(f'{alias} not found in the scene ({exc}): is this the House scene copy?')
    for r in records:
        if not r['static']:
            raise RuntimeError(f"{r['alias']} is not static; refusing to make it respondable")
    running = sim.getSimulationState() != sim.simulation_stopped
    for r in records:
        if r['alias'] in plan_solid(records, wanted):
            sim.setObjectInt32Param(r['handle'], sim.shapeintparam_respondable, 1)
            if running:
                sim.resetDynamicObject(r['handle'])     # a changed flag does not reach the engine of a running simulation
    return {r['alias']: bool(sim.getObjectInt32Param(r['handle'], sim.shapeintparam_respondable)) for r in records}
