#!/usr/bin/env python3
"""Adds the course charging dock (/chargingBase with its beacon script and ir_beam sensor) to the House scene
WORKING COPY, at a chosen pose. Local-only helper (Art. V): needs a simulator started by tools/sim.sh.

The dock model is not versioned (course material): `export` writes it once from a simulator that has the course scene
'Evaluation scene3.2_students.ttt' loaded (start it with SCENE_SRC=<that file> tools/sim.sh start), `add` loads it
into the House scene copy. Both refuse to act unless the open scene is the copy that tools/sim.sh makes (.sim/scene-<port>.ttt);
nothing here ever saves a scene.

  dock_scene_setup.py export [--model .sim/chargingBase.ttm] [--port 23000]
  dock_scene_setup.py dock-robot [--robot-offset 0.17] [--port 23000]
  dock_scene_setup.py unocclude [--port 23000]
  dock_scene_setup.py add [--x 0] [--y 0] [--yaw 0] [--z 0.05] [--model .sim/chargingBase.ttm] [--port 23000]

Pose: x, y in metres in the simulator world frame (the map frame of the bridges); yaw in degrees is the direction of
the beam, counter-clockwise from +x (default -90: toward world -y; the course scene has the beam along +y, yaw 90; the pose 0,0 is inside a House wall).
`add` also installs the relaxed beacon rule (patch_beacon), so the stock model with a detectable Kinect works: `unocclude` is NOT needed any more and is
kept only as an optional experiment (it hides the Kinect from every proximity sensor, which the owner decided not to do).
`unocclude` (optional, not used) clears the 'detectable' flag of every robot shape except /myRobot/dockingSensor: a proximity sensor reports only the NEAREST
detectable object, and the Kinect (body, base, glass) sits 1 cm in front of the docking sensor, so with it detectable the beam
never reports the docking sensor and the beacon stays silent. It changes the working copy only (not the .ttm).
`dock-robot` places /myRobot on the dock (needs a stopped simulation): robot origin `--robot-offset` metres from the dock origin along
the beam axis, front (local +y, where the docking sensor is) facing the dock, so the docking sensor is offset-0.09 m from the dock origin
(the beacon starts charging at <= 0.1 m). Prints the sensor distance the beam reads and the collisions of the robot with /house.
Idempotent: when /chargingBase already exists it is moved to the pose, never loaded twice. Loading needs a stopped simulation;
moving an existing dock works in any state.
"""
import argparse
import math
import os
import re
import sys

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
COURSE_BEAM_YAW_DEG = 90.0      # in the course scene the dock base has yaw 0 and the beam points along +y


def require_working_copy(sim, port):
    """Refuses to touch a scene that is not the copy tools/sim.sh made for this port."""
    path = os.path.realpath(sim.getStringParam(sim.stringparam_scene_path_and_name))
    want = os.path.realpath(os.path.join(REPO, '.sim', f'scene-{port}.ttt'))
    if path != want:
        raise SystemExit(f'refusing: the open scene is {path}, not the working copy {want}')


MARKER = '-- bench: relaxed robot rule'
OLD_STRENGTH = """    state,distance, detectPoint,detectedObjectHandle=sim.readProximitySensor(beaconHandle)
    signalStrength= 1 - distance / maxSignalDistance
    if detectedObjectHandle== dockingSensorHandle then
        return signalStrength, relativeAngle
"""
NEW_STRENGTH = """    state,distance, detectPoint,detectedObjectHandle=sim.readProximitySensor(beaconHandle)
    -- bench: relaxed robot rule. Any object of the robot hit by the beam (the Kinect sits 1 cm in front of the docking sensor) counts; the
    -- strength is measured from the poses to the docking sensor front face (half thickness 0.005), so it does not depend on what the beam hit.
    local owner=sim.getObjectParent(dockingSensorHandle)
    local mine=false
    local h=detectedObjectHandle
    while state==1 and h~=nil and h~=-1 do
        if h==owner then mine=true break end
        h=sim.getObjectParent(h)
    end
    if mine then
        local bp=sim.getObjectPosition(beaconHandle, -1)
        local dd=math.sqrt((roombaPos[1]-bp[1])^2+(roombaPos[2]-bp[2])^2+(roombaPos[3]-bp[3])^2)-0.005
        local sgn=1 - dd / maxSignalDistance
        if sgn<0 then return nil,nil end
        return sgn, relativeAngle
"""
OLD_CHARGE = r"        res,dist,dp,detectedHandle=sim\.readProximitySensor\(sensorHandle\)\n.*?print\(\"beacon: \",res, sim\.getObjectAlias\(detectedHandle\),checkIfRobot\(detectedHandle\) \)\n"
NEW_CHARGE = """        res,dist,dp,detectedHandle=sim.readProximitySensor(sensorHandle)
        -- bench: relaxed robot rule. The robot is the ancestor model whose alias starts with myRobot; the distance is the one of its docking sensor.
        local robotBase=nil
        local hh=detectedHandle
        while res==1 and hh~=nil and hh~=-1 do
            if sim.getBoolProperty(hh,'modelBase') and string.sub(sim.getObjectAlias(hh),1,7)=="myRobot" then robotBase=hh break end
            hh=sim.getObjectParent(hh)
        end
        detectedHandle=robotBase
        if robotBase~=nil then
            local dsh=sim.getObject("/"..sim.getObjectAlias(robotBase).."/dockingSensor")
            local bp=sim.getObjectPosition(sensorHandle,-1)
            local dpp=sim.getObjectPosition(dsh,-1)
            dist=math.sqrt((dpp[1]-bp[1])^2+(dpp[2]-bp[2])^2+(dpp[3]-bp[3])^2)-0.005
        end
        print("beacon: ",res, robotBase and sim.getObjectAlias(robotBase) or "-", dist)
"""


def patch_beacon(sim):
    """Installs the relaxed robot rule in /chargingBase/beacon (text patch of the loaded script; idempotent, working copy only).
    Approach signals and the Charging rule accept any object of the robot, not only /myRobot/dockingSensor, and the distance is taken to the
    docking sensor front face from the poses, so the strength stays 1 - d/2 with d to the docking sensor. Non-robot objects still give nothing."""
    sc = sim.getObject('/chargingBase/beacon')
    code = sim.getStringProperty(sc, 'code').replace('\r\n', '\n')
    if MARKER in code:
        print('beacon script: relaxed rule already installed')
        return
    # the course text has trailing spaces on some lines: match ignoring trailing whitespace
    code = '\n'.join(l.rstrip() for l in code.split('\n'))
    old_norm = '\n'.join(l.rstrip() for l in OLD_STRENGTH.split('\n'))
    code2, n1 = code.replace(old_norm, NEW_STRENGTH), code.count(old_norm)
    code3, n2 = re.subn(OLD_CHARGE, lambda m: NEW_CHARGE, code2, flags=re.S)
    if n1 != 1 or n2 != 1:
        raise SystemExit('beacon script differs from the course text (%d, %d matches): patch not applied, nothing changed' % (n1, n2))
    code = code3
    sim.setStringProperty(sc, 'code', MARKER + '\n' + code)
    print('beacon script: relaxed robot rule installed')


def find(sim, path):
    try:
        return sim.getObject(path)
    except Exception:
        return None


def beam_yaw_deg(sim, base):
    """Measured beam direction: world heading of the ir_beam z axis (the sensing direction)."""
    m = sim.getObjectMatrix(sim.getObject('/chargingBase/ir_beam'), sim.handle_world)
    return math.degrees(math.atan2(m[6], m[2]))     # z axis = (m[2], m[6], m[10])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['export', 'add', 'unocclude', 'dock-robot'])
    ap.add_argument('--port', type=int, default=23000)
    ap.add_argument('--model', default=os.path.join(REPO, '.sim', 'chargingBase.ttm'))
    ap.add_argument('--x', type=float, default=4.10, help='default: kitchen north wall, bare wall pocket east of the cabinet run')
    ap.add_argument('--y', type=float, default=5.386, help='wall face 5.40 minus the base half thickness 0.015, plus 1 mm')
    ap.add_argument('--z', type=float, default=0.05, help='dock base height (course value 0.05, floor at 0)')
    ap.add_argument('--robot-offset', type=float, default=0.17, help='dock-robot: robot origin distance from the dock origin along the beam')
    ap.add_argument('--yaw', type=float, default=-90.0, help='beam direction in degrees from +x (default -90: toward world -y, like the fridge)')
    a = ap.parse_args()
    sim = RemoteAPIClient(port=a.port).require('sim')
    require_working_copy(sim, a.port)
    model = os.path.abspath(a.model)
    base = find(sim, '/chargingBase')
    if a.cmd == 'export':
        if base is None:
            raise SystemExit('no /chargingBase in the open scene (load the course scene copy first)')
        os.makedirs(os.path.dirname(model), exist_ok=True)
        sim.saveModel(base, model)
        print('exported', model, os.path.getsize(model), 'bytes')
        return
    if a.cmd == 'unocclude':
        robot = find(sim, '/myRobot')
        if robot is None:
            raise SystemExit('no /myRobot in the open scene')
        for h in sim.getObjectsInTree(robot, sim.sceneobject_shape, 0):
            name = sim.getObjectAlias(h, 1)
            want = name == '/myRobot/dockingSensor'
            if sim.getBoolProperty(h, 'detectable') != want and name != '/myRobot':
                sim.setBoolProperty(h, 'detectable', want)
                print('detectable=%s: %s' % (want, name))
        print('robot shapes detectable now:', [sim.getObjectAlias(h, 1) for h in sim.getObjectsInTree(robot, sim.sceneobject_shape, 0)
                                               if sim.getBoolProperty(h, 'detectable')])
        return
    if a.cmd == 'dock-robot':
        robot = find(sim, '/myRobot')
        if base is None or robot is None:
            raise SystemExit('needs /chargingBase (add) and /myRobot in the open scene')
        if sim.getSimulationState() != sim.simulation_stopped:
            raise SystemExit('stop the simulation first (the pose would be lost on the next stop)')
        beam = sim.getObject('/chargingBase/ir_beam')
        bp = sim.getObjectPosition(beam, sim.handle_world)
        m = sim.getObjectMatrix(beam, sim.handle_world)
        ax = (m[2], m[6])
        yaw = math.atan2(ax[1], ax[0]) + math.pi - math.pi / 2        # heading toward the dock minus 90 deg (front is local +y)
        pos = [bp[0] + ax[0] * a.robot_offset, bp[1] + ax[1] * a.robot_offset, 0.08]
        sim.setObjectPosition(robot, sim.handle_world, pos)
        sim.setObjectOrientation(robot, sim.handle_world, [0.0, 0.0, yaw])
        ds = sim.getObject('/myRobot/dockingSensor')
        dp = sim.getObjectPosition(ds, sim.handle_world)
        print('robot at (%.3f, %.3f), yaw %.1f deg, docking sensor at distance %.3f m from the beam origin' % (
            pos[0], pos[1], math.degrees(yaw), math.hypot(dp[0] - bp[0], dp[1] - bp[1])))
        col = sim.createCollection(0)
        sim.addItemToCollection(col, sim.handle_tree, sim.getObject('/house'), 0)
        hits = [sim.getObjectAlias(h, 1) for h in sim.getObjectsInTree(robot, sim.sceneobject_shape, 0)
                if sim.getObjectInt32Param(h, sim.shapeintparam_respondable) and sim.checkCollision(h, col)[0]]
        sim.destroyCollection(col)
        print('robot shapes colliding with /house:', hits or 'none')
        res, dist, _, hit, _ = sim.checkProximitySensor(beam, sim.handle_all)
        print('beam sees %s at %.3f m' % (sim.getObjectAlias(hit, 1) if res else None, dist if res else 0.0))
        return
    if base is None:
        if sim.getSimulationState() != sim.simulation_stopped:
            raise SystemExit('the simulation is running: loading a model needs it stopped (moving an existing dock does not)')
        if not os.path.isfile(model):
            raise SystemExit(f'dock model not found: {model} (run the export command on the course scene first)')
        base = sim.loadModel(model)
        print('loaded', model, '-> handle', base)
    else:
        print('/chargingBase already in the scene: only moving it')
    # the course dock: beam sensor 8 cm above the base origin, sensing axis (local z) along the base +y. After a simulation stop the
    # simulator restored a stale pose of this child once (observed: beam 7.5 m away from the base), so it is re-asserted here and read back.
    patch_beacon(sim)
    beam = sim.getObject('/chargingBase/ir_beam')
    sim.setObjectPosition(beam, base, [0.0, 0.0, 0.08])
    sim.setObjectOrientation(beam, base, [-math.pi / 2, 0.0, 0.0])
    sim.setObjectPosition(base, sim.handle_world, [a.x, a.y, a.z])
    sim.setObjectOrientation(base, sim.handle_world, [0.0, 0.0, math.radians(a.yaw - COURSE_BEAM_YAW_DEG)])
    got = sim.getObjectPosition(base, sim.handle_world)
    print('dock base at (%.3f, %.3f, %.3f); beam yaw %.1f deg (requested %.1f)' % (*got, beam_yaw_deg(sim, base), a.yaw))
    # the beam stops at the first detectable object: a wall or furniture in front of the dock hides the robot from it
    res, dist, _, hit, _ = sim.checkProximitySensor(sim.getObject('/chargingBase/ir_beam'), sim.handle_all)
    if res:
        print('WARNING: the beam first hits %s at %.2f m (beam range 2.0 m, beam origin 1 cm ahead of the dock axis)%s' % (
            sim.getObjectAlias(hit, 1), dist, ': the dock is inside or against that object, the robot cannot be seen by it' if dist < 0.3 else ''))
    else:
        print('beam clear over its 2.0 m range')


if __name__ == '__main__':
    sys.exit(main())
