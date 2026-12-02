#!/usr/bin/env python3
"""Local-only (Art. V). Did the robot's body overlap the house during a run? Replays the 1 Hz ground-truth poses of
dock_run_goal.py traces (map frame) with the simulation paused and tests the respondable shapes of /myRobot against
/house (static geometry test; the House shapes let the robot drive through them, so a run does not show a contact by
itself). Restores the robot pose and resumes. Usage: dock_run_replay_check.py TRACE.jsonl [...]"""
import json
import os
import sys

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
sim = RemoteAPIClient().require('sim')
opened = os.path.realpath(sim.getStringParam(sim.stringparam_scene_path_and_name))
if opened != os.path.realpath(os.path.join(REPO, '.sim', 'scene-23000.ttt')):
    raise SystemExit(f'refusing: the open scene is {opened}, not the working copy')
robot = sim.getObject('/myRobot')
house = sim.createCollection(0)
sim.addItemToCollection(house, sim.handle_tree, sim.getObject('/house'), 0)
shapes = [h for h in sim.getObjectsInTree(robot, sim.sceneobject_shape, 0)
          if sim.getObjectInt32Param(h, sim.shapeintparam_respondable)]
old = (sim.getObjectPosition(robot, -1), sim.getObjectOrientation(robot, -1))
sim.pauseSimulation()
try:
    for path in sys.argv[1:]:
        poses, seen = [], set()
        for line in open(path):
            rec = json.loads(line)
            if rec.get('event') == 'sample' and rec.get('pose'):
                key = (round(rec['pose'][0], 2), round(rec['pose'][1], 2), round(rec['pose'][2], 2))
                if key not in seen:
                    seen.add(key)
                    poses.append(rec['pose'])
        hits = []
        for x, y, yaw in poses:
            sim.setObjectPosition(robot, -1, [4.100 - y, 5.216 + x, 0.08])
            sim.setObjectOrientation(robot, -1, [0.0, 0.0, yaw])
            if any(sim.checkCollision(h, house)[0] for h in shapes):
                hits.append((x, y, yaw))
        first = ' first (%.3f, %.3f, %.2f)' % hits[0] if hits else ''
        print('%s: %d of %d poses overlap /house%s' % (os.path.basename(path), len(hits), len(poses), first))
finally:
    sim.setObjectPosition(robot, -1, old[0])
    sim.setObjectOrientation(robot, -1, old[1])
    sim.resetDynamicObject(robot | sim.handleflag_model)
    sim.destroyCollection(house)
    sim.startSimulation()
