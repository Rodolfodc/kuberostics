#!/usr/bin/env python3
"""Local-only (Art. V): catches the `<handle>Charging` flag of the beacon script with the robot at its docked start pose. The beacon checks once per
simulation second and the model's battery script consumes (clears) the flag, so the battery script is switched off for the test (working copy;
switched on again at the end) and the flag is polled after every simulation step with the Beacon signal set. Needs the simulation stopped at
the start; leaves it stopped. Usage: dock_scene_charge_probe.py [--seconds 4] [--port 23000]"""
import argparse
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ap = argparse.ArgumentParser()
ap.add_argument('--seconds', type=float, default=4.0)
ap.add_argument('--port', type=int, default=23000)
a = ap.parse_args()
sim = RemoteAPIClient(port=a.port).require('sim')
robot = sim.getObject('/myRobot')
batt = sim.getObject('/myRobot/battery')
sim.setScriptInt32Param(batt, sim.scriptintparam_enabled, 0)
try:
    sim.setStepping(True)
    sim.startSimulation()
    seen, strength = [], None
    for i in range(int(a.seconds / 0.05)):
        sim.setInt32Signal('Beacon', robot)
        sim.step()
        c = sim.getInt32Signal(f'{robot}Charging')
        s = sim.getFloatSignal(f'{robot}StrengthSignal')
        strength = s if s is not None else strength
        if c is not None and (not seen or seen[-1][1] != c):
            seen.append((round(sim.getSimulationTime(), 2), c))
    print('Charging flag changes (sim time, value):', seen or 'none', '| last strength', strength)
finally:
    sim.stopSimulation()
    time.sleep(2)
    sim.setScriptInt32Param(batt, sim.scriptintparam_enabled, 1)
    print('stopped, battery script enabled again')
