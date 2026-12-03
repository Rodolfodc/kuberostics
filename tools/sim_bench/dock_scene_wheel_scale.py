#!/usr/bin/env python3
"""Local-only (Art. V): measures the real speed of the robot for a commanded Twist, on the working copy scene, to compare the
two wheel paths into the model's python_controler (which divides the wheel speed signal by the wheel radius 0.05 itself):
  course : the course bumper_and_velocity_node arithmetic, ((v -/+ L/2 w) / 0.0975) written to <handle>leftVel/rightVel (re-written at
           40 Hz because the scene clears the signals every step; the course node itself is not run: it freezes sim time)
  ros    : nothing is written here; a real Twist stream (ours: vacuum_sim_bridge my_robot_cmd_vel_node on /myRobot/cmd_vel) is running elsewhere
The robot is teleported to a start pose, the simulation is run in real time, and displacement and yaw change are read from the
simulator over a simulation-time window.
Usage: dock_scene_wheel_scale.py MODE --v V --w W [--sim-seconds 1.0] [--x X --y Y --heading-deg H] [--port 23000]"""
import argparse
import math
import threading
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

ap = argparse.ArgumentParser()
ap.add_argument('mode', choices=['course', 'ros'])
ap.add_argument('--v', type=float, default=0.05)
ap.add_argument('--w', type=float, default=0.0)
ap.add_argument('--sim-seconds', type=float, default=1.0)
ap.add_argument('--x', type=float, default=1.0)
ap.add_argument('--y', type=float, default=-2.0)
ap.add_argument('--heading-deg', type=float, default=0.0, help='world heading of the robot front (local +y)')
ap.add_argument('--settle', type=float, default=1.0, help='simulation seconds to wait before the measuring window')
ap.add_argument('--port', type=int, default=23000)
a = ap.parse_args()
sim = RemoteAPIClient(port=a.port).require('sim')
robot = sim.getObject('/myRobot')
H = a.heading_deg
yaw = math.radians(H) - math.pi / 2
if sim.getSimulationState() == sim.simulation_stopped:
    sim.startSimulation()
    time.sleep(1.0)
sim.setObjectPosition(robot, sim.handle_world, [a.x, a.y, 0.08])
sim.setObjectOrientation(robot, sim.handle_world, [0.0, 0.0, yaw])
stop = threading.Event()
th = None
if a.mode == 'course':
    sim2 = RemoteAPIClient(port=a.port).require('sim')      # own connection: the ZMQ client is not thread-safe
    sim_w = sim2

    def writer():
        L, R = 0.2, 0.0975
        right = (a.v + L / 2 * a.w) / R
        left = (a.v - L / 2 * a.w) / R
        while not stop.is_set():
            sim_w.setFloatSignal(f'{robot}rightVel', right)
            sim_w.setFloatSignal(f'{robot}leftVel', left)
            time.sleep(0.025)
    th = threading.Thread(target=writer, daemon=True)
    th.start()


def wait_sim(t):
    while sim.getSimulationTime() < t:
        time.sleep(0.02)


def pose():
    p = sim.getObjectPosition(robot, sim.handle_world)
    o = sim.getObjectOrientation(robot, sim.handle_world)
    return p[0], p[1], o[2]


t0 = sim.getSimulationTime() + a.settle
wait_sim(t0)
pa, ta = pose(), sim.getSimulationTime()
wait_sim(ta + a.sim_seconds)
pb, tb = pose(), sim.getSimulationTime()
stop.set()
if th:
    th.join()
for _ in range(3):
    sim.setFloatSignal(f'{robot}rightVel', 0.0); sim.setFloatSignal(f'{robot}leftVel', 0.0)
    time.sleep(0.1)
dt = tb - ta
dist = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
fwd = (pb[0] - pa[0]) * math.cos(math.radians(H)) + (pb[1] - pa[1]) * math.sin(math.radians(H))
dyaw = math.atan2(math.sin(pb[2] - pa[2]), math.cos(pb[2] - pa[2]))
print(f'mode={a.mode} cmd v={a.v} w={a.w} window sim {dt:.2f} s | moved {dist:.3f} m (forward component {fwd:+.3f}) -> {dist / dt:.3f} m/s '
      f'(ratio to command {dist / dt / a.v if a.v else float("nan"):.2f}) | yaw change {math.degrees(dyaw):.1f} deg -> {dyaw / dt:.3f} rad/s '
      f'(ratio {dyaw / dt / a.w if a.w else float("nan"):.2f})')
