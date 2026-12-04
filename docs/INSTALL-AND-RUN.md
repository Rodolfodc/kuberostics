# Install and run: from a clean machine to a running robot

Docker first: building, testing and the ROS graph run in containers; only CoppeliaSim and the Docker daemon live on the host
(`CLAUDE.md`, "Environment setup"). Commands below were read from the scripts named next to them. "Verified" means the command
was actually run for this page; "unverified" means it was read from the script but not run here. Test counts come from
`docs/STATUS.md` (commit `14e05f7`, 2026-11-29), not from a new run.

Run every command from the repository root unless a row says otherwise. Presenter script: [`demo/DEMO.md`](demo/DEMO.md).

## 1. Prerequisites

| Need | Detail | Where it is tracked |
|---|---|---|
| OS | Ubuntu 24.04 or 26.04, regular user with `sudo` (the scripts refuse to run as root) | `scripts/setup_env.sh` |
| Disk | about 7 GB of base images (`IMAGES_ALL`), plus 5 GB for the detector image if you build it, plus 1.68 GB for the RL cloud image | `scripts/setup_env.sh`; size from `docker image ls vacuum-cloud-rl:local` |
| Docker | `docker.io`; the script adds you to the `docker` group, then you must log out and back in | `scripts/setup_env.sh` |
| CoppeliaSim 4.10.0 (Edu) | host install, default `~/Tools/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04` (override with `COPPELIA_DIR`) | `scripts/setup_env.sh` |
| House scene | `scene_house.ttt` next to the repository folder (`../scene_house.ttt`), outside git; copy it from the course material | `tools/sim.sh` (`SCENE_SRC` overrides) |
| Robot models | `myRobot.ttm`, `myRobotLaserFixed.ttm`: built locally, never committed (see section 5) | `models/README.md` |
| `kubectl`, `k3d`, `terraform` | installed to `/usr/local/bin` with checksum checks | `scripts/setup-tools.sh` |
| Firewall | ports 23000-23099 closed to non-loopback traffic (the Remote API can run code); lasts until reboot | `scripts/setup-tools.sh` |
| Python tools | `.venv` with the ZMQ client, pyzmq, cbor, numpy, pytest (`requirements.txt`) | `scripts/setup_env.sh` |
| Third-party ROS code | `src/deps/IA368II`, pinned in `deps.repos`, read-only (Art. II) | `deps.repos` |
| Host ROS 2 | optional; everything runs in Docker | |
| llama.cpp | optional, never required | |

## 2. One-shot setup

| Step | Command | Result | Status |
|---|---|---|---|
| Install everything | `scripts/setup_env.sh` | apt packages, Docker, 14 images, kubectl/k3d/terraform, firewall rule, CoppeliaSim, `.venv`, `src/deps` | unverified (idempotent; asks for `sudo`) |
| Same, without the 7 GB of images | `scripts/setup_env.sh --no-images` | | unverified |
| Same, without the 250 MB simulator download | `scripts/setup_env.sh --no-coppelia` | | unverified |
| Check only | `scripts/setup_env.sh --check` | ends with `Environment ready.` and exit 0 | verified on the author's machine: all items `[ok]`, firewall rule "not confirmed" (needs `sudo` to check) |
| Reopen the firewall rule after a reboot | `sudo scripts/setup-tools.sh` | | unverified |
| Third-party checkout only | `mkdir -p src/deps && vcs import src/deps < deps.repos` | `src/deps/IA368II` at the pinned commit | unverified (this is what `setup_env.sh` runs) |

Never edit `src/deps/`, `deps.repos` or `scene_house.ttt`.

## 3. Build and test (both distros)

The container works on a copy of the repository (mounted read-only); dependencies come from the `package.xml` files through
`rosdep`.

| Goal | Command | Notes |
|---|---|---|
| Both distros | `scripts/test-docker.sh` | Jazzy `osrf/ros:jazzy-desktop-full`, Lyrical `ros:lyrical-ros-base` |
| One distro | `scripts/test-docker.sh lyrical` (or `jazzy`) | ends with `Summary: N tests, 0 errors, 0 failures` |
| Starved CPU (shows flaky graph tests) | `scripts/test-docker.sh jazzy --cpus=1` | |
| Keep diagnostics | `TEST_OUT=/tmp/out scripts/test-docker.sh lyrical` | redacted `summary.txt`, logs, XML |
| Real `twist_mux` with our config | `tools/probes/mux_lock_probe.sh lyrical` | needs only Docker |
| Regenerate diagrams | `scripts/render-diagrams.sh` | `docs/diagrams/*.mmd` to `docs/diagrams/render/` |
| Cloud files, offline | `scripts/check-cloud.sh` | Terraform fmt/validate, manifests |

Last recorded result (`docs/STATUS.md`): Jazzy 1714 tests, 0 errors, 1 failure (`vacuum_coverage` readiness-wait flake, passed on re-run), 12 skipped; Lyrical 1714 tests, 0 errors,
0 failures, 12 skipped (tree `d548519`, 2026-12-03). All unit and in-container graph tests: not simulator-validated. The IA368II half of the graph tests skips
on Lyrical (Q-04).

Images `docker/jazzy` and `docker/lyrical` are the test images; `docker/detector` (5 GB) is built by hand:
`scripts/build-detector-local.sh --distro jazzy` (never on GitHub Actions).

## 4. Start the simulator

CoppeliaSim runs on the host and is reached only over ZeroMQ on port 23000 (D-14). Always use the wrapper: it copies the scene
to `.sim/scene-<port>.ttt`, tracks its own PID and kills only that PID.

| Goal | Command | Notes |
|---|---|---|
| Start with the window | `SIM_HEADLESS=0 tools/sim.sh start` | needed for the full robot: `-h` crashes on the Kinect render |
| Start headless | `tools/sim.sh start` | fine for the House alone or a robot without Kinect; not for the full robot |
| Status | `tools/sim.sh status` | verified: prints `not running on port 23000` when stopped |
| Stop | `tools/sim.sh stop` | stops the wrapper process and its children |
| Another port | `tools/sim.sh start 23001` | |
| Load the robot, make walls solid, start the simulation | `.venv/bin/python tools/sim_bench/bridge_live_setup.py` | idempotent; see below |

What `bridge_live_setup.py` does: loads `.sim/myRobotLaserFixed.ttm` at the living-room pose, turns the display off, sets
real-time mode, starts the simulation, and calls `ensure_solid_walls` (`tools/sim_bench/solid_walls.py`).

**House scene fix.** In `scene_house.ttt` the walls are static and not respondable, so the robot drives through them.
`solid_walls.py` makes `/house/walls` respondable at run time in the working copy only; the original file is untouched.
Pass `--no-solid-walls` to get the old behaviour. Doors, furniture and the roof stay non-solid.

**Display off, black screen.** The setup script disables rendering (`display_enabled` false) to save CPU, so the window is black
or frozen. That is expected; the simulation is running. Do not "fix" it by toggling the display during a run.

**Never call `stopSimulation` (or stop, remove and reload the model) on a running scene.** It hangs the Remote API. If it
happens, or if you want a clean scene: `tools/sim.sh stop`, then `SIM_HEADLESS=0 tools/sim.sh start`, then run
`bridge_live_setup.py` again. `--reload` exists but is only safe on a stopped scene.

Speed: with the laser model the simulator runs at about 0.17x to 0.19x real time (1.5 to 1.9 steps/s); this is why the launches
take `sim_slowdown` (`docs/STATUS.md`, "Known limits").

## 5. Robot models (local, not versioned)

`models/` holds no `.ttm` in git. On the author's machine they are in `.sim/` (`myRobot.ttm`, `myRobotLaserFixed.ttm`, ignored by
git). To rebuild (unverified here, from `models/README.md`):

| Step | Command |
|---|---|
| 1. Export `/myRobot` from the 2025S2 scene | `python3 tools/sim_bench/bench.py --model-src <IA368II>/IA368_ws/src/ia368_pkg/yolo_detector/pega_banana.ttt` (or set `SIM_MODEL_SRC`) writes `.sim/myRobot.ttm` |
| 2. Fresh simulator | `SIM_HEADLESS=0 tools/sim.sh start` (a fresh one per build: reloading hangs it) |
| 3. Add the laser and the three fixes | `python3 tools/sim_bench/build_robot_model.py --robot models/myRobot.ttm --laser-from-scene <slam_toolbox>/.../p3_slam_toolbox.ttt` |
| 4. Stop | `tools/sim.sh stop`; the output is `.sim/myRobotLaserFixed.ttm` |

If `.sim/myRobotLaserFixed.ttm` is missing, `bridge_live_setup.py` fails (it loads that path by default; `--model PATH` changes it).

## 6. Start the robot stack (ROS container)

One distro per run, no mixed graphs (Art. X). Live simulator runs are recorded on Jazzy only. Use a private domain and keep
discovery on the host:

| Variable | Value | Why |
|---|---|---|
| `ROS_DOMAIN_ID` | `232` (the demo) or any 0 to 232 | Fast DDS refuses domains above 232; pick one nobody else on the machine uses |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `LOCALHOST` | keeps the graph on the host |
| network | `--network host --ipc host` | CoppeliaSim and the bridges talk over host ports |

Build container (as in the demo helper, unverified here; the script is `demo/demo.sh setup`, outside the repo):

```bash
docker run -d --name vacdemo-jazzy --network host --ipc host --cpus=4 \
  -e ROS_DOMAIN_ID=232 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD":/repo:ro --entrypoint sleep osrf/ros:jazzy-desktop-full infinity
docker exec vacdemo-jazzy bash -c 'mkdir -p /ws && cp -r /repo/src /ws/ && cd /ws \
  && rosdep init; rosdep update --rosdistro jazzy \
  && rosdep install --from-paths src --ignore-src -r -y \
  && apt-get install -y python3-pip && pip install --break-system-packages coppeliasim-zmqremoteapi-client \
  && source /opt/ros/jazzy/setup.bash \
  && colcon build --packages-up-to vacuum_bringup vacuum_sim_bridge --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'
```

Launch recipes (run inside the container after `source /ws/install/setup.bash`; arguments are from `skeleton.launch.py`):

| Goal | Command | Needs | Status |
|---|---|---|---|
| Stubs only, no simulator, no IA368II | `ros2 launch vacuum_bringup skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false` | nothing | the command of `docs/STATUS.md`; the same chain is covered by the launch tests |
| Real coverage, stuck and escape, Nav2 under the sequencer, static map TF, our wheel bridge, slow simulator | `ros2 launch vacuum_bringup skeleton.launch.py nav:=true map_tf:=true real_nodes:=true with_sequencer:=true with_teleop:=false with_ia368ii:=false wheel_bridge:=vacuum sim_slowdown:=6.0` | simulator, scan and odometry bridges, `map_server` | same flags as `tools/sim_bench/full_live_launch_all.sh`; not re-run for this page |
| Our bridges (scan, vision, wheels, odometry, charging-base beacon) | `ros2 launch vacuum_sim_bridge sim_bridges.launch.py` | simulator running with the robot | do not start these together with the stock IA368II bridges: same node names |
| Dock strategy | add `dock_strategy:=opennav` (default when empty), `stub` or `ia368ii`; `beacon:=sim` (default) or `ia368ii`; `start_docked` | `nav:=true with_sequencer:=true` for `opennav`; robot on the dock | recorded run: `tools/sim_bench/dock_run_stack.sh` (see `DOCKING_SIM_VALIDATION.md`) |
| Escape strategy | `real_nodes:=true strategy:=scripted` (default) or `strategy:=policy policy_path:=<file>` | `policy` reads the file only in mode CHARGED; the learned policy is below the scripted one | unverified in the simulator |
| Cloud sync node | `cloud:=true cloud_params_file:=<yaml>` | the local cluster | not run end to end |
| Watch the robot in RViz2 | `xhost +local:` then `scripts/rviz.sh -d <ROS_DOMAIN_ID>` on the host (or add `rviz:=true` to the launch); details in `src/vacuum_bringup/README.md` | a running stack on the same domain, an X server | config parsing tested; not checked on a screen |
| Robot profile | `robot:=myrobot` (default) or `p3dx` | | |
| Detection chain alone | `ros2 launch vacuum_detection detection.launch.py offload:=false backend:=null` | | the command of `docs/STATUS.md`; `backend:=null` needs no YOLO weights |

`sim_slowdown` must be at least 1.0 through the skeleton and should be about 1 / real-time factor; give the same value to
every launch that takes it.

**Mapping and SLAM.** `mapping:=true` and `mapping.launch.py` are **not on `main`**: they are in PR #95 (`feat/slam`, open). On
`main`, `map_source:=slam` is a placeholder that fails at startup and the map frame is an identity transform (`map_tf:=true`).
After PR #95 merges, the validated form is `skeleton.launch.py ... mapping:=true sim_slowdown:=5 maps_dir:=<dir>` (from
`tools/sim_bench/SLAM_SIM_VALIDATION.md`, which lives on `chore/sim-slam-validation`, PR #103, also open).

**Tests that need the simulator** are skipped unless `VACUUM_SIM_LIVE=1`; the live contract tests run with
`VACUUM_CONTRACT_LIVE=1` against a graph you started.

## 7. Start the cloud (local k3d only)

Never a remote cluster. Two wrappers pin the kubeconfig (`.k3s/kubeconfig`) and the directory (`infra/`).

| Step | Command | Notes |
|---|---|---|
| Create the cluster `kuberostics` | `tools/k3s.sh up` | k3d must exist; asks for confirmation in agent sessions |
| Delete it | `tools/k3s.sh down` | on `main` this is `k3d cluster delete`: it destroys the cluster and its data, it does not just stop it. `tools/k3s.sh stop` and `start` (PR #114, merged) only stop and restart it |
| Any kubectl | `tools/k3s.sh -n vacuum-cloud get pods` | |
| Offline Terraform checks | `tools/tf.sh init -backend=false && tools/tf.sh validate` | no cluster needed |
| Plan, apply | `tools/tf.sh plan -var ros_distro=jazzy`, `tools/tf.sh apply -var ros_distro=jazzy` | `apply` and `destroy` need the user's confirmation; never unattended |
| Load a local image into the node | `k3d image import -c kuberostics <image>` | the Pods use `imagePullPolicy: Never` |
| If the import fails (seen with `eclipse-mosquitto:2.0.20`) | `docker exec k3d-kuberostics-server-0 crictl pull docker.io/library/eclipse-mosquitto:2.0.20` | |
| Detector image (5 GB, local) | `scripts/build-detector-local.sh --distro jazzy` | then import it |
| Detector Pod | `scripts/render-detector-local.sh --model yolo11x.pt` then `tools/k3s.sh apply -f tools/chaos/local-logs/detector-local.json` | weights are never in git or in the image: `--weights-url` or a PVC; yolo11x on CPU takes about 1.0 to 1.4 s per frame |
| Cloud cycle (MQTT, MinIO, DynamoDB Local, ingestion, trap generator, approval) | `-var enable_cloud_sync=true` plus the Secrets and images in `infra/README.md` ("Cloud cycle storage", "Approval dashboard") | secrets are created out of band, never in git |
| Approval page | `tools/k3s.sh -n vacuum-cloud port-forward deployment/approval 8080:8080`, then `http://127.0.0.1:8080` | basic auth |

The scripted end-to-end driver is `demo/demo-k8s.sh` with the cheat sheet `demo/DEMO-K8S.md`. Both live in the folder above the
repository (`<project folder>/demo/`, outside git); they are written by another author and not described here. `demo-k8s.sh` uses `tools/k3s.sh start` (PR #114) and the broker PVC (PR #115, for `offline`), both merged into `main`; set its `DEMO_REPO` to the main checkout. Its `down` takes 21 s and `tools/k3s.sh down` deletes the cluster. Checks
without a cluster (`check-cloud-live.sh` needs Docker and builds two images): `scripts/check-cloud.sh`, `scripts/test-cloud-services.sh`, `scripts/check-cloud-live.sh`.

## 8. Run RL training (Docker, nothing on the host)

| Goal | Command | Notes |
|---|---|---|
| Tests | `rl/run.sh python -m pytest` | about a minute |
| One training run | `rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml` | foreground; the image `escape-rl:<hash>` is built on first use |
| In the background | `RL_DETACH=1 RL_NAME=ppo_s1 rl/run.sh python scripts/train.py --config configs/ppo_v1.yaml`, then `docker logs -f ppo_s1` | |
| Evaluate with a window | `RL_GUI=1 rl/run.sh python scripts/evaluate.py --watch <run id>` | needs `DISPLAY` |
| Limits | `RL_CPUS` (default 4), `RL_MEMORY` (default 4g) | |

Runs are written to `rl/runs/` (gitignored). Training is in a 2D environment, not in CoppeliaSim (D-29). The explanation and the
live edits for the presenter are in `docs/demo/rl-explained.md` and `docs/demo/rl-live-edits.md` (branch `docs/rl-demo-guide`,
another author; links resolve once that branch merges). Command lines above are from `rl/README.md` and `rl/run.sh`: unverified here.

## 9. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `docker: permission denied` right after setup | the group change needs a new login | log out and in, or `newgrp docker` |
| `tools/sim.sh start` says `port 23000 is in use by another process; refusing` | another CoppeliaSim, or a leftover | `tools/sim.sh status`; stop yours with `tools/sim.sh stop`; find the other with `ss -ltn 'sport = :23000'` and close it yourself (the wrapper never kills foreign processes) |
| `scene not found: .../scene_house.ttt` | the House scene is not next to the repository folder | copy it there or set `SCENE_SRC=<path>` |
| `coppeliaSim.sh not found` | simulator not installed or elsewhere | `scripts/setup_env.sh`, or `COPPELIA_DIR=<dir>` |
| Simulator crashes starting with the full robot, headless | `-h` crashes on the Kinect render | `SIM_HEADLESS=0 tools/sim.sh start` |
| Simulator window is black or frozen | the setup script turns the display off on purpose | expected; check with `tools/sim.sh status` and the topics |
| Scripts hang after `stopSimulation`, or after reloading the model | the Remote API hangs on a running scene | `tools/sim.sh stop`, `SIM_HEADLESS=0 tools/sim.sh start`, `bridge_live_setup.py` |
| Robot drives through the walls | the scene walls are not respondable | `bridge_live_setup.py` without `--no-solid-walls` (also after `dock_run_sim.py load-robot`) |
| `bridge_live_setup.py` cannot load the model | `.sim/myRobotLaserFixed.ttm` missing | section 5 |
| No `/scan` or odometry, robot does not move | the skeleton does not start the scan, vision or odometry bridges; `with_wheel_bridge:=false` removes the wheel bridge | start `sim_bridges.launch.py`, or `wheel_bridge:=vacuum` |
| Two nodes with the same name, odd behaviour | stock IA368II bridges and `sim_bridges.launch.py` started together; two beacon nodes | run only one set; give `beacon:=ia368ii` to one of the two launches if both run |
| Nav2 goals abort, "timeout" everywhere | simulator far below real time and wall-clock timeouts | `sim_slowdown:=<about 1/rtf>` on every launch (6.0 to 11 in the recorded runs) |
| Launch fails with a `sim_slowdown` error | the skeleton rejects a factor below 1 | use 1.0 or more |
| Robot docks or goes to AUTODOCKING after about 75 s of wall time | IA368II battery model drains per wall second | `with_ia368ii:=false` and publish the mode yourself (`demo/demo.sh cleaning`) |
| `map_source:=slam` fails at startup | placeholder on `main` | wait for PR #95, or use the static map |
| `Fast DDS` complains about the domain | `ROS_DOMAIN_ID` above 232 | use 0 to 232 |
| ROS nodes of two projects see each other | same domain, discovery not limited | private `ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| `rosidl` or build errors on the host | `~/.local/bin/python3.x` shadows the system Python | build in Docker, or pass `-DPython3_EXECUTABLE=/usr/bin/python3` |
| colcon reports 0 tests on Lyrical | `setup.py` lacks `tests_require` and `extras_require={'test': ['pytest']}` | add both |
| Nothing moves, `/myRobot/cmd_vel` silent | stop lock on (ESCAPE_FAILED), or no input of `twist_mux` publishing | `ros2 service call /myRobot/supervisor/reset std_srvs/srv/Trigger`; check `docs/stop-guard.md` |
| `k3d image import` errors | seen with `eclipse-mosquitto:2.0.20` | the `crictl pull` line in section 7 |
| Pods in `ErrImageNeverPull` | image not in the node and `imagePullPolicy: Never` | build, then `k3d image import -c kuberostics <image>` |
| `tools/k3s.sh down` deleted my data | on `main` it deletes the cluster | do not use it between runs; use `tools/k3s.sh stop` and `start` |
| Detector Pod restarts | the YOLO weights are missing or the file name is wrong | `configure` fails and ends the Pod; see `infra/README.md`, "Weights and secrets" |
| Detector image build is slow or fails in CI | about 5 GB with CPU torch | build locally only (`scripts/build-detector-local.sh`) |
| MinIO image not found | `minio/minio` left Docker Hub | the frozen `bitnamilegacy` builds in `scripts/setup_env.sh`; no security updates |
| IA368II nodes do not run on Lyrical | `my_robot_pkg` incompatibility (Q-04) | Lyrical runs use `with_ia368ii:=false`; simulator runs are Jazzy only |
| `twist_mux` or Nav2 publish stamped velocity on Lyrical | different default | `use_stamped: false` and `enable_stamped_cmd_vel: false` (D-13); already set in the shipped configs |
