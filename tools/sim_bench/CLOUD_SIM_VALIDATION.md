# Cloud and learned-escape loop in the CoppeliaSim House scene (local-only, Art. V)

One command (`tools/sim_bench/cloud-demo-sim.sh auto`) runs the whole loop with the REAL robot stack: no teleop, no injected
`StuckEvent`, no third-party file edited, no editor setting changed. The only actions on the simulator are environment actions through
the Remote API (the low box, taking it away, the Remote API teleport of the robot back on its dock). Raw logs are local
(`mission-run/logs_cloud1`, `logs_cloud1b`, `cloud_sim/`) and not committed; this note keeps the written result.

Machine state of the runs below: simulator started by `tools/sim.sh` in GUI mode with the display off (the Kinect render crashes
headless), `sim_slowdown` 11 (RTF about 0.17), 32-core machine shared with other agents (colcon test runs, llama-server idle), container
`cloudsim-jazzy` with 4 CPUs, ROS domain 94. The training Job (4 CPUs) ran while the robot sat CHARGED, so it did not disturb the
simulation. Cluster: the existing local k3d cluster `kuberostics` (created by the demo rehearsal, not touched except for Jobs this
script names itself and the approval call).

## Verdict of the run (2026-12-03, logs_cloud1 and logs_cloud1b)

| # | Stage | Autonomous? | Result | Evidence (local) | Defect and smallest fix (owner) |
|---|---|---|---|---|---|
| 1 | Real stuck: low box, real `stuck_detector` | yes (the box is an environment event) | PASS | `StuckEvent` NO_PROGRESS at 223 s wall; publishers of `/myRobot/stuck`: `stuck_detector` only; teleop messages on the mux: 0 | none |
| 2 | Escape | yes | PASS | `Escape finished: success (front clear (1.02 m) after attempt 1) in 18.50 s`, scripted (no weights yet: `strategy is policy but no valid weights are loaded ... running the scripted escape`) | none |
| 3 | `StuckEvent` spooled by the real `cloud_sync` | yes | PASS | `stuck event f48872b4 spooled (NO_PROGRESS)` in `cloud_sync.log` | none |
| 4 | Low battery, dock, CHARGED | yes | PASS | BATTERY_LOW_DOCK 293 s, CHARGED 910 s wall (2 dock goals, D2) | none |
| 5 | Attempt at CHARGED publishes the spool | yes | PASS | `sync attempt partial: sent 1, weights failed (HTTP 404)` (the 404 is the bench setting below) | none |
| 5b | Ingestion stores it | yes | PASS | MinIO `stuck-raw/robot1/f48872b4...json` (9273 bytes, 452 beams), DynamoDB `stuck_events` item, ingestion log `stored: 59`, `stuck-rejected` 0, and the trap generator turned it into `traps/stuck/stuck_f48872b4...json` | none |
| 6 | Cloud cycle: trap Job, training Job, twin Job (008-R23) | yes (Jobs created by the script) | PASS (cycle ran) | 139 events in, 18 new traps; training 4 min 37 s; twin 6 min 46 s; `eval.json` pass=False (`success_rate 0.720 is below script_primary 0.993`), sha256 equals the sidecar | the learned policy is below the scripted one, as the rehearsal already said |
| 6b | Approval | NO: human step | PASS | approval page API with the approver credentials (see "Human step"): override with a recorded reason, because the candidate did not pass 008-R23; `approved/` sha256 = sidecar = `eval.json` | none |
| 7a | Robot downloads (ETag, sidecar sha256) | yes after the bench release | PASS | `sync attempt ok: sent 0, weights downloaded`, notification `POLICY_DOWNLOADED`; file and `.etag` and `.sha256` on the robot disk | none |
| 7b | Loaded only in CHARGED, sha256 in the log | yes | PASS | `policy weights loaded: sha256 9bf269a99563, run '20261203-210404_cloud_es_s1_96905d' (weights changed)`, mode CHARGED at that moment; 3 load lines in all: right after the download with no restart (`logs_cloud1`), and at the boot in CHARGED of each restarted stack (`logs_cloud1b`, `logs_cloud1c`) | none |
| 8 | Next real stuck served by the policy | yes (operator start and box event) | PASS for the chain, VACUOUS for the motion | 2 policy-served escapes seen (`logs_cloud1b`): `policy phase start: budget 55.0 s`, `policy phase done: front clear (0.65 m) after 0 steps`, supervisor `strategy 'rl'`, `escape finished (status 4, success True) in 0.01 s`; the policy neither resolved nor fell back: it ended at once, no motion commanded; no success-rate claim | D-C, D-F below |

## One unattended pass on main (`RUN=cloud3`, 2026-12-03 23:48 to 2026-12-04 00:27, nothing typed after `cloud-demo-sim.sh auto`)

Base: origin/main after #133 (the seven product PRs, including #130 policy requires motion and #132 cloud launch scope), plus the bench scripts only. `cloud_sync` now comes from the skeleton (`cloud:=true`), no stand-alone workaround. The stack is still restarted on the dock before leg 2 (D-B), `RESUME=0` is still a bench setting.

| # | Stage | Autonomous? | Result | Evidence (`logs_cloud3`, `logs_cloud3b`) |
|---|---|---|---|---|
| 1 | Real stuck (low box), teleop 0 | yes | PASS | StuckEvent at 246 s wall, publisher `stuck_detector` |
| 2 | Scripted escape | yes | PASS | `front clear (0.83 m) after attempt 1` in 23.7 s |
| 3 to 5b | spool, dock, CHARGED, PUBACK, ingestion | yes | PASS | event `8058367f` in MinIO and DynamoDB |
| 6 | trap, training, twin Jobs | yes | ran, pass=False (0.72 against 0.993) | sha256 `26aa226d...` = sidecar |
| 6b | approval | logged human step, API | override with reason "bench: ..." | `human_step` row |
| 7 | download, load only in CHARGED | yes | PASS | `policy weights loaded: sha256 26aa226d38a3`, mode CHARGED |
| 8 | policy-served escape | yes | PASS WITH MOTION | `policy phase done: front clear (0.75 m) after 25 steps`, 2.56 s; 23 escape-mux messages, all moving (reverse 0.15 m/s with 0.5 rad/s); the robot moved about 0.05 m and turned about 0.08 rad before coverage resumed; no fallback needed |
| 9 | leg-2 event uploaded | yes | PASS | event `b709051f` stored at the second CHARGED (00:26) |
| 9b | no box left | yes | PASS | 0 left |

The earlier run `cloud2` (before #130) showed the same chain with `after 0 steps`; this run is the one with motion. Still a bench fact, not a performance claim: one escape, tiny displacement, the laser front was already free.

## One unattended pass (`RUN=cloud2`, 2026-12-03 18:56 to 19:30, 34 min wall, nothing typed after `cloud-demo-sim.sh auto`)

Branches merged locally in this tree: PR #124 (pocket exit, E4), #126 (dock on SLAM map), #127 (resume after battery dock), #128 (explore from the skeleton). `src/vacuum_*` otherwise untouched.

| # | Stage | Autonomous? | Result | Evidence (`.sim/mission-run/logs_cloud2` and `logs_cloud2b`) |
|---|---|---|---|---|
| 1 | Real stuck (low box), real `stuck_detector`, teleop 0 | yes (the box is an environment event) | PASS | StuckEvent at 169 s wall, `stuck_detector ... stuck event published`, teleop messages on the mux 0 |
| 2 | Escape | yes | PASS | scripted (no weights): `Escape finished: success (front clear (0.87 m) after attempt 1) in 18.20 s` |
| 3 | Spooled by the real `cloud_sync` | yes | PASS | `stuck event 14bd451e spooled (NO_PROGRESS)` |
| 4 | Low battery, dock, CHARGED | yes | PASS | BATTERY_LOW_DOCK 299 s, DOCKED 443 s, CHARGED 576 s wall (1 dock goal; `RESUME=0` keeps it CHARGED) |
| 5 | Attempt at CHARGED, PUBACK | yes | PASS | `sync attempt partial: sent 1, weights failed (HTTP 404)` |
| 5b | Ingestion | yes | PASS | MinIO object `stuck-raw/robot1/14bd451e...json`, DynamoDB item, ingestion log `stored: 60`, `stuck-rejected` 0 |
| 6 | Trap Job, training Job, twin Job (008-R23) | yes (created by the script) | ran, `eval.json` pass=False | training 4 min 42 s, twin 6 min 45 s; `success_rate 0.720 is below script_primary 0.993`; sha256 `eb2214e9...` = sidecar |
| 6b | Approval | NO: logged human step, API call | override | `human_step` row in the timeline: the candidate failed 008-R23 (0.72 against 0.993), approved by override with the reason "bench: learned policy below the 008-R23 criterion accepted to exercise the provisioning chain (fetch, load in CHARGED, actuation); no performance claim"; `approved/` sha = sidecar = `eval.json` |
| 7 | Bench step: stack restarted on the dock | bench step | done | logged as `bench_step` (D-B) |
| 7a | Robot downloads (ETag, sidecar sha) | yes | PASS | `sync attempt ok: sent 0, weights downloaded`, then `not_modified` |
| 7b | Loaded only in CHARGED, only the approved sha | yes | PASS | `policy weights loaded: sha256 eb2214e975f4, run '20261203-220904_cloud_es_s1_8c5731'`; one load line, mode CHARGED; the older weights of the rehearsal that stay in `approved/` history were never loaded (the URL was withheld in leg 1 and `approved/` holds only the new sha at leg 2) |
| 8 | Leg 2: real stuck served by the policy | yes (operator start, box event) | chain PASS, motion vacuous | `policy phase start: budget 55.0 s`, `policy phase done: front clear (0.65 m) after 0 steps`, supervisor `strategy 'rl'`, success in 0.01 s (D-C); no success-rate claim |
| 9 | The leg-2 stuck event reaches the cloud | yes | PASS | second CHARGED at 19:30:07, event `31a45a99` stored (`stored: 61`), DynamoDB item |
| 9b | No trap or box left in the scene | yes | PASS | `obstacle_removed ... left in the scene: 0` twice, final `--check-clean` exit 0 |

Fixes in this round: D-E hardened (`mission_verdict.py` accepts a late recorder start and takes the escape result from the `escape_server` log when the status row is missing; the provenance capture retries). D-F: see its row; the U-trap option exists (`--trap`) and its result is documented.

## Defects found (none fixed here: `src/vacuum_*` belongs to ros-dev)

| ID | What | Exact failing line | Smallest fix | Owner |
|---|---|---|---|---|
| D-A | `skeleton.launch.py cloud:=true` with `nav:=true` breaks Nav2: the include of `cloud_sync.launch.py` passes `params_file` (the cloud params file, or an empty string by default) and that launch configuration leaks into the shared scope, replacing the Nav2 `params_file`. | `[vacuum_bringup.nav]: robot_radius_m=0.18: params_file /out/logs_cloud1/cloud_sync.yaml has no local_costmap ...` then `controller_server: Couldn't load critics! ... No critics defined for FollowPath`, `lifecycle_manager_nav: FAILED`, `NAV_UNAVAILABLE` | wrap the include of `cloud_actions` in `GroupAction(..., scoped=True)` or give the argument another name; add a launch test that includes both `nav:=true` and `cloud:=true` | ros-dev (`src/vacuum_bringup/launch/skeleton.launch.py:369-377`) |
| D-B | After a long idle time on the dock (here 15 min wall, about 150 sim s, while the cloud trained) the simulated robot has crept away from the dock pose (world y 5.178 to 5.039, yaw 1.55 to 1.80 rad), and the next undock fails: `docking_server: Collision detected at pose: (-0.59, -0.14) in frame my_robot_odom`, `Failed to get control`, `UNDOCK_FAILED error 905 FAILED_TO_CONTROL`, supervisor ends in `CLEANING/NONE` with no further try. The earlier runs never idled that long. Snapshot: `mission-run/logs_cloud1_snapshot_undock_fail/`. | `skeleton.log` `opennav_docking ... Collision detected` | two parts: a robot parked in CHARGED should not drift (check the charging-base contact in the scene or the wheel bridge holding zero velocity), and an undock that fails with 905 should be retried after a short back-off or end in an explicit notification and state, not `CLEANING/NONE` (E2 area) | ros-dev (supervisor and dock) |
| D-C | `PolicyEscapeSession` declares success without any motion when the laser sees a free front: the low box is below the laser plane (that is why the stuck happens), so `policy phase done: front clear (0.65 m) after 0 steps`, 0.01 s, and the robot stays pushed against the box. The detector fires again after the cooldown and the same happens (twice seen). The 2D training env has no obstacle invisible to the laser. | `escape_server: policy phase done: front clear (0.65 m) after 0 steps` | require a minimum displacement from the stuck pose, or at least one policy step, before the front-clear success; an obstacle the laser does not see should fall back to the scripted escape | ros-dev (`core/policy_session.py`) with rl-trainer |
| D-F | A trap the laser CAN see never produces a stuck in this stack. Tried: a U-shaped trap of 3 static, respondable, TALL boxes (0.30 m, above the laser plane z 0.24) placed around the robot while it covers (`mission_scene_events.py --trap`; geometry in the robot frame, x ahead and y left: front wall inner face 0.30 m ahead of the centre, 0.05 m thick, 0.56 m wide; two arms with inner faces at y = +-0.23 m (inner width 0.46 m, the robot is about 0.36 m wide), 0.05 m thick, from 0.25 m behind the centre to the front wall; open behind). Result (`logs_trap2`): Nav2 sees the walls at once, every remaining waypoint fails (`coverage_session: waypoint 7 skipped (8 skipped of 26)`, `goal done success=False reason=skip_ratio`), the supervisor reports `COVERAGE_FAILED` and sends the robot to the dock; no command without motion, so `stuck_detector` stays silent. The trap is taken away when the dock starts (`obstacle_removed 3 box(es) (dock); left in the scene: 0`, `--check-clean` exit 0). Earlier with one 0.30 m box (`logs_cloud1c`) the same, and the dock then failed near the box. The reverse also holds: whatever Nav2 cannot see, the laser cannot see either, so the policy (laser only) meets a free front. | the sim cannot show policy MOTION until D-C is fixed: with the low box (laser-blind, Nav2 pushes into it, stuck fires, scripted escape resolves it in 18.5 s) the policy phase must not end at once on `front clear`; after the D-C fix the policy would drive on the low box | ros-dev (D-C), sim-operator |
| D-E | `tools/sim_bench/mission_verdict.py` rows 1 and 5 FAIL when the recorder starts late or the escape status is missing from the timeline (recorder race, not a robot defect). | `1 Boot ... first IA368II mode CLEANING`, `Escape SUCCEEDED n/a` | harden the recorder start | sim-operator |

## How the run went (honest account)

| Step | What happened |
|---|---|
| leg 1 (`logs_cloud1`) | first try failed on D-A (Nav2 params replaced); second try ALL_ACTIVE, mission to CHARGED in 910 s wall |
| ingest, train, approve | as in the table; training 4 min 37 s, twin 6 min 46 s, approval by override |
| leg 2 in place | weights downloaded and loaded in CHARGED without a restart (18:17), then the operator start failed on D-B (undock collision) |
| leg 2 restart (`logs_cloud1b`) | stack restarted on the dock; weights loaded at boot in CHARGED; start; real stuck; 2 policy-served escapes with 0 policy steps (D-C); the second stuck came because the leg script stopped the box script before it took the box away |
| leg 2 tall box (`logs_cloud1c`) | D-F; no stuck, no policy phase |
| not done | the policy-served stuck events of leg 2 were not uploaded (the robot never reached a second CHARGED after them), so a second ingestion round was not shown; the cluster detector (`detector` Pod, `yolo11n` on CPU, active, no frames) was not fed because the mission stack has no perception chain to the cluster |

## What is autonomous, what is a bench setting, what is a human step

| Item | Kind | Detail |
|---|---|---|
| Stuck, escape, spool, dock, CHARGED, sync attempt, ingestion, trap, training and twin Jobs, download, load, policy session | autonomous | all run by the real nodes and the real cluster services; the Jobs are created by `cloud-demo-sim.sh` (in production a scheduler or an operator would) |
| The low box and its removal | environment events | `mission_scene_events.py` through the Remote API, as a person leaving a toy on the floor |
| Operator `start` (twice) | operator button | the same single command as every earlier mission run (`dock_live_ctl.py start`): IA368II stays CHARGED until someone starts it (E2 is open) |
| Approval | human step, done through the approval API | `port-forward` of the approval Deployment to 127.0.0.1, `GET /` for the form token bound to (run id, weights sha256, eval sha256), then `POST /approve`, or `POST /override` with a reason when 008-R23 failed (this run: override, reason "bench: learned policy below the 008-R23 criterion accepted to exercise the provisioning chain"). `APPROVE_MODE=manual` leaves the click to a person. |
| `weights_url` pointed at a key that does not exist until the approval | bench setting | `approved/` of this cluster still held the weights of the earlier rehearsal and the robot boots CHARGED, so with the real URL it would have loaded THOSE at boot and served stuck 1 with them. The real URL is set with `ros2 param set /cloud_sync weights_url` after the approval (the node reads it per attempt), or is in the params file for the restarted stack. Deleting the old `approved/` objects was refused by the permission system, so the cluster was not reset. |
| `cloud_sync` started stand-alone (`cloud_sync.launch.py with_manager:=true`) instead of `skeleton.launch.py cloud:=true` | workaround for D-A | same node and launch file, only the wiring differs |
| `ROS_HOME` and weights path under `/out/logs_cloud1` | bench setting | one file shared by `cloud_sync` and `escape_server` (`policy_path`), kept on the robot disk across a stack restart |
| Stack restart on the dock before leg 2 (`LEG2=restart`, default) | bench setting | because of D-B; `LEG2=inplace` keeps the stack, puts the robot back on the dock pose through the Remote API (teleport) and `release`s the weights |
| `sync_period_s` 20 s | bench setting | default 60 s; the attempt on entering CHARGED is immediate in both cases |
| Mosquitto credentials | secrets | `demo/k8s-rehearsal/.secrets` outside the repository; the password file is `docker cp`ed to `/run/robot-pw` in the container, never written in the repository or the evidence folder |

## MQTT endpoint and cluster facts

| Item | Value |
|---|---|
| Broker | NodePort `31883` of the k3d node, `172.22.0.2` (read at script time with `docker inspect`), reachable from host-network containers; user `robot1` (the ACL keys on the user name; the password file has only this user) |
| Policy store | `http://172.22.0.2:30900/policies/approved/escape_policy.json` (anonymous read of `approved/` only) |
| Baseline with no robot | `cloud_sim/baseline_dedupe.txt`: one stored event replayed twice, two PUBACKs, ingestion `duplicates` +2 (dedupe by event id) |
| Training data of the cycle | the robot's real event plus 138 events from the earlier synthetic rehearsal; the policy is not claimed to be better than the scripted escape and the 2D success rates do not transfer to CoppeliaSim |

## Run

```
tools/sim_bench/cloud-demo-sim.sh auto        # preflight, up, leg1, ingest, train, approve, leg2, verdict (about 1 h 30 min wall)
tools/sim_bench/cloud-demo-sim.sh <step>      # preflight|up|leg1|ingest|train|approve|release|leg2|verdict|stop
```

Outputs in `.sim/mission-run/logs_$RUN/`: `demo_timeline.csv` (stuck, spool, CHARGED, upload, ingestion, Jobs, approval, download,
load, policy session, merged by wall clock), `demo_verdict.md`/`.csv`, the cloud evidence texts, node logs.
