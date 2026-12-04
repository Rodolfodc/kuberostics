# demo-full.sh: run and watch the whole system by hand (local-only, Art. V)

`tools/sim_bench/demo-full.sh` starts the CoppeliaSim window (display ON), the real ROS stack in the Jazzy container (nav, SLAM mapping, frontier exploration, `cloud_sync`, policy strategy, `with_teleop:=false`), and works with the local k3d cloud. It reuses `demo-map.sh`, `map_stack.sh`, `mission_*.sh` and `cloud-demo-sim.sh`. Run it from a checkout of `main` (or this branch) in a worktree: the RViz (#136), teleop-off (#137) and tmux panel (#138) changes are on `main`.

| Step | Command | Who acts |
|---|---|---|
| bring everything up (about 3 min, 10 min the first time: container build) | `tools/sim_bench/demo-full.sh up` | script |
| the single start button | `tools/sim_bench/demo-full.sh start` | you (the same one command as in every earlier run) |
| watch | `status`, `panel`, `rviz`, `cloud` | you |
| optional real stuck on demand | `tools/sim_bench/demo-full.sh box` | environment event through the Remote API (a low box on the floor); the robot is not touched |
| cloud cycle on the stored events | `demo-full.sh train`, then `demo-full.sh approve` | Jobs started by the script; approval is the human step (API call with a recorded reason, or `APPROVE_MODE=manual` to click it) |
| stop | `demo-full.sh stop` | script, own processes only |

Autonomous: undock, pocket exit, exploration with SLAM, stuck detection and escape, spooling, battery dock, CHARGED, upload (PUBACK), ingestion, weights download (ETag, sha256), load only in CHARGED, resume after CHARGED, the policy-served escape. Not autonomous: the `start` button, the approval, starting the training and twin Jobs, the optional box.

Bench settings (not product behaviour): `sim_slowdown` 11; the IA368II battery follows simulation time and runs 3 times slower (`BATTERY_CLOCK_SCALE`); `BATTERY_DOCK_THRESHOLD` 0.5; `NAV_COLLISION_TIME` 0.4 (RegulatedPurePursuit look-ahead, stock 1.0, which blacklisted most frontiers in the earlier run); `sync_period_s` 20 s; display ON costs CPU and lowers the real-time factor (set `SIM_DISPLAY=off` to hide the window). `approved/` of the cluster may already hold weights from an earlier approval: with `WEIGHTS=real` (default) the robot loads them at the first CHARGED; `WEIGHTS=withheld` points `cloud_sync` at a key that does not exist.

Known limits (see `CLOUD_SIM_VALIDATION.md` and `MAPPING_SIM_VALIDATION.md`): a robot idle on the dock creeps and the next undock can fail (D-B, ros-dev); a laser-visible obstacle makes coverage fail instead of a stuck, so a stuck needs the low box or luck; exploration coverage of the reachable area was 52% to 66% in the runs made; the learned policy is below the scripted escape (008-R23) and no success rate is claimed.

## Battery clock check

The IA368II battery follows simulation time only if `ros2 param set /myrobot use_sim_time true` took effect. A single set can time out (run `rh2`: battery on wall time, `BATTERY_LOW_DOCK` at about 24 sim s, before the robot explored). `battery_clock_set.sh` now retries every second (cap 60 s) until `param get` reports `Boolean value is: True`, and otherwise ends `battery_clock.log` with a `FAIL:` line. `demo-full.sh up` waits up to 90 s for the True line and fails otherwise; `start` refuses to run without it; `mission_verdict.py` prints a WARNING when the last line is not True. Check by hand: `tail -1 $L/battery_clock.log` must read `Boolean value is: True`.

## Rehearsal of 2026-12-04 (run `full-1204-0049`, display ON, pre-#140 tree)

| Stage | Autonomous? | Result |
|---|---|---|
| `up` (cloud check, simulator window, scene, container rebuilt from this tree, stack, recorder) | script | PASS, about 3 min after the first build |
| `start`, undock, pocket exit, exploration with SLAM | yes | PASS, EXPLORING after about 520 s wall (real-time factor about 0.13 with the window on) |
| weights from `approved/` loaded at the boot in CHARGED | yes | PASS, `policy weights loaded: sha256 26aa226d38a3` |
| `box`: real stuck, escape served by the policy | yes (box = environment event) | PASS, `policy phase done: front clear (2.73 m) after 52 steps`, 5.3 s, box taken away, event spooled |
| low battery, dock | yes | FAILED in this run on a pre-#140 tree: `DOCK_FAILED error 903 FAILED_TO_STAGE` (see below); fixed by #140, not re-run yet; the supervisor stayed in `AUTODOCKING/NONE` |
| CHARGED, upload, training, approval | not reached in the rehearsal | proven separately in `cloud-demo-sim.sh auto` runs (`cloud3`) |

Findings: (1) the staging goal of the dock is stamped at the dock request, and `bt_navigator` rejects it ("Failed to transform a goal pose provided with frame_id 'my_robot_odom' to the global frame 'map'", "Lookup would require extrapolation into the past") when the planner retries about 20 s later at this real-time factor: a dock that worked in the display-off run (`map4`) fails with the window on. This run was on a tree before #140. #140 (012-R83: `max_retries` 0, `bt_navigator` `default_server_timeout` 1000 ms) addresses it. A rehearsal on `main` with the display on is pending and the result is not claimed here. Honest limit: with only 2 supervisor attempts, one failed dock may still end the episode. Workaround until then: `SIM_DISPLAY=off`, or raise `SLOWDOWN`. (2) The first start with the window on aborted the simulator once (`malloc(): invalid next size`, a CoppeliaSim crash seconds after `start`); a second start ran fine. `demo-full.sh up` again recovers.
