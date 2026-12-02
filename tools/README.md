# tools/: wrappers, probes, chaos and simulator helpers

Dangerous tools go through the wrappers (CLAUDE.md). Nothing here was run while writing this file (not verified here).

| Path | Purpose |
|---|---|
| `sim.sh` | `start`, `stop`, `status [port]`: CoppeliaSim on a copy of the House scene, kills only its own PID. Use `SIM_HEADLESS=0` (headless crashes on the Kinect render) |
| `k3s.sh` | `up`, `down` or `<kubectl args>`: local k3d cluster `kuberostics` with its own kubeconfig |
| `tf.sh` | Terraform fixed to `infra/` and the project kubeconfig; `apply` and `destroy` need confirmation |
| `probes/mux_lock_probe.sh` | runs the real `twist_mux` with our config in Docker (`jazzy` or `lyrical`) |
| `chaos/` | offload fault injection: `kill_detector.sh`, `local_robot.sh`, `check_dds_isolation.sh`, `synthetic_camera.py`, `analyze_offload_bag.py`, `offload_analysis.py` (with its test) |
| `sim_bench/` | local-only simulator helpers: `bench.py` (steps/s), `build_robot_model.py` and `robot_laser_sweep.lua` (see `models/README.md`), `inspect_scene.py`, `bridge_live_*`, `full_live_*`, `nav_live_up.sh`, `live_*`, `shots_*`, `rss_*`, `step_rate_matrix.sh`, `laser_sweep_bench.*` |

Governing specs: 000 (D-11, D-14), 009a (chaos harness), 011 (robot model). Examples taken from existing docs:

```bash
SIM_HEADLESS=0 tools/sim.sh start
tools/probes/mux_lock_probe.sh lyrical
tools/chaos/kill_detector.sh --kills 5 --robot-container chaos-robot
```

`sim_bench/` scripts need the simulator on the host and are never run in CI.
