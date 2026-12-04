# scripts/: setup, test, CI and render helpers

Shell and Python helpers that reproduce the machine, build and test every package in throwaway containers, run the local CI,
render the diagrams and validate the cloud side offline. Docker is the default environment (CLAUDE.md "Docker first"); the
header comment of each file is the reference. None of the commands below was run while writing this file (not verified here).
There are no subfolders.

| File | Purpose |
|---|---|
| `setup_env.sh` | reproduce the machine (apt, Docker images, tools, CoppeliaSim); `--check` only verifies |
| `setup-tools.sh` | install `kubectl`, `k3d`, `terraform`; close CoppeliaSim ports 23000-23099 to non-loopback (sudo) |
| `setup.sh` | fetch the pinned IA368II dependency and install workspace ROS dependencies |
| `link-workspace.sh` | symlink `.claude` and `CLAUDE.md` into the folder above the repository |
| `test-docker.sh`, `container-test.sh` | build and test all packages in a throwaway container (`container-test.sh` runs inside it); `test-docker.sh [jazzy\|lyrical] [--cpus=N]` |
| `repeat-test-docker.sh` | run one test N times with `--cpus=1` to expose flaky graph tests |
| `test_count.py`, `test_test_count.py`, `show-test-failures.py` | check that a colcon run executed tests; print failures |
| `ci-local.sh`, `ci-local-all.sh` | local CI for one or every open PR (replaces the slow GitHub Actions run) |
| `ia368ii-check-docker.sh`, `probe-ros-package.sh` | does the pinned IA368II code build; does a ROS package resolve with rosdep |
| `render-diagrams.sh` | every `docs/diagrams/*.mmd` to `docs/diagrams/render/*.svg` and `.png` with mermaid-cli (image `minlag/mermaid-cli:12.0.1`) |
| `rviz.sh` | RViz2 of the running robot in a throwaway container (needs `xhost +local:`); see `src/vacuum_bringup/README.md` |
| `check-cloud.sh`, `check_cloud_manifests.py`, `test_check_mosquitto_copy.py` | offline validation of Terraform and rendered manifests (009a R17, R19); failing examples of the Mosquitto copy check (`python3 scripts/test_check_mosquitto_copy.py`) |
| `check-cloud-live.sh` | live check of cloud-cycle storage on plain Docker (009b) |
| `test-cloud-services.sh`, `test-chaos-tools.sh` | unit tests of `deploy/cloud/*` and of `tools/chaos` analysis |
| `build-detector-local.sh`, `render-detector-local.sh` | build the detector image locally; render its manifest for the local k3d cluster |
| `render-job.sh` | render the training or twin Job template (009b R14, R15) |
| `transport-bench.sh`, `transport_bench_stats.py` | robot-to-cluster transport benchmark (Q-06) and its statistics |
| `log-panel.sh`, `test_log_panel.sh` | read-only tmux panel (robot, bridges, cloud, cluster, ROS windows) to follow a run; `log-panel.sh [-r DIR] [-s NAME] [--no-cluster] [--no-ros] [--dry-run] [--no-attach] [--kill]`; test uses `--dry-run` and real tmux (skipped without tmux) |

Governing specs: 001 (setup, tests), 009a and 009b (cloud scripts). Typical use (usage lines from the headers):

```bash
scripts/setup_env.sh --check
scripts/test-docker.sh lyrical
scripts/check-cloud.sh
scripts/render-diagrams.sh
```

## Related

| What | Where |
|---|---|
| Packages under test | [`src/`](../src/README.md) |
| Images used | [`docker/`](../docker/README.md) |
| Cloud files checked | [`deploy/`](../deploy/README.md), [`infra/`](../infra/README.md) |
| Wrappers for the simulator and cluster | [`tools/`](../tools/README.md) |
| Environment table (what is installed where) | `CLAUDE.md` ("Environment setup") |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `setup.sh` | needs ROS 2 sourced on the host | prefer `setup_env.sh` and the Docker scripts |
| `render-diagrams.sh` | renders every `.mmd`; stops at the first parse error | fix the diagram (a `;` in a sequence message is one cause) |
| `setup-tools.sh` and `setup_env.sh` | ask for sudo, change the host firewall | read the header first |
| `ci-local.sh` | publishes status `ci/local` on the PR head | pass `--no-status` to avoid it |
| Detector scripts | build a 5 GB image | local only, never on GitHub Actions |
