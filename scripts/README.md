# scripts/: setup, test, CI and render helpers

Shell and Python helpers. Docker is the default environment (CLAUDE.md "Docker first"); the header comment of each file is
the reference. None of the commands below was run while writing this file (not verified here).

| File | Purpose |
|---|---|
| `setup_env.sh` | reproduce the machine (apt, Docker images, tools, CoppeliaSim); `--check` only verifies |
| `setup-tools.sh` | install `kubectl`, `k3d`, `terraform`; close CoppeliaSim ports 23000-23099 to non-loopback (sudo) |
| `setup.sh` | fetch the pinned IA368II dependency and install workspace ROS dependencies |
| `link-workspace.sh` | symlink `.claude` and `CLAUDE.md` into the folder above the repository |
| `test-docker.sh`, `container-test.sh` | build and test all packages in a throwaway container (`container-test.sh` runs inside it) |
| `repeat-test-docker.sh` | run one test N times with `--cpus=1` to expose flaky graph tests |
| `test_count.py`, `test_test_count.py`, `show-test-failures.py` | check that a colcon run executed tests; print failures |
| `ci-local.sh`, `ci-local-all.sh` | local CI for one or every open PR (replaces the slow GitHub Actions run) |
| `ia368ii-check-docker.sh`, `probe-ros-package.sh` | does the pinned IA368II code build; does a ROS package resolve with rosdep |
| `render-diagrams.sh` | `docs/diagrams/*.mmd` to `docs/diagrams/render/*.svg` with mermaid-cli |
| `check-cloud.sh`, `check_cloud_manifests.py` | offline validation of Terraform and rendered manifests (009a R17, R19) |
| `check-cloud-live.sh` | live check of cloud-cycle storage on plain Docker (009b) |
| `test-cloud-services.sh`, `test-chaos-tools.sh` | unit tests of `deploy/cloud/*` and of `tools/chaos` analysis |
| `build-detector-local.sh`, `render-detector-local.sh` | build the detector image locally; render its manifest for the local k3d cluster |
| `render-job.sh` | render the training or twin Job template (009b R14, R15) |
| `transport-bench.sh`, `transport_bench_stats.py` | robot-to-cluster transport benchmark (Q-06) and its statistics |

Governing specs: 001 (setup, tests), 009a and 009b (cloud scripts). Typical use:

```bash
scripts/setup_env.sh --check
scripts/test-docker.sh lyrical
scripts/check-cloud.sh
scripts/render-diagrams.sh
```
