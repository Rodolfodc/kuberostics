# deploy/measurements/

Written results of benchmarks and fault-injection runs. Raw logs and CSVs are gitignored (`deploy/measurements/**/*.log`,
`*.csv`); only the reports are tracked. Each report states its date, machine and distro in its first lines.

## Reports

| File | Question | Spec | Dated |
|---|---|---|---|
| `ia368ii-lyrical-jazzy-bringup.md` | do the pinned IA368II packages build and run on Lyrical and Jazzy | 001, Q-04 | 2026-11-13 |
| `robot-cloud-transport-benchmark.md` | `rmw_zenoh` vs `zenoh-bridge-ros2dds` round trip | 009a-R03, Q-06 | 2026-11-13 (Lyrical only) |
| `local-offload-chaos.md` | detector Pod kill, local k3d | 009a-R15, R16 | 2026-11-27 (Jazzy only) |
| `local-offload-chaos-lyrical.md` | same on Lyrical | 009a-R15, R16 | 2026-11-29 |
| `local-offload-chaos-projector.md` | same with the projector chain | 009a-R12, R13, R15, R16 | 2026-11-29 |
| `transport-benchmark/` | statistics (`stats.md`, `summary.txt`, `first-run-summary.txt`) recomputed from the raw CSVs | 009a-R03 | |

## Related

Producers: `scripts/transport-bench.sh`, `scripts/transport_bench_stats.py`, `tools/chaos/kill_detector.sh`, `scripts/ia368ii-check-docker.sh`.
Diagram of the failure flow: `docs/architecture.md` section 8.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Numbers from one machine and one run | not a statistical claim | read the caveats in each report; 009a-R15 (2.0 s) was missed once in five kills |
| Reports date from 2026-11 | code changed since | re-run before quoting as current |
