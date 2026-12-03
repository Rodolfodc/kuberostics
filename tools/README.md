# tools/

Wrappers for the dangerous tools (simulator, cluster, Terraform), a probe of the real `twist_mux`, the offload fault-injection
harness and the local-only simulator helpers. Raw `kill`, `kubectl` or `terraform` are not used: the wrappers know which PID,
cluster and directory they own (CLAUDE.md, Art. V). Usage lines below come from the file headers; none was run for this README.

## Resources

| Path | Kind | Purpose | How to run |
|---|---|---|---|
| `sim.sh` | wrapper | headless CoppeliaSim on a copy of the House scene; `stop` kills only the PID it started | `tools/sim.sh start [port]`, `stop [port]`, `status [port]`; use `SIM_HEADLESS=0` for the full robot (headless crashes on the Kinect render) |
| `k3s.sh` | wrapper | `kubectl` pinned to the local k3d cluster `kuberostics`, own kubeconfig | `tools/k3s.sh up`, `down`, or `<kubectl args>` |
| `tf.sh` | wrapper | Terraform fixed to `infra/` and that cluster | `tools/tf.sh <terraform args>`; `apply` and `destroy` need confirmation; `fmt`, `validate`, `init -backend=false` are offline |

## Subfolders

| Folder | What | README |
|---|---|---|
| `probes/` | `mux_lock_probe.sh`: the real `twist_mux` with our config, in Docker | [probes](probes/README.md) |
| `chaos/` | kill the detector Pod during a run, analyse the rosbag, check DDS isolation | [chaos](chaos/README.md) |
| `sim_bench/` | local-only simulator helpers: step rate, bridge and dock live checks, scene setup, shots | [sim_bench](sim_bench/README.md) |

## Related

| What | Where |
|---|---|
| Specs | 000 (D-11, D-14), 009a (chaos), 011 (robot model), 012 (dock validation) |
| Simulator models | [`models/README.md`](../models/README.md) |
| Cluster and Terraform usage | [`infra/README.md`](../infra/README.md) |
| Safety rules the wrappers enforce | `.claude/hooks/protect.sh`, `CLAUDE.md` ("Dangerous tools") |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Simulator tests | need CoppeliaSim on the host; never run in CI (Art. V) | mark them local-only, run only through `sim.sh` |
| A second simulation start in one simulator session | hangs the Remote API (seen in the dock runs) | restart the simulator per run, see `sim_bench/dock_run_restart.sh` |
| `sim.sh start` headless | crashes on the Kinect render | `SIM_HEADLESS=0` |
