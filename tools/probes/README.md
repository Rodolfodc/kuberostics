# tools/probes/

Probes that check third-party behaviour our design depends on, inside a throwaway Docker container (no host ROS).

## Resources

| File | Kind | Purpose | How to run |
|---|---|---|---|
| `mux_lock_probe.sh` | script | runs the REAL `twist_mux` with `src/vacuum_bringup/config/twist_mux.yaml` and five checks of what D-22, 001-R10, 001-R19 rely on: teleop passes unlocked; locked with no guard publishes nothing; a zero `Twist` on `mux/stop` gives exactly zero; the stop input times out silent; release lets teleop pass | `tools/probes/mux_lock_probe.sh [jazzy\|lyrical]` (default jazzy; `ROS_IMAGE` overrides the image) |

## Related

[`docs/stop-guard.md`](../../docs/stop-guard.md) (why `stop_guard` feeds a zero `Twist`), [`vacuum_safety`](../../src/vacuum_safety/README.md), [`vacuum_bringup`](../../src/vacuum_bringup/README.md), [tools](../README.md).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Distro differences | `twist_mux` defaults differ (`use_stamped`) | the config sets `use_stamped: false` (D-13); run both distros |
| Not verified here | read from the script header, not run | |
