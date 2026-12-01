#!/usr/bin/env bash
# Local-only (Art. V). CONTAINER-ONLY workaround for a product defect at feat/dock 78f34e2 (owner ros-dev), needed so
# that the beacon has one publisher: vacuum_bringup/dock_wiring.py keys the myrobot_server remaps as 'myrobot' while
# skeleton.launch.py looks them up by executable ('myrobot_server'), so beacon:=sim never sinks the random outputs.
# Patches the INSTALLED copy inside simdock-jazzy; the repository is not touched. Delete once the fix is merged.
# Usage (host): tools/sim_bench/dock_run_remap_workaround.sh
set -euo pipefail
docker exec simdock-jazzy bash -c '
f=$(find /ws/install/vacuum_bringup -name dock_wiring.py | head -1)
grep -q "out\[.myrobot_server.\] = out" "$f" || sed -i "s/^    return out\$/    out[\x27myrobot_server\x27] = out[\x27myrobot\x27]\n    return out/" "$f"
grep -n -B1 -A1 "myrobot_server" "$f"'
