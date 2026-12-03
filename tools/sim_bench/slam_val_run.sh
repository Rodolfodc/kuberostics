#!/usr/bin/env bash
# One SLAM validation run in the container slamval-jazzy (local-only, Art. V). The simulator must be up and set up
# (tools/sim.sh start with SIM_HEADLESS=0, bridge_live_setup.py). Usage: slam_val_run.sh NAME LOOP_CLOSING(true|false|default: shipped file unchanged) MIN_TRAVEL_DISTANCE [ROUTE]
# Use a FRESH simulator for every run (tools/sim.sh stop + start + bridge_live_setup.py): stopSimulation on a running scene hangs the
# Remote API. Overrides the two parameters in the INSTALLED copy of slam_toolbox.yaml inside the container (skeleton.launch.py does not
# forward slam_params_file, only mapping.launch.py does); src/ is never edited. Results go to ~/vacuum_maps_val/NAME.*
set -euo pipefail
N="$1"; LOOP="$2"; MTD="$3"; ROUTE="${4:-rooms}"
C=slamval-jazzy
docker restart $C >/dev/null    # stops the previous bridges and stack (no kill by name)
sleep 2
# parameter override through the supported path: slam_params_file (a command-line launch argument reaches the included
# mapping.launch.py); the shipped file is only read, a modified copy goes to /out
docker exec $C bash -c "
Y=\$(find /ws/install/vacuum_mapping -name slam_toolbox.yaml | head -1)
if [ '$LOOP' = default ]; then cp \$Y /out/slam_$N.yaml; else
sed -E 's/^( *do_loop_closing:).*/\1 $LOOP/; s/^( *minimum_travel_distance:) [0-9.]+/\1 $MTD/' \$Y > /out/slam_$N.yaml; fi
grep -nE 'do_loop_closing|minimum_travel_distance|correlation_search_space_dimension' /out/slam_$N.yaml"
docker exec -d $C bash -c 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
  ros2 launch vacuum_sim_bridge sim_bridges.launch.py odom_source:=ground_truth > /tmp/bridges.log 2>&1'
docker exec -d $C bash -c 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
  ros2 launch vacuum_bringup skeleton.launch.py with_ia368ii:=false with_wheel_bridge:=false with_teleop:=false mapping:=true sim_slowdown:=5 maps_dir:=/out map_name:='$N' slam_params_file:=/out/slam_'$N'.yaml > /out/stack_'$N'.log 2>&1'
sleep 45
docker exec -d $C bash -c 'source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
  python3 /bench/slam_planned_drive.py /out/run_'$N'.json /out/WALLS_TRIS.npy --route '$ROUTE' > /out/drive_'$N'.log 2>&1'
echo started $N
