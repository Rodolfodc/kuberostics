#!/usr/bin/env bash
# Local-only (Art. V). Runs INSIDE the mission container (mission_up.sh): scan + odometry bridges, map_server on the kitchen map
# (odometry-start frame: dock_scene_map.py through mission_map_rotate.py and mission_map_open_pocket.py), the identity map ->
# my_robot_odom transform of map_tf.launch.py (map_source static, as on main), and the
# skeleton (Nav2, sequencer, real coverage/escape/stuck nodes, IA368II nodes, opennav dock strategy, beacon:=sim, vacuum wheel
# bridge). The odometry frame starts at the docked pose (ground-truth odometry is relative to the first sample), so start it with
# the robot docked and the simulation paused. Logs go to /out/logs_$RUN.
#
# Battery (no third-party file is touched): the IA368II myrobot_server drains 0.002 per 0.2 s timer tick, on the clock of the
# node. mission_clock.py publishes /clock from the simulation time and, once /myrobot is up, `ros2 param set /myrobot
# use_sim_time true` (a standard parameter of that one node) makes its timer, and so the battery, follow simulation time. All other
# nodes stay on wall time. BATTERY_SIM_TIME=0 leaves the stock behaviour (wall time). Evidence in /out/logs_$RUN/battery_clock.log.
# Env: RUN (label, default run1), SLOWDOWN (default 11), MAP (default /out/kitchen_map_odom/room.yaml), STRATEGY (scripted|policy),
# POLICY_PATH (file; empty = default), CLOUD (1 = cloud_sync node, see below), CLOUD_PARAMS, BATTERY_SIM_TIME (default 1), POCKET_EXIT_TIMEOUT_S (empty = launch value).
# Usage: docker exec -d -e RUN=run1 mission-jazzy bash /repo/tools/sim_bench/mission_stack.sh
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
RUN=${RUN:-run1}; L=/out/logs_$RUN; mkdir -p $L; chmod 777 $L; cd $L   # the host-side scripts (scene events, verdict) write here too
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > $L/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > $L/bridge_odom.log 2>&1 &
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=${MAP:-/out/kitchen_map_odom/room.yaml} > $L/map_server.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map -p autostart:=true -p bond_timeout:=0.0 -p "node_names:=[map_server]" > $L/lm_map.log 2>&1 &
EXTRA=""
[ -n "${POLICY_PATH:-}" ] && EXTRA="policy_path:=$POLICY_PATH"
# CLOUD=1: the real cloud_sync node with the params file CLOUD_PARAMS (default /out/logs_$RUN/cloud_sync.yaml, written by
# cloud-demo-sim.sh: broker, user, password FILE path, weights_url, spool_dir). On main (D-A fixed by PR 132) it is started by the
# skeleton itself: cloud:=true cloud_params_file:=... . CLOUD_STANDALONE=1 keeps the older workaround (cloud_sync.launch.py started
# separately, log in cloud_sync.log) for a tree without that fix.
if [ "${CLOUD:-0}" = "1" ]; then
  if [ "${CLOUD_STANDALONE:-0}" = "1" ]; then
    ros2 launch vacuum_cloud_sync cloud_sync.launch.py with_manager:=true params_file:=${CLOUD_PARAMS:-$L/cloud_sync.yaml} \
      policy_path:=${POLICY_PATH:?POLICY_PATH is required with CLOUD=1} > $L/cloud_sync.log 2>&1 &
  else
    EXTRA="$EXTRA cloud:=true cloud_params_file:=${CLOUD_PARAMS:-$L/cloud_sync.yaml}"
  fi
fi
ros2 launch vacuum_bringup skeleton.launch.py nav:=true with_sequencer:=true map_tf:=true real_nodes:=true with_ia368ii:=true \
  wheel_bridge:=vacuum with_teleop:=false dock_strategy:=opennav beacon:=sim sim_slowdown:=${SLOWDOWN:-11} \
  strategy:=${STRATEGY:-scripted} $EXTRA > $L/skeleton.log 2>&1 &
if [ "${BATTERY_SIM_TIME:-1}" = "1" ]; then
  python3 /repo/tools/sim_bench/mission_clock.py > $L/clock.log 2>&1 &
  bash /repo/tools/sim_bench/battery_clock_set.sh > $L/battery_clock.log 2>&1 &   # retries until True; last line FAIL otherwise
fi
# RESUME=0 (bench setting, default 1 = stock): after a battery dock the supervisor asks for one `start` when the mode reaches CHARGED
# (005-R40, resume_after_battery_dock). The cloud loop needs the robot to stay CHARGED while the cloud trains and the weights come,
# so `resume_command` (read at each use) is set to `none`: the StartStop service refuses it and the robot waits for the operator.
if [ "${RESUME:-1}" = "0" ]; then
  ( until ros2 param get /supervisor resume_command >/dev/null 2>&1; do sleep 1; done
    ros2 param set /supervisor resume_command none ) > $L/resume_param.log 2>&1 &
fi
# Experiment knob (not a default): the supervisor parameter pocket_exit_timeout_s is read per goal; skeleton.launch.py does not scale it by
# sim_slowdown, so at slowdown 11 the 30 s wall budget ends the pocket exit after about 5 simulation s (see MISSION_SIM_VALIDATION.md).
if [ -n "${POCKET_EXIT_TIMEOUT_S:-}" ]; then
  ( until ros2 param get /supervisor pocket_exit_timeout_s >/dev/null 2>&1; do sleep 1; done
    ros2 param set /supervisor pocket_exit_timeout_s "$POCKET_EXIT_TIMEOUT_S" ) > $L/pocket_exit_param.log 2>&1 &
fi
# EXPLORE_PROBE=1 (default): read-only diagnostic of the /myRobot/explore action graph (QoS and discovery of status/feedback), one block about
# 15 s (wall) after each block ends in $L/explore_action_probe.log (explore_action_probe.py; never publishes, never sends goals). EXPLORE_PROBE=0 disables it.
source /repo/tools/sim_bench/explore_probe.sh; start_explore_probe "$L"; trap stop_explore_probe EXIT
wait
