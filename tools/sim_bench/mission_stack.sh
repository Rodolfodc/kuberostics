#!/usr/bin/env bash
# Local-only (Art. V). Runs INSIDE the container mission-jazzy (mission_up.sh): scan + odometry bridges, map_server on the kitchen map
# (odometry-start frame: dock_scene_map.py through mission_map_rotate.py and mission_map_open_pocket.py), the identity map ->
# my_robot_odom transform of map_tf.launch.py (map_source static, as on main), and the
# skeleton (Nav2, sequencer, real coverage/escape/stuck nodes, IA368II nodes, opennav dock strategy, beacon:=sim, vacuum wheel
# bridge). The odometry frame starts at the docked pose (ground-truth odometry is relative to the first sample), so start it with
# the robot docked and the simulation paused. Logs go to /out/logs_$RUN.
# Env: RUN (label, default run1), SLOWDOWN (default 5.0), MAP (default /out/kitchen_map_odom/room.yaml), STRATEGY (scripted|policy), POLICY_PATH (file; empty = default).
# Usage: docker exec -d -e RUN=run1 mission-jazzy bash /repo/tools/sim_bench/mission_stack.sh
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
RUN=${RUN:-run1}; L=/out/logs_$RUN; mkdir -p $L; cd $L
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > $L/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > $L/bridge_odom.log 2>&1 &
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=${MAP:-/out/kitchen_map_odom/room.yaml} > $L/map_server.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map -p autostart:=true -p bond_timeout:=0.0 -p "node_names:=[map_server]" > $L/lm_map.log 2>&1 &
EXTRA=""
[ -n "${POLICY_PATH:-}" ] && EXTRA="policy_path:=$POLICY_PATH"
ros2 launch vacuum_bringup skeleton.launch.py nav:=true with_sequencer:=true map_tf:=true real_nodes:=true with_ia368ii:=true \
  wheel_bridge:=vacuum with_teleop:=false dock_strategy:=opennav beacon:=sim sim_slowdown:=${SLOWDOWN:-5.0} \
  strategy:=${STRATEGY:-scripted} $EXTRA > $L/skeleton.log 2>&1 &
wait
