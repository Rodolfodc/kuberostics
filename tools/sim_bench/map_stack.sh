#!/usr/bin/env bash
# Local-only (Art. V). Runs INSIDE the mission container (mission_up.sh): the mapping stack for the autonomous whole-house run.
# No map_server and no static map: SLAM (slam_toolbox, loop closing OFF as shipped) starts with the robot docked at the origin, so the
# map frame IS the odometry-start frame (M1). Nav2 + sequencer + real coverage/escape/stuck + IA368II + opennav dock + beacon, as in
# mission_stack.sh, with mapping:=true and explore_on_start (map_skeleton.launch.py). exploration_server (not in any launch) is started
# here with its time budgets scaled for the simulator (ROS parameters, read at configure): frontier_timeout_s and explore_timeout_s are
# wall seconds in the node and do not follow sim_slowdown. Battery follows simulation time (mission_clock.py), as in mission_stack.sh.
# Env: RUN, SLOWDOWN (11), FRONTIER_TIMEOUT_S (900), EXPLORE_TIMEOUT_S (100000), POCKET_EXIT_TIMEOUT_S (empty = the launch value: PR 124 scales it by sim_slowdown, 330 s at 11), BATTERY_SIM_TIME (1),
# DOCK_COLLISION_CHECK (1 = stock; 0 = experiment: docking_server controller.use_collision_detection false, see MAPPING_SIM_VALIDATION.md).
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
RUN=${RUN:-map1}; L=/out/logs_$RUN; mkdir -p $L; chmod 777 $L; cd $L
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
mkdir -p /out/maps_$RUN; chmod 777 /out/maps_$RUN
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > $L/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > $L/bridge_odom.log 2>&1 &
# SKELETON_EXPLORE=1 (default, PR 128 merged): the skeleton itself starts the exploration_server and takes explore_on_start:=true, so the
# bench launch file and the separate server are not used. SKELETON_EXPLORE=0 keeps the older bench wiring (map_skeleton.launch.py).
# CLOUD=1: the real cloud_sync node (skeleton cloud:=true) with the params file CLOUD_PARAMS, and the escape policy file POLICY_PATH shared
# with escape_server (STRATEGY=policy). Both empty/off by default. RESUME=0 would keep the robot CHARGED after a battery dock (default 1).
MAP_EXTRA=""
[ -n "${POLICY_PATH:-}" ] && MAP_EXTRA="$MAP_EXTRA policy_path:=$POLICY_PATH"
[ "${CLOUD:-0}" = "1" ] && MAP_EXTRA="$MAP_EXTRA cloud:=true cloud_params_file:=${CLOUD_PARAMS:-$L/cloud_sync.yaml}"
if [ "${RESUME:-1}" = "0" ]; then
  ( until ros2 param get /supervisor resume_command >/dev/null 2>&1; do sleep 1; done
    ros2 param set /supervisor resume_command none ) > $L/resume_param.log 2>&1 &
fi
if [ "${SKELETON_EXPLORE:-1}" = "1" ]; then
  ros2 launch vacuum_bringup skeleton.launch.py nav:=true with_sequencer:=true mapping:=true explore_on_start:=true map_name:=house maps_dir:=/out/maps_$RUN \
    real_nodes:=true with_ia368ii:=true wheel_bridge:=vacuum with_teleop:=false dock_strategy:=opennav beacon:=sim \
    sim_slowdown:=${SLOWDOWN:-11} strategy:=${STRATEGY:-scripted} $MAP_EXTRA > $L/skeleton.log 2>&1 &
else
ros2 launch ${LAUNCH_FILE:-/repo/tools/sim_bench/map_skeleton.launch.py} nav:=true with_sequencer:=true mapping:=true map_name:=house maps_dir:=/out/maps_$RUN \
  real_nodes:=true with_ia368ii:=true wheel_bridge:=vacuum with_teleop:=false dock_strategy:=opennav beacon:=sim \
  sim_slowdown:=${SLOWDOWN:-11} > $L/skeleton.log 2>&1 &
ros2 run vacuum_mapping exploration_server --ros-args -p frontier_timeout_s:=${FRONTIER_TIMEOUT_S:-900.0} \
  -p explore_timeout_s:=${EXPLORE_TIMEOUT_S:-100000.0} > $L/exploration_server.log 2>&1 &
( until ros2 lifecycle get /exploration_server >/dev/null 2>&1; do sleep 1; done
  ros2 lifecycle set /exploration_server configure; ros2 lifecycle set /exploration_server activate ) > $L/exploration_lifecycle.log 2>&1 &
fi
if [ "${BATTERY_SIM_TIME:-1}" = "1" ]; then
  python3 /repo/tools/sim_bench/mission_clock.py > $L/clock.log 2>&1 &
  bash /repo/tools/sim_bench/battery_clock_set.sh > $L/battery_clock.log 2>&1 &   # retries until True; last line FAIL otherwise
fi
# pocket_exit_timeout_s is a DOUBLE parameter: the value must be passed as a float (330 would be an integer and fail)
if [ -n "${POCKET_EXIT_TIMEOUT_S:-}" ]; then
  ( until ros2 param get /supervisor pocket_exit_timeout_s >/dev/null 2>&1; do sleep 1; done
    ros2 param set /supervisor pocket_exit_timeout_s "$(python3 -c "print(float('${POCKET_EXIT_TIMEOUT_S}'))")" ) > $L/pocket_exit_param.log 2>&1 &
fi
if [ "${DOCK_COLLISION_CHECK:-1}" = "0" ]; then
  # Experiment (public lifecycle + parameter interfaces, no source edit): the stock docking approach aborts with "Collision detected"
  # against the costmap of a SLAM map (the charging base and the pocket walls are seen by the laser); the parameter is read at configure,
  # so the docking_server is cycled once after the whole bring-up (ALL_ACTIVE).
  ( until grep -q ALL_ACTIVE $L/skeleton.log 2>/dev/null; do sleep 2; done
    ros2 lifecycle set /docking_server deactivate; ros2 lifecycle set /docking_server cleanup
    ros2 param set /docking_server controller.use_collision_detection false
    ros2 lifecycle set /docking_server configure; ros2 lifecycle set /docking_server activate
    ros2 param get /docking_server controller.use_collision_detection ) > $L/dock_collision_check.log 2>&1 &
fi
# NAV_COLLISION_TIME (bench knob, empty = stock): RegulatedPurePursuit `max_allowed_time_to_collision_up_to_carrot` (stock 1.0 s). The
# earlier whole-house run blacklisted 18 of 50 frontiers within about 2 s each under `detected collision ahead`; a shorter look-ahead
# is set with a dynamic parameter after ALL_ACTIVE (public interface, no source edit).
if [ -n "${NAV_COLLISION_TIME:-}" ]; then
  ( until grep -q ALL_ACTIVE $L/skeleton.log 2>/dev/null; do sleep 2; done; sleep 5
    ros2 param set /controller_server FollowPath.max_allowed_time_to_collision_up_to_carrot "$(python3 -c "print(float('${NAV_COLLISION_TIME}'))")"
    ros2 param get /controller_server FollowPath.max_allowed_time_to_collision_up_to_carrot ) > $L/nav_collision_time.log 2>&1 &
fi
# EXPLORE_PROBE=1 (default): read-only diagnostic of the /myRobot/explore action graph (QoS and discovery of status/feedback), one block about
# 15 s (wall) after each block ends in $L/explore_action_probe.log (explore_action_probe.py; never publishes, never sends goals). EXPLORE_PROBE=0 disables it.
source /repo/tools/sim_bench/explore_probe.sh; start_explore_probe "$L"; trap stop_explore_probe EXIT
wait
