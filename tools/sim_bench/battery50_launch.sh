#!/usr/bin/env bash
# Runs INSIDE the fullrobot-jazzy container (docker cp to /tmp, then docker exec -d fullrobot-jazzy bash /tmp/battery50_launch.sh): the
# full robot stack (vacuum sim bridges, map_server on $MAP, skeleton with Nav2, real coverage/escape/stuck nodes, supervisor, sequencer)
# plus the IA368II nodes started HERE, not by the skeleton (with_ia368ii:=false), because the stock behaviour_server has the
# low-battery threshold hard-coded (`BATTERY_LOW = 0.25`, a module constant, battery as a 0..1 fraction): the behaviour_server is
# started through a wrapper that sets the constant of the imported module to $BATTERY_LOW (default 0.5) before calling its main().
# The third-party files are not edited (Art. II); everything else is the stock executables with the same remaps as the skeleton.
# Env: MAP (default /tmp/kitchen_map/room.yaml), START_X START_Y START_YAW (robot base_link pose in the map frame, yaw in rad),
#      SLOWDOWN (sim_slowdown, about 1/rtf), BATTERY_LOW (fraction). Local-only (Art. V).
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
MAP=${MAP:-/tmp/kitchen_map/room.yaml}
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > /tmp/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > /tmp/bridge_odom.log 2>&1 &
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$MAP > /tmp/map_server.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map -p autostart:=true -p bond_timeout:=0.0 -p "node_names:=[map_server]" > /tmp/lm_map.log 2>&1 &
ros2 run tf2_ros static_transform_publisher --x ${START_X:-4.1} --y ${START_Y:-5.216} --yaw ${START_YAW:-1.5708} --frame-id map --child-frame-id my_robot_odom > /tmp/map_tf.log 2>&1 &
ros2 launch vacuum_bringup skeleton.launch.py nav:=true map_tf:=false real_nodes:=true with_sequencer:=true with_teleop:=false with_ia368ii:=false wheel_bridge:=vacuum sim_slowdown:=${SLOWDOWN:-11.0} > /tmp/skeleton.log 2>&1 &
R="ros2 run myrobot_bringup"
$R myrobot_server --ros-args -r __node:=myrobot > /tmp/ia_myrobot.log 2>&1 &
python3 - > /tmp/ia_behaviour.log 2>&1 <<PY &
import myrobot_bringup.behaviour_server as b
b.BATTERY_LOW = float("${BATTERY_LOW:-0.5}")
print("BATTERY_LOW set to", b.BATTERY_LOW, flush=True)
b.main()
PY
$R cleaning_server --ros-args -r __node:=cleaning_server -r /myRobot/cmd_vel:=/myRobot/legacy/cleaning_cmd_vel > /tmp/ia_cleaning.log 2>&1 &
$R autodocking_server --ros-args -r __node:=autodocking_server -r /myRobot/cmd_vel:=/myRobot/mux/docking > /tmp/ia_autodocking.log 2>&1 &
$R charging_server --ros-args -r __node:=charging_server > /tmp/ia_charging.log 2>&1 &
$R charged_server --ros-args -r __node:=charged_server > /tmp/ia_charged.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager --params-file $(ros2 pkg prefix myrobot_bringup)/share/myrobot_bringup/config/lifecycle_manager.yaml > /tmp/ia_lm.log 2>&1 &
wait
