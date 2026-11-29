#!/usr/bin/env bash
# Runs INSIDE the fullrobot-jazzy container (docker cp to /tmp, then docker exec -d fullrobot-jazzy bash /tmp/dock_live_launch.sh):
# the full-robot launch of full_live_launch_all.sh but WITH the IA368II nodes (behaviour_server, myrobot_server, autodocking_server...)
# so that the mode, battery and docking signals are the stock ones. The map is the one given as $1 (default /tmp/rect_map/room.yaml).
# sim_slowdown 6.0 = about 1/rtf (0.19x headless-ish, ~0.09x with the GUI display on; env SLOWDOWN). Local-only (Art. V).
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
MAP=${1:-/tmp/rect_map/room.yaml}
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > /tmp/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > /tmp/bridge_odom.log 2>&1 &
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$MAP > /tmp/map_server.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map -p autostart:=true -p bond_timeout:=0.0 -p "node_names:=[map_server]" > /tmp/lm_map.log 2>&1 &
# map -> my_robot_odom: the odometry bridge starts at 0, the robot starts at the simulator pose START_X START_Y heading 0 (map frame = simulator world frame)
ros2 run tf2_ros static_transform_publisher --x ${START_X:-3.35} --y ${START_Y:--1.75} --yaw 0 --frame-id map --child-frame-id my_robot_odom > /tmp/map_tf.log 2>&1 &
ros2 launch vacuum_bringup skeleton.launch.py nav:=true map_tf:=false real_nodes:=true with_sequencer:=true with_teleop:=false with_ia368ii:=true wheel_bridge:=vacuum sim_slowdown:=${SLOWDOWN:-11.0} > /tmp/skeleton.log 2>&1 &
wait
