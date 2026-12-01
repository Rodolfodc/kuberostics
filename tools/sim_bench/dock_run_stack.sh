#!/usr/bin/env bash
# Local-only (Art. V). Runs INSIDE the simdock-jazzy container (dock_run_up.sh): sim bridges with the beacon node, a free
# map, map_server and the skeleton with Nav2, the real nodes, the IA368II nodes and the opennav dock strategy. The map
# frame is the odometry start frame, so start it with the robot docked (docked pose 0,0,0, +x into the dock) and the
# simulation paused. Env: SLOWDOWN (sim_slowdown, default 11). Logs in /ws/log_run. Usage:
#   docker exec -d simdock-jazzy bash /repo/tools/sim_bench/dock_run_stack.sh
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash
L=/ws/log_run; mkdir -p $L; cd $L
python3 - <<'PY'
n = 200
rows = [bytes(0 if (r < 2 or r >= n - 2 or c < 2 or c >= n - 2) else 254 for c in range(n)) for r in range(n)]
open('free.pgm', 'wb').write(b'P5\n%d %d\n255\n' % (n, n) + b''.join(rows))
open('free.yaml', 'w').write('image: free.pgm\nmode: trinary\nresolution: 0.05\norigin: [-5.0, -5.0, 0.0]\nnegate: 0\n'
                             'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
PY
P=/ws/src/vacuum_sim_bridge/config/sim_bridge.yaml
R=/ws/src/vacuum_sim_bridge/config/robots/myrobot.yaml
ros2 run vacuum_sim_bridge my_robot_scan_node --ros-args --params-file $P > $L/bridge_scan.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_odometry_node --ros-args --params-file $P -p odom_source:=ground_truth > $L/bridge_odom.log 2>&1 &
ros2 run vacuum_sim_bridge my_robot_charging_base_node --ros-args --params-file $P --params-file $R > $L/bridge_beacon.log 2>&1 &
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$L/free.yaml > $L/map_server.log 2>&1 &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map -p autostart:=true -p bond_timeout:=0.0 -p "node_names:=[map_server]" > $L/lm_map.log 2>&1 &
ros2 launch vacuum_bringup skeleton.launch.py nav:=true with_sequencer:=true map_tf:=true real_nodes:=true with_ia368ii:=true \
  wheel_bridge:=vacuum with_teleop:=false dock_strategy:=opennav beacon:=sim sim_slowdown:=${SLOWDOWN:-11.0} > $L/skeleton.log 2>&1 &
wait
