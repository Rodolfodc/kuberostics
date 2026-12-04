#!/usr/bin/env bash
# Local-only (Art. V). Runs INSIDE the bench container (mission_stack.sh, map_stack.sh). Puts the IA368II /myrobot node on simulation time
# so its battery drains on the simulated clock. A single `ros2 param set` right after the first successful `param get` can time out
# ("Wait for service timed out waiting for parameter services"), which left the battery on wall time (run rh2: BATTERY_LOW_DOCK at about
# 24 sim s, before the robot explored). So: retry the set every 1 s until `param get` reports True, cap CAP seconds (default 60).
# Success: the LAST line of the log is "Boolean value is: True". Failure: the last line is "FAIL: ..." and the exit status is 1.
# battery_clock_check.py (used by demo-full.sh and mission_verdict.py) reads that last line.
CAP="${BATTERY_CLOCK_CAP_S:-60}"
until ros2 param get /myrobot use_sim_time >/dev/null 2>&1; do sleep 1; done
echo "param list /myrobot:"; ros2 param list /myrobot
for ((i = 1; i <= CAP; i++)); do
  ros2 param set /myrobot use_sim_time true 2>&1 || true
  if ros2 param get /myrobot use_sim_time 2>&1 | tail -1 | grep -q 'Boolean value is: True'; then
    echo "battery clock set after $i attempt(s)"
    echo "Boolean value is: True"
    exit 0
  fi
  sleep 1
done
echo "FAIL: /myrobot use_sim_time is not True after $CAP attempts; the battery drains on wall time"
exit 1
