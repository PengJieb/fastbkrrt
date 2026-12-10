#!/bin/bash
# OSRR replication demo: (1) headless FastBKRRT benchmark on synthetic costmaps,
# (2) move_base integration: the plugin plans online local paths for a car-like robot.
set -u
source /catkin_ws/devel/setup.bash
TRIALS=${TRIALS:-50}
echo "[demo] plugin registration:"; rospack plugins --attrib=plugin nav_core | grep sst_star || { echo "[demo] RESULT: FAIL (plugin not registered)"; exit 1; }
echo "[demo] === Part 1: FastBKRRT core benchmark ($TRIALS trials per scenario) ==="
ROSCONSOLE_CONFIG_FILE=$(rospack find fastbkrrt_bench)/rosconsole_quiet.config rosrun fastbkrrt_bench fastbkrrt_bench "$TRIALS" | tee /tmp/bench.log
B=$(grep -c "RESULT: PASS" /tmp/bench.log)
if [ "${SKIP_NAV:-0}" != "1" ]; then
  echo "[demo] === Part 2: move_base + sst_star_local_planner/SSTStarPlanner (map 20x20 m, wall with 2 m gap) ==="
  mkdir -p /tmp/nav_map && python3 $(rospack find fastbkrrt_bench)/nav/make_map.py /tmp/nav_map/map
  timeout 400 roslaunch -p ${ROS_MASTER_PORT:-11311} fastbkrrt_bench nav_demo.launch 2>&1 | grep -v "collision occur\|trying to compute velocity\|Adaptive expand fail" | tee /tmp/nav.log | grep -E "\[nav\]|Path found|RESULT|ERROR|initialized" | awk '!(/Path found/ && c++>=5)'
  N=$(grep -c "NAV RESULT: PASS" /tmp/nav.log)
  echo "[demo] local plans found by FastBKRRT in move_base: $(grep -c 'Path found' /tmp/nav.log), planner failures: $(grep -c 'failed to find a path' /tmp/nav.log)"
else N=1; fi
if [ "$B" = 1 ] && [ "$N" = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
