#!/bin/bash
# Headless HPHS exploration demo: roscore + gzserver + CMU vehicle sim/local planner +
# octomap_server + move_base, then explorer.py (or explore_lite baseline) until the
# explorer reports the end of exploration or TIMEOUT sim-seconds elapse.
WORLD=${WORLD:-maze}
METHOD=${METHOD:-hphs}
TIMEOUT=${TIMEOUT:-900}
NAVFN_TOL=${NAVFN_TOL:-1.5}
D=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:$((11300 + D))
export GAZEBO_MASTER_URI=http://localhost:$((11345 + D))
export ROS_HOSTNAME=localhost
source /ws/devel/setup.bash
LOG=/tmp/demo; mkdir -p $LOG
echo "[demo] world=$WORLD method=$METHOD timeout=${TIMEOUT}s navfn_tolerance=$NAVFN_TOL ROS_MASTER_URI=$ROS_MASTER_URI GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI"

cleanup() { kill -INT $EXPL $METRICS 2>/dev/null; sleep 2; kill -INT $LAUNCH 2>/dev/null; sleep 5; kill $CORE 2>/dev/null; pkill -9 gzserver 2>/dev/null; }

roscore -p $((11300 + D)) > $LOG/roscore.log 2>&1 & CORE=$!
sleep 4
roslaunch /ws/src/HPHS/docker/hphs_headless.launch world_name:=$WORLD navfn_tolerance:=$NAVFN_TOL > $LOG/sim.log 2>&1 & LAUNCH=$!

# wait for move_base and the projected map
for i in $(seq 1 120); do
  if rostopic list 2>/dev/null | grep -q '^/move_base/status' && timeout 5 rostopic echo -n1 /map/info/resolution >/dev/null 2>&1; then break; fi
  sleep 2
done
if ! rostopic list 2>/dev/null | grep -q '^/move_base/status'; then
  echo "[demo] stack did not come up"; tail -n 40 $LOG/sim.log; cleanup; echo "[demo] RESULT: FAIL"; exit 1
fi
echo "[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, octomap_server, move_base)"

rm -f /tmp/metrics_elapsed
python3 /ws/src/HPHS/docker/metrics.py & METRICS=$!
WALL0=$(date +%s)
if [ "$METHOD" = "explore_lite" ]; then
  python3 /ws/src/HPHS/docker/waypoint_bridge.py > $LOG/bridge.log 2>&1 &
  BRIDGE=$!
  rosrun explore_lite explore _robot_base_frame:=vehicle _costmap_topic:=/map \
      _costmap_updates_topic:=/map_updates _visualize:=false _planner_frequency:=1.0 \
      _progress_timeout:=30.0 _potential_scale:=3.0 _orientation_scale:=0.0 \
      _gain_scale:=1.0 _transform_tolerance:=0.5 _min_frontier_size:=0.75 > $LOG/explorer.log 2>&1 &
  EXPL=$!
  DONE_RE='Exploration stopped|All frontiers traversed'
else
  (cd /ws/src/HPHS/scripts && exec python3 -u explorer.py) > $LOG/explorer.log 2>&1 &
  EXPL=$!
  DONE_RE='end exploration'
fi

STATUS=timeout
while true; do
  sleep 2
  if grep -Eq "$DONE_RE" $LOG/explorer.log; then STATUS=finished; break; fi
  if ! kill -0 $EXPL 2>/dev/null; then STATUS=crashed; break; fi
  if ! kill -0 $LAUNCH 2>/dev/null; then STATUS=sim_died; break; fi
  el=$(cat /tmp/metrics_elapsed 2>/dev/null || echo 0)
  if [ "${el%.*}" -ge "$TIMEOUT" ]; then STATUS=timeout; break; fi
done
WALL=$(( $(date +%s) - WALL0 ))
[ "$STATUS" = finished ] && sleep 3   # let the last map update arrive
kill -INT $METRICS; wait $METRICS
kill $BRIDGE 2>/dev/null
echo "[demo] explorer status: $STATUS (wall ${WALL}s, sim $(cat /tmp/metrics_elapsed 2>/dev/null)s)"
grep -E "Traceback|Error" -A5 $LOG/explorer.log | head -n 20
tail -n 3 $LOG/explorer.log
cleanup >/dev/null 2>&1
if [ "$STATUS" = finished ]; then
  echo "[demo] RESULT: PASS ($METHOD on $WORLD, exploration finished)"
elif [ "$STATUS" = timeout ]; then
  echo "[demo] RESULT: PARTIAL ($METHOD on $WORLD, explorer still running after ${TIMEOUT}s sim time)"
else
  echo "[demo] RESULT: FAIL ($STATUS)"; exit 1
fi
