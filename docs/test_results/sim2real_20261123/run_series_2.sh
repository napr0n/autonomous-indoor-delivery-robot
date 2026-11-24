#!/bin/bash
# Series 2 (2026-11-23): the HARDWARE behavior tree (no Spin/BackUp, 3 retries) run in simulation.
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
OUT=~/team13_ws/sim2real_20261123
BT=$PWD/deployment/src/team13_robot_bringup/behavior_trees/navigate_to_pose_hw_no_motion_recovery.xml
# wait for series 1 to finish
while pgrep -f run_series_1.sh >/dev/null; do sleep 10; done
for t in D2:blocked B3:static C3:dynamic; do
  id=${t%%:*}; sc=${t##*:}
  echo "$(date +%T) start $id $sc (hardware BT)"
  timeout 1500 python3 scripts/obstacle_trial.py --scenario $sc --output $OUT/${id}_${sc}_hwbt \
    --navigation-args nav_to_pose_bt_xml:=$BT > $OUT/${id}_${sc}_hwbt.console.log 2>&1
  echo "$(date +%T) end $id exit=$?"
  sleep 5
done
echo "$(date +%T) series 2 done"
# Appended 2026-11-23 after C2 ended with a runner error (gate retry reused a filename; fixed).
for t in C2b:dynamic B4:static; do
  id=${t%%:*}; sc=${t##*:}
  echo "$(date +%T) start $id $sc (default BT)"
  timeout 1500 python3 scripts/obstacle_trial.py --scenario $sc --output $OUT/${id}_$sc > $OUT/${id}_$sc.console.log 2>&1
  echo "$(date +%T) end $id exit=$?"
  sleep 5
done
echo "$(date +%T) series 2 additions done"
