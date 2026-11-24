#!/bin/bash
# Obstacle-avoidance series 1 (2026-11-23). Sequential, headless, bounded per trial.
source /opt/ros/humble/setup.bash
source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
OUT=~/team13_ws/sim2real_20261123
for t in B1:static C1:dynamic D1:blocked E1:removal A2:baseline B2:static C2:dynamic; do
  id=${t%%:*}; sc=${t##*:}
  echo "$(date +%T) start $id $sc"
  timeout 1500 python3 scripts/obstacle_trial.py --scenario $sc --output $OUT/${id}_$sc > $OUT/${id}_$sc.console.log 2>&1
  echo "$(date +%T) end $id exit=$?"
  sleep 5
done
echo "$(date +%T) series done"
