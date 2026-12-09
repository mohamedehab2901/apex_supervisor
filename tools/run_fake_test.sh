#!/usr/bin/env bash
# Step 7: live ROS 2 test of the supervisor against fake teammates (run inside WSL Ubuntu-22.04).
#   bash /mnt/c/Users/hp/Downloads/apex_supervisor/tools/run_fake_test.sh
# Builds the package in ~/sup_ws (the source stays in the Windows folder, linked), starts the
# supervisor with crash_bit = 12, runs tools/fake_teammates.py, prints PASS / FAIL.
set -e
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash                     # Fatma's apex_msgs
source ~/planning_ws/install/setup.bash                 # our apex_planning_msgs (PlanningStatus)

WS=~/sup_ws
SRC=/mnt/c/Users/hp/Downloads/apex_supervisor
mkdir -p "$WS/src"
ln -sfn "$SRC" "$WS/src/apex_supervisor"
cd "$WS"
colcon build --symlink-install --packages-select apex_supervisor > /tmp/sup_build.log 2>&1 \
  || { cat /tmp/sup_build.log; exit 1; }
source install/setup.bash

# the real yaml, with a made-up free bit for CRASH (Fatma has not sent hers yet)
sed 's/^crash_bit: null/crash_bit: 12/' "$SRC/config/supervisor.yaml" > /tmp/supervisor_fake.yaml

ros2 run apex_supervisor supervisor --ros-args -p config_file:=/tmp/supervisor_fake.yaml \
  > /tmp/supervisor.log 2>&1 &
SUP=$!
sleep 3

set +e
python3 "$SRC/tools/fake_teammates.py"
RC=$?
kill -TERM $SUP; pkill -TERM -f "lib/apex_supervisor/supervisor"; wait $SUP 2>/dev/null

echo; echo "---- supervisor log (state changes) ----"
grep -E "supervisor up|->|switch:|rearm" /tmp/supervisor.log
exit $RC
