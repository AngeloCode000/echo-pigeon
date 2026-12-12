#!/bin/bash
# usage: run_live.sh <trajectory> <seconds>
source /opt/ros/humble/setup.bash
source /ep/ws/install/setup.bash
traj=$1; dur=$2; export ROS_DOMAIN_ID=${3:-0}
mkdir -p /ep/live
# Job control on: otherwise a background job ignores SIGINT, and so do the
# nodes it starts, which then never shut down cleanly.
set -m
ros2 launch radar_bringup sim.launch.py rviz:=false trajectory:=$traj > /ep/live/launch_$traj.log 2>&1 &
LPID=$!
sleep 4
python3 /ep/live_monitor.py $dur > /ep/live/score_$traj.json 2> /ep/live/monitor_$traj.err
ros2 node list > /ep/live/nodes_$traj.txt 2>&1
# Ctrl+C equivalent: nodes shut down cleanly and the logger writes
# summary.json into its run directory on the way out.
kill -INT $LPID
for _ in $(seq 30); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
pkill -9 -f "_node|static_transform_publisher|ros2 launch" 2>/dev/null; sleep 1
cat /ep/live/score_$traj.json
run=$(ls -d ~/echo_pigeon_logs/run_* 2>/dev/null | tail -1)
[ -n "$run" ] && cp "$run/summary.json" /ep/live/summary_$traj.json 2>/dev/null && echo "logger summary: $run/summary.json"
