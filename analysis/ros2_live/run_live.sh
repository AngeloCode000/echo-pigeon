#!/bin/bash
# usage: run_live.sh <trajectory> <seconds>
source /opt/ros/humble/setup.bash
source /ep/ws/install/setup.bash
traj=$1; dur=$2; export ROS_DOMAIN_ID=${3:-0}
mkdir -p /ep/live
ros2 launch radar_bringup sim.launch.py rviz:=false trajectory:=$traj > /ep/live/launch_$traj.log 2>&1 &
LPID=$!
sleep 4
python3 /ep/live_monitor.py $dur > /ep/live/score_$traj.json 2> /ep/live/monitor_$traj.err
ros2 node list > /ep/live/nodes_$traj.txt 2>&1
kill -INT $LPID; sleep 3; pkill -9 -f "_node|static_transform_publisher|ros2 launch" 2>/dev/null; sleep 1
cat /ep/live/score_$traj.json
