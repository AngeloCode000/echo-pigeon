#!/bin/bash
# usage: run_fake_board.sh <seconds> [domain_id]
# Live driver against fake_board.py (no hardware), with a raw capture, then
# the capture replayed through replay.launch.py with its original stamps.
source /opt/ros/humble/setup.bash
source /ep/ws/install/setup.bash
dur=$1; export ROS_DOMAIN_ID=${2:-21}
out=/ep/live/fake_board; rm -rf $out; mkdir -p $out/raw $out/logs_live $out/logs_replay
set -m
python3 /ep/fake_board.py --duration $dur --truth $out/truth.csv > $out/board.log 2>&1 &
BPID=$!
sleep 1
ros2 launch radar_bringup hardware.launch.py rviz:=false \
    cli_port:=/tmp/fake_radar_cli data_port:=/tmp/fake_radar_data \
    raw_capture_dir:=$out/raw > $out/launch_live.log 2>&1 &
LPID=$!
wait $BPID
sleep 1
kill -INT $LPID
for _ in $(seq 30); do kill -0 $LPID 2>/dev/null || break; sleep 0.5; done
pkill -9 -f "_node|static_transform_publisher|ros2 launch" 2>/dev/null; sleep 1
live=$(ls -d ~/echo_pigeon_logs/run_* | tail -1)
mv "$live" $out/logs_live/
live=$(ls -d $out/logs_live/run_* | tail -1)
raw=$(ls $out/raw/*.epraw | tail -1)
ros2 run ti_radar_driver raw_info "$raw" > $out/raw_info.txt

timeout -s INT 120 ros2 launch radar_bringup replay.launch.py rviz:=false raw_file:=$raw \
    stamp_mode:=recorded > $out/launch_replay.log 2>&1
replay=$(ls -d ~/echo_pigeon_logs/run_* | tail -1)
mv "$replay" $out/logs_replay/
replay=$(ls -d $out/logs_replay/run_* | tail -1)
python3 /ep/check_frame_timing.py "$live" $out/truth.csv --replay "$replay" \
    > $out/check.json
cat $out/raw_info.txt $out/check.json
echo "live summary:"; cat "$live/summary.json"
echo "replay summary:"; cat "$replay/summary.json"
