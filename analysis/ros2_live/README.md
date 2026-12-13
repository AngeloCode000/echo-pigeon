# Live ROS 2 Humble check (Docker)

Run 2026-12-12 in `ros:humble-ros-base` (Docker Hub), host networking, pyserial 3.5 added from PyPI.

    docker run -d --name ep-humble --network host -v <copy-of-repo>:/ep ros:humble-ros-base sleep infinity
    # copy ros2_ws to /ep/ws, then:
    docker exec ep-humble bash -lc 'source /opt/ros/humble/setup.bash && cd /ep/ws && colcon build && colcon test'
    docker exec ep-humble bash /ep/run_live.sh figure_eight 60 11
    docker exec ep-humble bash /ep/run_live.sh circle 60 12

`run_live.sh` starts `radar_bringup sim.launch.py rviz:=false` and `live_monitor.py`
scores /tracks against /radar/ground_truth (match within 1.5 m; "stray" = a track more than 3 m from truth).
Each run uses its own ROS_DOMAIN_ID so a leftover pipeline can't mix in.

Results: `results/`. colcon test: 103 tests, 95 pass, 6 skipped (template copyright tests),
2 failures = radar_interfaces xmllint, which can't download the package.xml schema from this sandbox.

## Scored summary per launch

`logger_node` now also records `radar/ground_truth` (`ground_truth.csv`) and
`radar/detections_filtered` (`detections_filtered.csv`), and when the launch stops
(Ctrl+C) it scores the run with `data_logger.scoring` and writes `summary.json` into
the run directory: coverage, RMSE, NEES, ID switches/min, duplicate frames, false
tracks/min and GOSPA. To rescore a run directory offline:

    ros2 run data_logger score_run ~/echo_pigeon_logs/run_YYYYmmdd_HHMMSS

Hardware runs have no ground truth; their summary holds the track counts only.
`run_live.sh` copies the logger's summary to `/ep/live/summary_<trajectory>.json`.

## Scenario suite

    python3 -m pytest analysis/tests -q            # 5 seeds x 30 s, about 30 s
    SCENARIO_SEEDS=20 SCENARIO_DURATION=60 python3 -m pytest analysis/tests -q
    ECHO_PIGEON_SRC=<checkout of main>/ros2_ws/src python3 -m pytest analysis/tests -q

The suite runs harness scenarios with the tracker settings from `radar_bringup`'s
param files and checks pass limits (A0: no duplicates, NEES 2 to 4.5, and so on).

## Frame timing and raw capture without hardware

`fake_board.py` makes two pseudo-terminals that act like the board's CLI and data
UARTs: it answers the config commands, then streams TLV frames of a circling target
with USB-like delivery (15 ms latency, exponential jitter, 5% stalls, 2% dropped
frames) and writes the true acquisition time of every frame to a truth CSV.

    docker exec ep-humble bash /ep/run_fake_board.sh 40 21

That runs the real driver (`hardware.launch.py`) against it with a raw capture,
replays the capture with `replay.launch.py stamp_mode:=recorded`, and runs
`check_frame_timing.py`. Result 2026-12-13 (`results/fake_board_check.json`):
stamps within 2.8 ms of true acquisition (mean -0.6 ms) where PC receipt times
were up to 328 ms off; 5 of 5 dropped frames counted; the replay logged the same
detections, frame timing and tracks as the live run, row for row.

Live sim regression with these changes: `results/score_*_timing.json` (figure
eight coverage 0.998, RMSE 0.137 m; circle 1.0, 0.136 m). Harness timing scenarios:
`../results/frame_clock_K_20seeds_60s.txt`.
