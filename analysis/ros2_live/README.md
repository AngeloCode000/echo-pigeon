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
