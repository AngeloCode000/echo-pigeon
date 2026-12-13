"""Replay a raw capture through the hardware pipeline, no radar attached.

    ros2 launch radar_bringup replay.launch.py \\
        raw_file:=~/echo_pigeon_raw/raw_20261213_101500.epraw
    ros2 launch radar_bringup replay.launch.py raw_file:=<file> rate:=2.0 \\
        rviz:=false

The capture plays through the driver's own parsing and frame timing into
the preprocessor, tracker, visualizer and logger with the hardware
parameters. The launch stops when the capture ends, so the logger writes
its scored summary.json for the run.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('radar_bringup')
    params = os.path.join(share, 'config', 'hardware_params.yaml')
    rviz_config = os.path.join(share, 'rviz', 'echo_pigeon.rviz')

    replay = Node(
        package='ti_radar_driver', executable='raw_replay_node',
        parameters=[{
            'file': LaunchConfiguration('raw_file'),
            'rate': LaunchConfiguration('rate'),
            'stamp_mode': LaunchConfiguration('stamp_mode'),
        }])

    return LaunchDescription([
        DeclareLaunchArgument('raw_file',
                              description='.epraw capture to replay'),
        DeclareLaunchArgument('rate', default_value='1.0',
                              description='Playback speed (1.0 = real time)'),
        DeclareLaunchArgument('stamp_mode', default_value='shift',
                              description="'shift' (as if live now) or "
                                          "'recorded' (original stamps)"),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz'),

        replay,
        Node(package='radar_preprocessor', executable='preprocessor_node',
             parameters=[params]),
        Node(package='target_tracker', executable='tracker_node',
             parameters=[params]),
        Node(package='track_visualizer', executable='visualizer_node',
             parameters=[params]),
        Node(package='data_logger', executable='logger_node',
             parameters=[params]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'radar_link']),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('rviz'))),

        RegisterEventHandler(OnProcessExit(
            target_action=replay,
            on_exit=[EmitEvent(event=Shutdown(reason='capture finished'))])),
    ])
