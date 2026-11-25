#!/usr/bin/env python3
"""LiDAR-only bringup for a Slamtec RPLIDAR A1.

Deliberately standalone: does NOT start motors, camera, or target detector.
The point is to get /scan correct before anything else is layered on top.

    ros2 launch robot_bringup lidar.launch.py

Then check the data with ./lidar_check.sh, or by hand:
    ros2 topic hz /scan
    ros2 topic echo /scan --once
    ros2 run tf2_tools view_frames

------------------------------------------------------------------------------
FOUR TRAPS, verified against the driver source (src/sllidar_node.cpp and
launch/sllidar_a1_launch.py) rather than guessed:
------------------------------------------------------------------------------
1. BAUD RATE. The upstream a1 launch file defaults serial_baudrate to 115200,
   but the C++ code's own comment says 1000000 /*256000*/
   //ros run for A1 A2, change to 256000 if A3 - so the launch file and the
   node disagree. Most A1 units want 115200. If the node logs
       Error, cannot bind to the specified serial port ...
   or times out getting device info, it is almost always this. Try 115200,
   then 256000, then 1000000.

2. FRAME ID. Upstream publishes frame_id='laser', but our TF tree and the
   README's Nav2 setup expect 'laser_frame'. Mismatch here surfaces later as
   a Nav2 "transform timeout" or a blank scan in RViz, so we set it to
   laser_frame to match bringup.launch.py.

3. scan_mode: the A1 launch file declares it but never passes it through. We
   omit it entirely - if it is empty the driver uses the device default, and
   passing a mode the firmware does not support makes the node log
   "scan mode ... is not supported by lidar" and abort.

4. angle_compensate is false in C++ but true in the a1 launch file. True
   re-bins readings onto a fixed even angular grid, which is what
   slam_toolbox and Nav2 costmaps want. We keep it true.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    angle_compensate = LaunchConfiguration('angle_compensate')
    inverted = LaunchConfiguration('inverted')
    use_static_tf = LaunchConfiguration('use_static_tf')

    args = [
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='RPLIDAR A1 device; prefer /dev/serial/by-id/...'),
        DeclareLaunchArgument(
            'serial_baudrate', default_value='115200',
            description='115200 for most A1; try 256000/1000000 if it will not bind'),
        DeclareLaunchArgument(
            'frame_id', default_value='laser_frame',
            description='Must match the TF child frame used by bringup.launch.py'),
        DeclareLaunchArgument(
            'angle_compensate', default_value='true',
            description='Re-bin scans to an even angular grid (recommended)'),
        DeclareLaunchArgument(
            'inverted', default_value='false',
            description='Flip scan direction'),
        DeclareLaunchArgument(
            'use_static_tf', default_value='false',
            description='Also publish base_link -> laser_frame (not needed for bare tests)'),
    ]

    lidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        # scan_mode deliberately omitted - see trap 3 above.
        parameters=[{
            'channel_type': 'serial',
            'serial_port': serial_port,
            'serial_baudrate': serial_baudrate,
            'frame_id': frame_id,
            'angle_compensate': angle_compensate,
            'inverted': inverted,
        }],
    )

    # Only needed once something consumes TF. A bare /scan listener does not
    # require it, but RViz will complain about a missing laser_frame without
    # either this or a robot_state_publisher.
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_laser',
        condition=IfCondition(use_static_tf),
        arguments=['--x', '0.10', '--y', '0.0', '--z', '0.15',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'base_link',
                   '--child-frame-id', 'laser_frame'],
    )

    return LaunchDescription(args + [lidar, static_tf])
