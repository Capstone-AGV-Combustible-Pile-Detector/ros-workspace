#!/usr/bin/env python3
"""LiDAR bringup for the LDROBOT LD06 (2D ToF lidar).

This REPLACES the old RPLIDAR A1 setup (lidar.launch.py, which uses
sllidar_ros2). The LD06 speaks LDROBOT's own protocol, NOT the RPLIDAR
protocol, so it needs the ldlidar_ros2 driver (src/ldlidar_ros2), not
sllidar_ros2. Running lidar.launch.py against an LD06 will not work.

    ros2 launch robot_bringup lidar_ld06.launch.py
    ros2 launch robot_bringup lidar_ld06.launch.py serial_port:=/dev/ttyUSB1

Then check the data:
    ros2 topic hz /scan
    ros2 topic echo /scan --once
    ros2 run tf2_tools view_frames

View from Windows: run the Foxglove bridge and subscribe to /scan.

------------------------------------------------------------------------------
KEY DIFFERENCES FROM THE OLD RPLIDAR A1 (lidar.launch.py):
------------------------------------------------------------------------------
1. DRIVER. ldlidar_ros2 (LDROBOT), not sllidar_ros2 (Slamtec). The LD06 is a
   ToF lidar (4.5 kHz sample, ~10 Hz, 12 m); the A1 was triangulation
   (8 kHz, 5.5 Hz). Different wire protocol -> different driver.

2. BAUD RATE. The LD06's default is 230400 (the A1 was 115200). If the node
   logs "ldlidar serial connect is fail" or "communication is abnormal", try
   serial_baudrate:=115200 - some LD06 units ship at 115200.

3. FRAME ID. The official driver defaults to frame_id='base_laser', but our TF
   tree and the README use 'laser_frame', so we set it to laser_frame here to
   stay consistent with bringup.launch.py / mapping.launch.py.

4. TOPICS. /scan (LaserScan) as before, plus /pointcloud2d (PointCloud).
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
    use_static_tf = LaunchConfiguration('use_static_tf')

    args = [
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='LD06 USB-serial device; prefer /dev/serial/by-id/...'),
        DeclareLaunchArgument(
            'serial_baudrate', default_value='230400',
            description='LD06 default is 230400; try 115200 if it will not connect'),
        DeclareLaunchArgument(
            'frame_id', default_value='laser_frame',
            description='Must match the TF child frame used by bringup.launch.py'),
        DeclareLaunchArgument(
            'use_static_tf', default_value='true',
            description='Also publish base_link -> laser_frame (needed for mapping)'),
    ]

    lidar = Node(
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='ldlidar_publisher_ld06',
        output='screen',
        parameters=[{
            'product_name': 'LDLiDAR_LD06',
            'laser_scan_topic_name': 'scan',
            'point_cloud_2d_topic_name': 'pointcloud2d',
            'frame_id': frame_id,
            'port_name': serial_port,
            'serial_baudrate': serial_baudrate,
            'laser_scan_dir': True,
            'enable_angle_crop_func': False,
            'angle_crop_min': 135.0,
            'angle_crop_max': 225.0,
            'range_min': 0.02,
            'range_max': 12.0,
        }],
    )

    # base_link -> laser_frame, matching the LD06's mounting height (~0.18 m).
    # The child frame follows the frame_id argument so the TF and the scan
    # header always agree.
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_laser',
        condition=IfCondition(use_static_tf),
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.18',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'base_link',
                   '--child-frame-id', frame_id],
    )

    return LaunchDescription(args + [lidar, static_tf])
