#!/usr/bin/env python3
"""Mapping bringup: RPLIDAR A1 + slam_toolbox (online async).

Requires:
  - RPLIDAR running (`ros2 launch robot_bringup lidar.launch.py`)
  - odom -> base_link TF (either from robot_base_node or a static/dummy publisher)
  - base_link -> laser_frame TF (provided by static_transform_publisher below)

    ros2 launch robot_bringup mapping.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    slam_params = os.path.expanduser('~/ros2_ws/config/slam_params.yaml')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch', 'online_async_launch.py')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': slam_params,
                'use_sim_time': 'false',
            }.items(),
        ),
    ])