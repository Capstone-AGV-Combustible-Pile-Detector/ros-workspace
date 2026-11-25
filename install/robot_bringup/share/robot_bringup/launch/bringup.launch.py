#!/usr/bin/env python3
"""Bring up motors, LiDAR, camera, detector and the static TF chain.

TF tree this provides:
    odom -> base_link        (robot_base_node, dynamic)
    base_link -> laser_frame (static, below)
    base_link -> camera_link (static, below)

NOTE vs README: the README uses the old positional static_transform_publisher
args (x y z yaw pitch roll). On Humble+ that form is deprecated and warns; the
flag form (--x/--y/--z/--frame-id/--child-frame-id) is unambiguous, so use it.

Launch args let you point at the real devices without editing this file:
    ros2 launch robot_bringup bringup.launch.py motor_port:=/dev/ttyUSB0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    motor_port = LaunchConfiguration('motor_port')
    lidar_port = LaunchConfiguration('lidar_port')
    camera_dev = LaunchConfiguration('video_device')
    use_lidar = LaunchConfiguration('use_lidar')
    use_camera = LaunchConfiguration('use_camera')
    use_model = LaunchConfiguration('use_model')

    # Laser sits 10 cm forward of base_link centre, 15 cm up.
    laser_x = '0.10'
    laser_y = '0.0'
    laser_z = '0.15'
    # Camera sits 5 cm forward, 20 cm up.
    cam_x = '0.05'
    cam_y = '0.0'
    cam_z = '0.20'

    return LaunchDescription([
        DeclareLaunchArgument('motor_port', default_value='/dev/ttyUSB0',
                             description='Motor controller UART'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB1',
                             description='LiDAR UART'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0',
                             description='UVC camera device'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_model', default_value='false'),

        # --- motors / odometry -------------------------------------------
        Node(
            package='robot_base',
            executable='robot_base_node',
            name='robot_base_node',
            output='screen',
            parameters=[{'port': motor_port}],
        ),

        # --- ekf odom ----------------------------------------------------
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=['/home/capstone/ros2_ws/config/ekf_params.yaml'],
            # remappings=[('odometry/filtered', '/odom')]  # optional
        ),

        # --- static TF: base_link -> laser_frame -------------------------
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_laser',
            arguments=['--x', laser_x, '--y', laser_y, '--z', laser_z,
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'laser_frame'],
        ),

        # --- static TF: base_link -> camera_link -------------------------
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_camera',
            arguments=['--x', cam_x, '--y', cam_y, '--z', cam_z,
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'camera_link'],
        ),

        # --- camera ------------------------------------------------------
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera',
            output='screen',
            condition=IfCondition(use_camera),
            parameters=[{
                'video_device': camera_dev,
                'image_size': [640, 480],
            }],
        ),

        # --- target detector ---------------------------------------------
        # Node(
        #     package='robot_sensors',
        #     executable='target_detector_node',
        #     name='target_detector_node',
        #     output='screen',
        #     condition=IfCondition(use_camera),
        # ),

        # --- LiDAR -------------------------------------------------------
        # Driver name varies by model. Uncomment the one you own; the README
        # lists sllidar_ros2 / ydlidar_ros2_driver / ldlidar_stl_ros2.
        Node(
            package='ldlidar_ros2',
            executable='ldlidar_ros2_node',
            name='ldlidar_publisher_ld06',
            output='screen',
            condition=IfCondition(use_lidar),
            parameters=[
                {'product_name': 'LDLiDAR_LD06'},
                {'laser_scan_topic_name': 'scan'},
                {'point_cloud_2d_topic_name': 'pointcloud2d'},
                {'frame_id': 'laser_frame'},          # matches the static TF
                {'port_name': lidar_port},            # not hardcoded
                {'serial_baudrate': 230400},
                {'laser_scan_dir': True},
                {'enable_angle_crop_func': False},
                {'angle_crop_min': 135.0},
                {'angle_crop_max': 225.0},
                {'range_min': 0.02},
                {'range_max': 12.0},
            ],
        ),

        # --- Model Inference -----------------------------------------------
        Node(
            package='model_inference',
            executable='run_inference',
            name='arcface_r50',
            output='screen',
            condition=IfCondition(use_model),
            parameters=[
                {'hef_path': '/home/capstone/download/yolov11n-combustile_pile.hef'},
                {'image_topic' : '/image_raw'},
                {'labels_file' : 'combustile_pile'},
                {'conf' : 0.5}
            ]

        ),

        # --- foglove image transport -------------------------------------
        Node(
            package='image_transport',
            executable='republish',
            name='landmark_image_republish',
            arguments=['raw', 'compressed'],   # Humble/Iron syntax
            remappings=[
                ('in', "/yolo_image"),
                ('out/compressed', "/yolo_image" + '/compressed'),
            ],
            output='screen',
            condition=IfCondition(use_model),
        ),

        # --- foxglove bridge ---------------------------------------------
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'port': 8765,
                'send_buffer_limit': 10000000,
                'topic_whitelist': ['^(?!/image_raw$)(?!/detection/image$).*'],
            }],
            output='screen',
        ),
    ])
