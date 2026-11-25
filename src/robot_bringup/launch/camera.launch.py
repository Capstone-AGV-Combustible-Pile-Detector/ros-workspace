#!/usr/bin/env python3
"""Camera-only bringup: raw camera + target detection result.

    ros2 launch robot_bringup camera.launch.py
    ros2 launch robot_bringup camera.launch.py device:=/dev/video1

Starts
------
camera_node          raw frames      -> /image_raw, /camera_info
target_detector_node detection       -> /target_position, /detection/image

Viewing from Windows: run the Foxglove bridge and subscribe to /image_raw and
/detection/image. Do NOT expect cv2.imshow - this runs headless.

If the camera will not open, check `ls /dev/video*` and try device:=/dev/video1
(webcams often expose two nodes; only one carries the image stream).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device = LaunchConfiguration('device')
    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    output_width = LaunchConfiguration('output_width')
    output_height = LaunchConfiguration('output_height')
    fit_mode = LaunchConfiguration('fit_mode')
    fps = LaunchConfiguration('fps')
    buffer_size = LaunchConfiguration('buffer_size')
    fourcc = LaunchConfiguration('fourcc')
    use_detector = LaunchConfiguration('use_detector')

    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/video0',
                             description='UVC camera; auto-falls back to /dev/v4l/by-id'),
        DeclareLaunchArgument('width', default_value='640',
                             description='Capture width (driver mode)'),
        DeclareLaunchArgument('height', default_value='480',
                             description='Capture height (driver mode)'),
        DeclareLaunchArgument('output_width', default_value='640',
                             description='Published width; 0 = native'),
        DeclareLaunchArgument('output_height', default_value='640',
                             description='Published height; 0 = native'),
        DeclareLaunchArgument('fit_mode', default_value='letterbox',
                             description='letterbox | crop | stretch'),
        DeclareLaunchArgument('fps', default_value='30.0',
                             description='Capture rate. UVC webcams max out at 30.'),
        DeclareLaunchArgument('buffer_size', default_value='4',
                             description='V4L2 buffers; 4 gives full 30fps, 1 halves it'),
        DeclareLaunchArgument('fourcc', default_value='MJPG',
                             description="Pixel format; '' to use driver default"),
        DeclareLaunchArgument('use_detector', default_value='false',
                             description='Also run the target detector (costs CPU/fps)'),

        Node(
            package='robot_sensors',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[{
                'device': device,
                'width': width,
                'height': height,
                'output_width': output_width,
                'output_height': output_height,
                'fit_mode': fit_mode,
                'fps': fps,
                'buffer_size': buffer_size,
                'fourcc': fourcc,
                'frame_id': 'camera_link',
            }],
        ),

        Node(
            package='robot_sensors',
            executable='target_detector_node',
            name='target_detector_node',
            output='screen',
            condition=IfCondition(use_detector),
            parameters=[{
                'image_topic': '/image_raw',
                'debug_image_topic': '/detection/image',
                'publish_debug_image': True,
            }],
        ),

        # Static TF so the camera frame is connected to the robot tree.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_camera',
            arguments=['--x', '0.05', '--y', '0.0', '--z', '0.20',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'camera_link'],
        ),
    ])
