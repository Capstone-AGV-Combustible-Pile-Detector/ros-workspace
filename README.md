# ROS 2 Robot Workspace

ROS 2 (Jazzy) workspace for a mobile robot: ESP32 motor base, LD06 2D LiDAR, UVC camera,
Hailo-8 AI accelerator, and a UDP joystick. Includes SLAM (slam_toolbox), EKF odometry,
Nav2 configuration, and YOLOv11n object detection on Hailo.

The robot runs **headless** (Ubuntu Server on a Raspberry Pi 5, aarch64). All visual
output is published as ROS topics and viewed remotely with the **Foxglove** web client.

## Hardware

| Component | Interface | Notes |
|---|---|---|
| ESP32 motor controller | UART (default `/dev/ttyUSB0`, 115200 baud) | Omnidirectional drive: `vx`, `vy`, `wz` |
| LD06 2D ToF LiDAR (LDROBOT) | UART (default `/dev/ttyUSB1`, 230400 baud) | ~10 Hz, 12 m range; replaced the older RPLIDAR A1 |
| UVC camera (e.g. Logitech C270) | USB (`/dev/video*`) | Max 30 fps; MJPG for full rate |
| Hailo-8l | PCIe (M.2) | Runs YOLOv11n `.hef` models with on-chip NMS |
| Joystick (e.g. Xbox controller) | UDP, JSON packets on port **5005** | Sent from a Windows/PC app |

## Repository layout

```
ros2_ws/
├── config/
│   ├── ekf_params.yaml        # EKF: fuses /wheel/odom + /imu/data
│   ├── nav2_params.yaml       # Nav2 (DWB, costmaps, A*, behaviors, docking)
│   └── slam_params.yaml       # slam_toolbox online-async mapping
├── src/
│   ├── robot_base/            # UART bridge: /cmd_vel -> ESP32, feedback -> /wheel/odom, /imu/data, TF
│   ├── robot_control/         # UDP joystick receiver: /joy + /cmd_vel (with deadman + watchdog)
│   ├── robot_sensors/         # camera_node (UVC) + target_detector_node (colour blob)
│   ├── model_inference/       # YOLOv11n on Hailo (run_inference)
│   ├── robot_bringup/         # Launch files: bringup, camera, lidar, lidar_ld06, mapping
│   ├── ldlidar_ros2/          # LDROBOT driver (LD06) — vendored
│   └── sllidar_ros2/          # Slamtec driver (RPLIDAR A1, legacy) — vendored
├── .venv/                     # Python 3.12 venv with hailort 4.24 + hailo_platform
├── build/  install/  log/     # colcon artifacts
└── hailort.log                # Hailo runtime log
```

## Prerequisites

- ROS 2 Jazzy
- Python 3.12 venv with the Hailo stack (already in `.venv/`):
  `hailort`, `hailo_platform`, `hailo_tutorials`, `numpy`
- System packages: `ros-humble-*` equivalents for Jazzy — `robot-localization`,
  `slam-toolbox`, `nav2`, `foxglove-bridge`, `cv-bridge`, `python3-opencv`, `python3-serial`
- The Hailo-8 module visible at `0000:01:00.0` (check with `hailort/` tools, e.g. `hailo_dma` / `hailo_admin`)
- The compiled model `.hef` (with NMS output) — see `model_inference` below

## Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Running

### Full bringup (motors + LiDAR + camera + TF + Foxglove)

```bash
ros2 launch robot_bringup bringup.launch.py
# with explicit devices:
ros2 launch robot_bringup bringup.launch.py \
    motor_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1 video_device:=/dev/video0
```

Launch arguments: `motor_port`, `lidar_port`, `video_device`,
`use_lidar:=true|false`, `use_camera:=true|false`, `use_model:=true|false`.

### LiDAR only (LD06)

```bash
ros2 launch robot_bringup lidar_ld06.launch.py
ros2 launch robot_bringup lidar_ld06.launch.py serial_port:=/dev/ttyUSB1
```

Verify: `ros2 topic hz /scan`, `ros2 topic echo /scan --once`,
`ros2 run tf2_tools view_frames`.

> The legacy `lidar.launch.py` is for the RPLIDAR A1 (`sllidar_ros2`). The LD06 uses a
> different wire protocol — `lidar.launch.py` will **not** work with it.

### Camera only

```bash
ros2 launch robot_bringup camera.launch.py
ros2 launch robot_bringup camera.launch.py device:=/dev/video1 use_detector:=true
```

Publishes `/image_raw` (+ `/image_raw/compressed` JPEG) and, with `use_detector:=true`,
the red-blob detector: `/target_position` and `/detection/image`.

### Joystick (manual drive)

`joystick.launch.py` is currently empty; run the node directly:

```bash
ros2 run robot_control joystick_control
# or with parameters:
ros2 run robot_control joystick_control --ros-args -p port:=5005 -p enable_button:=10
```

The robot only moves while the **enable button** (default LB, index 10) is held
(deadman switch). Turbo (default RB) multiplies speed by `turbo_scale`. If packets
stop arriving for `packet_timeout` (0.5 s), the robot stops.

### Mapping (slam_toolbox)

```bash
# terminal 1
ros2 launch robot_bringup lidar_ld06.launch.py
# terminal 2
ros2 launch robot_bringup mapping.launch.py
```

The map is saved with `ros2 run nav2_map_server map_saver_cli -f ~/map`.
Parameters live in `config/slam_params.yaml` (note: `mapping.launch.py` references
`~/ros2_ws/config/slam_params.yaml` by absolute path).

### Object detection on Hailo

```bash
source .venv/bin/activate        # hailort must be importable
ros2 run model_inference run_inference --ros-args \
    -p hef_path:=/path/to/model.hef \
    -p image_topic:=/image_raw \
    -p labels_file:=/path/to/labels.txt \
    -p conf:=0.5
```

Or via bringup with `use_model:=true` (currently points at
`/home/capstone/download/yolov11n-combustile_pile.hef`).
Publishes `/yolo_image` (annotated frame) and `/yolo_detections`
(one `label score x1 y1 x2 y2` per line).

### Remote viewing (Foxglove)

`bringup.launch.py` starts `foxglove_bridge` on port **8765** (raw image topics are
whitelisted out; subscribe to `/image_raw/compressed` instead — raw 640×640 at 30 fps
would saturate a 2.4 GHz Wi-Fi link). Open <http://<robot-ip>:8765> in a browser.

## Topics

| Topic | Type | Publisher |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | joystick / Nav2 (consumed by `robot_base_node`) |
| `/wheel/odom` | `nav_msgs/Odometry` | `robot_base_node` (ESP32 feedback) |
| `/imu/data` | `sensor_msgs/Imu` | `robot_base_node` (yaw + yaw rate) |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF (see note below) |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver (`laser_frame`) |
| `/pointcloud2d` | `sensor_msgs/PointCloud` | LD06 driver |
| `/image_raw` | `sensor_msgs/Image` | `camera_node` |
| `/image_raw/compressed` | `sensor_msgs/CompressedImage` | `camera_node` (JPEG q=70) |
| `/camera_info` | `sensor_msgs/CameraInfo` | `camera_node` (estimated intrinsics) |
| `/target_position` | `geometry_msgs/Point` | `target_detector_node` (x,y = centroid, z = area px) |
| `/detection/image` | `sensor_msgs/Image` | `target_detector_node` (annotated) |
| `/yolo_image` | `sensor_msgs/Image` | `run_inference` (annotated) |
| `/yolo_detections` | `std_msgs/String` | `run_inference` |
| `/joy` | `sensor_msgs/Joy` | `joystick_control` |

## TF tree

```
map ── odom ── base_link ──┬── laser_frame   (static: x 0.10, z 0.15 in bringup;
                            │                              x 0.00, z 0.18 in lidar_ld06)
                            └── camera_link   (static: x 0.05, z 0.20)
```

- `map → odom`: slam_toolbox (mapping)
- `odom → base_link`: `robot_base_node` (and/or the EKF, which also publishes TF)
- `imu_link`: frame of `/imu/data`

## Notes & gotchas

- **EKF output topic.** The EKF publishes `/odometry/filtered` by default, but
  `nav2_params.yaml` expects `/odom`. Remap if you use Nav2, e.g.
  `remappings=[('odometry/filtered', '/odom')]` in the EKF node (commented in
  `bringup.launch.py`).
- **LiDAR baud rate.** LD06 default is 230400; some units ship at 115200
  (`serial_baudrate:=115200`). RPLIDAR A1 is 115200 (try 256000/1000000 if it won't bind).
- **Frame ID.** Both LiDAR launches set `frame_id:=laser_frame` to match the TF tree.
  The upstream drivers default to `laser` / `base_laser` — don't "fix" this.
- **Camera device node.** UVC cameras renumber between boots; `camera_node` resolves
  `/dev/v4l/by-id/...` automatically. If it opens the metadata node (no frames),
  pass `device:=/dev/video1`.
- **Camera FPS.** UVC webcams top out at 30 fps; `buffer_size:=4` is required for the
  full rate (1 halves it). Requesting 60 fps is silently clamped.
- **Hailo.** The HEF must have an NMS output (compile with `hailomz`); the node
  raises `RuntimeError` otherwise. `hailort.log` in the workspace root is the Hailo
  runtime log.
- **Joystick axis mapping.** Defaults assume an Xbox-style controller
  (axis 1 = forward, 0 = strafe, 3 = rotate, all inverted). Check with
  `ros2 topic echo /joy` and override with `axis_x`/`axis_y`/`axis_w`.
