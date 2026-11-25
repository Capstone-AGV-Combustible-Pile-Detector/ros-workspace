#!/usr/bin/env python3
"""Motor UART bridge: /cmd_vel -> ESP32, ESP32 feedback -> /odom, /imu/data, TF.

Protocol:
  TX: *10,0.00,vx,vy,wz#
  RX: *mode,posX,posY,posZ,yaw_deg,velX,velY,velW#
      (legacy: *mode,posX,posY,yaw_deg,velX,velY#)
"""
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw_deg):
    """Yaw (degrees) -> quaternion (x, y, z, w)."""
    yaw_rad = math.radians(yaw_deg)
    return 0.0, 0.0, math.sin(yaw_rad * 0.5), math.cos(yaw_rad * 0.5)


class RobotBaseNode(Node):
    def __init__(self):
        super().__init__('robot_base_node')

        # Parameters (overridable with --ros-args -p name:=value)
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('cmd_timeout', 0.5)      # seconds
        self.declare_parameter('cmd_rate_hz', 20.0)     # Hz, TX rate to ESP32
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.cmd_rate_hz = self.get_parameter('cmd_rate_hz').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value

        # Command state (omni: vx, vy, wz)
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()
        self._timeout_warned = False

        # Serial. Failure is logged, not fatal; reader thread keeps retrying.
        self.ser = None
        self.serial_lock = threading.Lock()
        self.connect_serial()

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # RX thread (parses feedback from ESP32 + auto-reconnect)
        self.running = True
        self.rx_thread = threading.Thread(target=self.serial_reader_thread, daemon=True)
        self.rx_thread.start()

        # TX at fixed rate + watchdog
        self.cmd_timer = self.create_timer(1.0 / self.cmd_rate_hz, self.on_timer_send)
        self.watchdog = self.create_timer(0.1, self.on_timer_watchdog)

        self.get_logger().info('robot_base_node started.')

    # -- serial ------------------------------------------------------------
    def connect_serial(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.1)
            with self.serial_lock:
                self.ser = ser
            self.get_logger().info(f'Opened {self.port} at {self.baud} baud')
        except serial.SerialException as exc:
            with self.serial_lock:
                self.ser = None
            self.get_logger().warn(f'Could not open {self.port}: {exc}. Retrying in background...')

    def send(self, vx: float, vy: float, wz: float):
        """Write one command packet to the ESP32."""
        packet = f'*10,0.00,{vx:.3f},{vy:.3f},{wz:.3f}#\n'
        with self.serial_lock:
            if self.ser is None or not self.ser.is_open:
                return
            try:
                self.ser.write(packet.encode('ascii'))
            except (serial.SerialException, OSError) as exc:
                self.get_logger().error(f'UART write failed: {exc}')
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None  # reader thread will reconnect

    # -- command path ------------------------------------------------------
    def on_cmd_vel(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()
        self._timeout_warned = False

    def on_timer_send(self):
        self.send(self.vx, self.vy, self.wz)

    def on_timer_watchdog(self):
        """Zero the velocities if /cmd_vel goes quiet."""
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if age > self.cmd_timeout:
            if self.vx != 0.0 or self.vy != 0.0 or self.wz != 0.0:
                self.vx = self.vy = self.wz = 0.0
                self.send(0.0, 0.0, 0.0)
            if not self._timeout_warned:
                self._timeout_warned = True
                self.get_logger().warn('cmd_vel timeout - motors stopped.')

    # -- feedback path -----------------------------------------------------
    def serial_reader_thread(self):
        buffer = ''
        while self.running:
            with self.serial_lock:
                ser = self.ser
            if ser is None or not ser.is_open:
                time.sleep(1.0)
                if self.running:
                    self.connect_serial()
                continue

            try:
                line = ser.readline().decode('utf-8', errors='ignore')
            except Exception as exc:
                self.get_logger().warn(f'Serial read error: {exc}')
                with self.serial_lock:
                    try:
                        ser.close()
                    except Exception:
                        pass
                    if self.ser is ser:
                        self.ser = None
                time.sleep(0.5)
                continue

            if not line:
                continue
            buffer += line
            while True:
                start = buffer.find('*')
                if start == -1:
                    buffer = ''
                    break
                end = buffer.find('#', start)
                if end == -1:
                    buffer = buffer[start:]
                    break
                raw = buffer[start + 1:end]
                buffer = buffer[end + 1:]
                self.parse_odometry_packet(raw)

    def parse_odometry_packet(self, data_str: str):
        parts = data_str.split(',')
        if len(parts) < 6:
            return
        try:
            if len(parts) >= 8:
                pos_x = float(parts[1])
                pos_y = float(parts[2])
                pos_z = float(parts[3])
                yaw_deg = float(parts[4])
                vel_x = float(parts[5])
                vel_y = float(parts[6])
                vel_w = float(parts[7])  # rad/s
            else:
                pos_x = float(parts[1])
                pos_y = float(parts[2])
                pos_z = 0.0
                yaw_deg = float(parts[3])
                vel_x = float(parts[4])
                vel_y = float(parts[5])
                vel_w = 0.0
        except ValueError:
            return

        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = yaw_to_quaternion(yaw_deg)

        # Odometry
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = pos_x
        odom.pose.pose.position.y = pos_y
        odom.pose.pose.position.z = pos_z
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vel_x
        odom.twist.twist.linear.y = vel_y
        odom.twist.twist.angular.z = vel_w
        self.odom_pub.publish(odom)

        # IMU
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw
        imu.angular_velocity.z = vel_w
        self.imu_pub.publish(imu)

        # TF
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = pos_x
            t.transform.translation.y = pos_y
            t.transform.translation.z = pos_z
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

    def destroy_node(self):
        self.running = False
        # send() already guards against a port that never opened.
        self.send(0.0, 0.0, 0.0)
        with self.serial_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotBaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()