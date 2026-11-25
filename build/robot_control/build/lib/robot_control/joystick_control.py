#!/usr/bin/env python3
"""UDP joystick receiver: publishes /joy and drives the robot via /cmd_vel."""
import json
import socket

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


def apply_deadzone(value: float, deadzone: float) -> float:
    """Zero inside the deadzone, rescale the rest so output still spans 0..1."""
    if abs(value) < deadzone:
        return 0.0
    sign = 1.0 if value > 0 else -1.0
    return sign * (abs(value) - deadzone) / (1.0 - deadzone)


class JoyUdpReceiver(Node):
    def __init__(self):
        super().__init__('joy_udp_receiver')

        # Network / topics
        self.declare_parameter('port', 5005)
        self.declare_parameter('topic', 'joy')
        self.declare_parameter('frame_id', 'joystick')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('packet_timeout', 0.5)   # s, stop if no packets

        # Drive mapping (check indexes with: ros2 topic echo /joy)
        self.declare_parameter('axis_x', 1)             # forward/back (left stick Y)
        self.declare_parameter('axis_y', 0)             # strafe (left stick X)
        self.declare_parameter('axis_w', 3)             # rotate (right stick X)
        self.declare_parameter('invert_x', True)        # stick up is usually -1
        self.declare_parameter('invert_y', True)        # left is usually -1, ROS +y is left
        self.declare_parameter('invert_w', True)        # left is usually -1, ROS +wz is CCW
        self.declare_parameter('deadzone', 0.1)

        # Speed limits
        self.declare_parameter('max_linear', 2)       # m/s
        self.declare_parameter('max_angular', 3)      # rad/s
        self.declare_parameter('turbo_scale', 2.0)      # multiplier while turbo held

        # Buttons (-1 disables). Hold enable_button to move.
        self.declare_parameter('enable_button', 10)      # LB
        self.declare_parameter('turbo_button', 5)       # RB

        port = int(self.get_parameter('port').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.packet_timeout = float(self.get_parameter('packet_timeout').value)

        self.pub = self.create_publisher(Joy, self.get_parameter('topic').value, 10)
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', port))
        self.sock.setblocking(False)

        self.last_packet_time = self.get_clock().now()
        self.stopped = True  # True once a zero Twist has been sent

        # Poll the socket often; the publish rate follows the sender's rate
        self.create_timer(0.002, self.poll)
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(f'Listening for joystick data on UDP port {port}')

    # -- helpers -----------------------------------------------------------
    def _p(self, name):
        return self.get_parameter(name).value

    @staticmethod
    def _get(lst, idx, default=0.0):
        return lst[idx] if 0 <= idx < len(lst) else default

    def publish_stop(self):
        self.cmd_pub.publish(Twist())
        self.stopped = True

    def publish_drive(self, axes, buttons):
        enable_btn = int(self._p('enable_button'))
        turbo_btn = int(self._p('turbo_button'))

        # Deadman: must hold enable button (if configured)
        if enable_btn >= 0 and not self._get(buttons, enable_btn, 0):
            if not self.stopped:
                self.publish_stop()
            return

        dz = float(self._p('deadzone'))
        x = apply_deadzone(float(self._get(axes, int(self._p('axis_x')))), dz)
        y = apply_deadzone(float(self._get(axes, int(self._p('axis_y')))), dz)
        w = apply_deadzone(float(self._get(axes, int(self._p('axis_w')))), dz)

        if self._p('invert_x'):
            x = -x
        if self._p('invert_y'):
            y = -y
        if self._p('invert_w'):
            w = -w

        scale = 1.0
        if turbo_btn >= 0 and self._get(buttons, turbo_btn, 0):
            scale = float(self._p('turbo_scale'))

        max_lin = float(self._p('max_linear')) * scale
        max_ang = float(self._p('max_angular')) * scale

        twist = Twist()
        twist.linear.x = x * max_lin
        twist.linear.y = y * max_lin
        twist.angular.z = w * max_ang
        self.cmd_pub.publish(twist)
        self.stopped = (x == 0.0 and y == 0.0 and w == 0.0)

    # -- main loop ---------------------------------------------------------
    def poll(self):
        # Drain the socket and keep only the newest packet
        latest = None
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
                latest = data
            except BlockingIOError:
                break

        if latest is None:
            return

        try:
            d = json.loads(latest.decode('utf-8'))
        except (ValueError, UnicodeDecodeError):
            self.get_logger().warn('Received malformed packet, skipping')
            return

        self.last_packet_time = self.get_clock().now()

        axes = [float(a) for a in d.get('axes', [])]
        buttons = [int(b) for b in d.get('buttons', [])]

        msg = Joy()
        msg.header.stamp = self.last_packet_time.to_msg()
        msg.header.frame_id = self.frame_id
        msg.axes = list(axes)
        msg.buttons = buttons

        # sensor_msgs/Joy has no hat field, so D-pad values are appended to axes
        for hat_x, hat_y in d.get('hats', []):
            msg.axes.extend([float(hat_x), float(hat_y)])

        self.pub.publish(msg)

        # Drive uses only the original stick axes (hats are appended after them)
        self.publish_drive(axes, buttons)

    def watchdog(self):
        """No packets (Wi-Fi loss, sender closed) -> stop the robot."""
        age = (self.get_clock().now() - self.last_packet_time).nanoseconds / 1e9
        if age > self.packet_timeout and not self.stopped:
            self.publish_stop()
            self.get_logger().warn('Joystick packets timed out - robot stopped.')

    def destroy_node(self):
        try:
            self.publish_stop()
        except Exception:
            pass
        self.sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = JoyUdpReceiver()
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