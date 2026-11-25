#!/usr/bin/env python3
"""Colour-blob target detector: /image_raw -> /target_position + annotated image.

Publishes
---------
/target_position   geometry_msgs/Point   x,y = pixel centroid, z = blob area
/detection/image   sensor_msgs/Image     the frame with the detection drawn on
                                         (topic name via debug_image_topic)

IMPORTANT: this node never calls cv2.imshow. The robot runs Ubuntu Server
(headless); opening a GUI window would throw and kill the node. The annotated
result is published as a normal image topic, which you view in Foxglove/RViz
from your Windows machine.

Tuning: the HSV thresholds below detect a RED object. Change hsv_low/hsv_high
for a different colour. Use the /detection/image topic to see what the mask
actually caught, then adjust.
"""
import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import Image


class TargetDetectorNode(Node):
    def __init__(self):
        super().__init__('target_detector_node')

        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('debug_image_topic', '/detection/image')
        self.declare_parameter('publish_debug_image', True)
        # HSV bounds for red. OpenCV hue is 0..179.
        # Red wraps around 0, so the default range covers 0-10 AND 170-179.
        self.declare_parameter('hsv_low', [0, 120, 70])
        self.declare_parameter('hsv_high', [10, 255, 255])
        self.declare_parameter('wrap_hsv_low', [170, 120, 70])
        self.declare_parameter('wrap_hsv_high', [180, 255, 255])
        self.declare_parameter('min_area', 500.0)

        image_topic = self.get_parameter('image_topic').value
        debug_topic = self.get_parameter('debug_image_topic').value
        self.publish_debug = bool(self.get_parameter('publish_debug_image').value)
        self.hsv_low = tuple(int(v) for v in self.get_parameter('hsv_low').value)
        self.hsv_high = tuple(int(v) for v in self.get_parameter('hsv_high').value)
        self.wrap_low = tuple(int(v) for v in self.get_parameter('wrap_hsv_low').value)
        self.wrap_high = tuple(int(v) for v in self.get_parameter('wrap_hsv_high').value)
        self.min_area = float(self.get_parameter('min_area').value)

        self.bridge = CvBridge()
        self.create_subscription(Image, image_topic, self.on_image, 10)
        self.pub = self.create_publisher(Point, '/target_position', 10)
        self.debug_pub = None
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, debug_topic, 10)

        self._n = 0
        self._hits = 0
        self.get_logger().info(
            f'Target detector on {image_topic}; '
            f'HSV {self.hsv_low}-{self.hsv_high} (+wrap {self.wrap_low}-{self.wrap_high})')

    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as exc:
            self.get_logger().error(f'cv_bridge failed: {exc}')
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)
        # Red straddles the hue wrap point, so OR in the upper band.
        mask |= cv2.inRange(hsv, self.wrap_low, self.wrap_high)

        # Clean up speckle before measuring, otherwise sensor noise inflates area.
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        self._n += 1
        anno = frame.copy()

        # IMPORTANT: cv2.moments()['m00'] is the SUM OF INTENSITIES, not a pixel
        # count. On a binary (0/255) mask it therefore returns 255 * area, which
        # would make min_area effectively 255x more sensitive than intended and
        # inflate the reported area. Centroid (m10/m00) is unaffected because
        # both terms scale equally - which is why x/y looked right while z was
        # wildly wrong.
        area_px = cv2.countNonZero(mask)
        m = cv2.moments(mask)

        if area_px >= self.min_area:
            self._hits += 1
            cx = m['m10'] / m['m00'] if m['m00'] > 0 else 0.0
            cy = m['m01'] / m['m00'] if m['m00'] > 0 else 0.0

            p = Point()
            p.x = float(cx)
            p.y = float(cy)
            p.z = float(area_px)   # area in pixels: crude proximity proxy
            self.pub.publish(p)

            # Draw the bounding box + centroid so the debug image is readable.
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                c = max(contours, key=cv2.contourArea)
                x, y, w, h = cv2.boundingRect(c)
                cv2.rectangle(anno, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(anno, (int(cx), int(cy)), 6, (0, 0, 255), -1)
            cv2.putText(anno, f'target ({int(cx)},{int(cy)}) area={area_px}',
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            cv2.putText(anno, 'no target', (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        # Log at ~1 Hz rather than per frame.
        if self._n % 30 == 0:
            self.get_logger().info(
                f'frames={self._n} detections={self._hits}')

        if self.debug_pub is not None:
            try:
                out = self.bridge.cv2_to_imgmsg(anno, encoding='bgr8')
            except Exception as exc:
                self.get_logger().error(f'debug encode failed: {exc}')
                return
            out.header = msg.header
            self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TargetDetectorNode()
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
