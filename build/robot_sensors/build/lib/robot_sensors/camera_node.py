#!/usr/bin/env python3
"""Raw USB (UVC) camera -> /image_raw + /camera_info.

We do NOT use v4l2_camera here: this node needs only OpenCV (already present
via python3-opencv), so it works without installing extra ROS packages.

Publishes
---------
/image_raw              sensor_msgs/Image      encoding bgr8
/image_raw/compressed   sensor_msgs/CompressedImage  JPEG (see jpeg_quality)
/camera_info            sensor_msgs/CameraInfo (optional, see publish_camera_info)

The compressed topic exists because a raw 640x640 bgr8 frame is 1.23 MB; at
28-30 fps that is ~35 MB/s (~280 Mbit/s), which saturates a 2.4 GHz Wi-Fi
link (effective ~20 Mbit/s) and causes growing latency on ALL topics,
including /scan. A JPEG frame is typically 50-150 KB, i.e. 8-20x smaller.
Subscribe to /image_raw/compressed in Foxglove (it is supported natively);
the raw topic is only transmitted to clients that actually subscribe to it.

Output size
-----------
The camera's *capture* size (width/height) and the *published* size
(output_width/output_height) are independent. That matters because many UVC
cameras - including the Logitech C270 - have no 640x640 mode: requesting
640x640 silently returns 640x480. To guarantee a square output we capture at
a supported mode and fit the frame here.

fit_mode
--------
  letterbox : keep the whole field of view, pad the short dimension with black.
              Default. For 640x480 -> 640x640 this is pure padding (no
              resampling), so it costs almost nothing and does not distort.
  crop      : centre-crop to the target aspect, then scale up. Fills the frame
              but loses the left/right (or top/bottom) edges.
  stretch   : scale x and y independently. Fills the frame but distorts; the
              published intrinsics use separate fx/fy to stay consistent.

Set output_width=0 to disable fitting and publish the native capture size.

Frame rate
----------
The Logitech C270 (and UVC webcams generally) top out at **30 fps**; this model
enumerates 5/7.5/10/15/20/24/30 fps at every resolution, in both MJPG and YUYV.
There is no 60 fps mode - asking for one does not fail, the driver just clamps
to the nearest supported interval. 60 fps therefore needs different hardware
(a CSI camera via libcamera, or a USB3 camera that advertises 60 fps).

Getting the full 30 fps also depends on buffer_size (see that parameter):
V4L2 needs a few buffers to pipeline, and buffer_size=1 halves the rate.

Notes
-----
* CAP_V4L2 is used explicitly; the default backend on Linux can pick an
  unhelpful pixel format.
* Most cheap USB cameras deliver YUYV at 640x480 but only ~5 fps unless you
  ask for MJPG. Set fourcc:=MJPG for much higher frame rates.
* CameraInfo intrinsics are ESTIMATED from a horizontal-FOV guess unless you
  provide real calibration. See the publish_camera_info parameter.
"""
import math
import os
import glob

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')

        self.declare_parameter('device', '/dev/video0')
        # Capture (driver) size. Pick something the camera actually supports.
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        # Published size. 0 = publish native capture size, no fitting.
        self.declare_parameter('output_width', 640)
        self.declare_parameter('output_height', 640)
        self.declare_parameter('fit_mode', 'letterbox')
        self.declare_parameter('fps', 30.0)
        # V4L2 buffer count. This is NOT a minor tuning knob:
        #   measured on the C270, 640x480 MJPG, requesting 30 fps -> driver 30:
        #     BUFFERSIZE=1 ->  7.7 .. 12.3 fps   (starves the pipeline)
        #     BUFFERSIZE=4 -> 30.0 fps, consistently
        #     BUFFERSIZE=6 -> ~21 fps, 8 -> ~16 fps (stale-frame backlog)
        # Setting 1 to "always get a fresh frame" is a trap - it halves the rate.
        self.declare_parameter('buffer_size', 4)
        self.declare_parameter('fourcc', 'MJPG')   # '' to leave the default
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('publish_camera_info', True)
        self.declare_parameter('horizontal_fov', 1.08)  # rad, ~62 deg, ESTIMATE
        self.declare_parameter('log_fps', True)
        # JPEG-compressed mirror of the raw image, for bandwidth-limited
        # transports (Wi-Fi -> Foxglove). See the docstring for the numbers.
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('jpeg_quality', 70)  # 1-100; lower = smaller

        self.device = self.get_parameter('device').value
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.out_w = int(self.get_parameter('output_width').value)
        self.out_h = int(self.get_parameter('output_height').value)
        self.fit_mode = str(self.get_parameter('fit_mode').value).lower()
        self.fps = float(self.get_parameter('fps').value)
        self.buffer_size = int(self.get_parameter('buffer_size').value)
        fourcc = self.get_parameter('fourcc').value
        self.frame_id = self.get_parameter('frame_id').value
        image_topic = self.get_parameter('image_topic').value
        self.publish_info = bool(self.get_parameter('publish_camera_info').value)
        self.hfov = float(self.get_parameter('horizontal_fov').value)
        self.log_fps = bool(self.get_parameter('log_fps').value)
        self.publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        if self.fit_mode not in ('letterbox', 'crop', 'stretch'):
            self.get_logger().warn(
                f"fit_mode '{self.fit_mode}' unknown; using 'letterbox'")
            self.fit_mode = 'letterbox'
        # The C270 tops out at 30 fps. Warn once rather than silently clamping,
        # otherwise a requested 60 looks like it "worked".
        if self.fps > 30.0:
            self.get_logger().warn(
                f'fps={self.fps:g} requested, but UVC webcams like this one max '
                'out at 30 fps; the driver will clamp. See the node docstring.')
        if self.out_w <= 0 or self.out_h <= 0:
            self.out_w = 0
            self.out_h = 0

        # USB webcams renumber between boots and replugs (/dev/video0 can become
        # /dev/video1), which silently breaks a hard-coded path or - worse -
        # opens the WRONG node (see below). Resolve to a stable by-id symlink.
        self.device = self.resolve_device(self.device)

        self.cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error(
                f'Cannot open camera {self.device}. '
                'Check the device path and that you are in the "video" group.')
        else:
            if fourcc:
                # Must be a 4-char code; some drivers silently ignore this.
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.fps)
            # See the buffer_size parameter docs: 1 starves the pipeline and
            # roughly halves throughput. Only set it when explicitly asked.
            if self.buffer_size > 0:
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffer_size)

            aw = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            ah = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            if (aw, ah) != (self.width, self.height):
                self.get_logger().warn(
                    f'Camera does not support {self.width}x{self.height}; '
                    f'driver gave {aw}x{ah}. Capture size follows the driver.')
            self.cap_w, self.cap_h = aw, ah
            if self.out_w and (aw, ah) != (self.out_w, self.out_h):
                self.get_logger().info(
                    f'Fitting {aw}x{ah} -> {self.out_w}x{self.out_h} '
                    f'using fit_mode={self.fit_mode}')
            self.get_logger().info(
                f'Opened {self.device} at {aw}x{ah} '
                f'(fourcc={fourcc or "driver default"})')

        # Cached fit transform, recomputed only when the capture size changes.
        self._fit = None
        self._fit_src = None

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, image_topic, 10)
        self.compressed_pub = None
        if self.publish_compressed:
            self.compressed_pub = self.create_publisher(
                CompressedImage, image_topic + '/compressed', 10)
        self.info_pub = None
        if self.publish_info:
            self.info_pub = self.create_publisher(CameraInfo, '/camera_info', 10)

        # Capture rate. We poll on a timer instead of blocking in a VideoCapture
        # read loop so Ctrl-C stays responsive.
        self.timer = self.create_timer(1.0 / max(self.fps, 1.0), self.on_timer)
        self._warned_read = False
        self._warned_encode = False

        # FPS accounting.
        self._frames = 0
        self._t0 = self.get_clock().now()
        if self.log_fps:
            self.create_timer(5.0, self.report_fps)

        if self.compressed_pub is not None:
            self.get_logger().info(
                f'Publishing on {image_topic} and '
                f'{image_topic}/compressed (jpeg quality {self.jpeg_quality})')
        else:
            self.get_logger().info(f'Publishing on {image_topic}')

    # -- device resolution -------------------------------------------------
    def resolve_device(self, device):
        """Prefer a stable /dev/v4l/by-id path over a raw /dev/videoN.

        UVC cameras expose several nodes: on a Logitech C270, index0 carries the
        image stream and index1 is metadata. Enumeration order is not stable, so
        /dev/video0 may be either one after a replug. Opening the metadata node
        opens fine but never yields frames.
        """
        if os.path.exists(device):
            # If it is a real /dev/videoN, map it to its by-id name when we can,
            # purely for the log message.
            try:
                real = os.path.realpath(device)
                for cand in sorted(glob.glob('/dev/v4l/by-id/*-video-index0')):
                    if os.path.realpath(cand) == real:
                        self.get_logger().info(f'Using stable path {cand} for {device}')
                        return cand
            except OSError:
                pass
            return device

        # The configured path is gone. Fall back to the first USB camera's
        # image node, and say so loudly.
        cands = sorted(glob.glob('/dev/v4l/by-id/usb-*-video-index0'))
        if cands:
            chosen = cands[0]
            self.get_logger().warn(
                f'{device} does not exist; falling back to {chosen} '
                f'(-> {os.path.realpath(chosen)}). '
                f'Pass device:= to override.')
            return chosen

        self.get_logger().error(
            f'{device} does not exist and no USB camera was found under '
            '/dev/v4l/by-id/. Is it plugged in?')
        return device

    # -- fitting -----------------------------------------------------------
    def fit_frame(self, frame):
        """Resize/pad the frame to (out_w, out_h). Returns (frame, transform)."""
        h, w = frame.shape[:2]

        if not self.out_w:
            # No fitting: identity transform so intrinsics are unscaled.
            return frame, (1.0, 1.0, 1.0, 0.0, 0.0)

        if self._fit is not None and self._fit_src == (w, h):
            scale, sx, sy, pad_x, pad_y = self._fit
            return self._apply_fit(frame, scale, sx, sy, pad_x, pad_y), self._fit

        if self.fit_mode == 'stretch':
            sx, sy = self.out_w / w, self.out_h / h
            self._fit = (1.0, sx, sy, 0.0, 0.0)
        elif self.fit_mode == 'crop':
            # Centre-crop to the target aspect ratio, then scale uniformly.
            target_ar = self.out_w / self.out_h
            if w / h > target_ar:
                cw, ch = int(round(h * target_ar)), h
            else:
                cw, ch = w, int(round(w / target_ar))
            scale = self.out_w / cw
            pad_x = (w - cw) // 2
            pad_y = (h - ch) // 2
            self._fit = (scale, scale, scale, pad_x, pad_y)
        else:  # letterbox
            scale = min(self.out_w / w, self.out_h / h)
            nw, nh = int(round(w * scale)), int(round(h * scale))
            pad_x = (self.out_w - nw) // 2
            pad_y = (self.out_h - nh) // 2
            self._fit = (scale, scale, scale, pad_x, pad_y)

        self._fit_src = (w, h)
        scale, sx, sy, pad_x, pad_y = self._fit
        return self._apply_fit(frame, scale, sx, sy, pad_x, pad_y), self._fit

    def _apply_fit(self, frame, scale, sx, sy, pad_x, pad_y):
        h, w = frame.shape[:2]
        if self.fit_mode == 'crop':
            cw = min(w, int(round(self.out_w / sx)))
            ch = min(h, int(round(self.out_h / sy)))
            x0, y0 = (w - cw) // 2, (h - ch) // 2
            frame = frame[y0:y0 + ch, x0:x0 + cw]
            return cv2.resize(frame, (self.out_w, self.out_h),
                              interpolation=cv2.INTER_LINEAR)

        if self.fit_mode == 'stretch':
            return cv2.resize(frame, (self.out_w, self.out_h),
                              interpolation=cv2.INTER_LINEAR)

        # letterbox: resize preserving aspect, then pad to the exact size.
        nw, nh = int(round(w * scale)), int(round(h * scale))
        resized = cv2.resize(frame, (nw, nh),
                             interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else frame
        if (nw, nh) == (self.out_w, self.out_h):
            return resized
        canvas = np.zeros((self.out_h, self.out_w, frame.shape[2]), frame.dtype)
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
        return canvas

    # -- capture -----------------------------------------------------------
    def on_timer(self):
        if self.cap is None or not self.cap.isOpened():
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            # Do not spam: log once, then stay quiet.
            if not self._warned_read:
                self.get_logger().warn('Frame grab failed (device busy or unplugged?)')
                self._warned_read = True
            return
        self._warned_read = False

        frame, fmt = self.fit_frame(frame)
        self._frames += 1

        stamp = self.get_clock().now().to_msg()
        try:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'cv2_to_imgmsg failed: {exc}')
            return
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        self.image_pub.publish(msg)

        if self.compressed_pub is not None:
            ok, buf = cv2.imencode(
                '.jpg', frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                cmsg = CompressedImage()
                cmsg.header = msg.header
                cmsg.format = 'jpeg'
                cmsg.data = buf.tobytes()
                self.compressed_pub.publish(cmsg)
            elif not self._warned_encode:
                self.get_logger().warn(
                    'JPEG encode failed; compressed topic will be empty')
                self._warned_encode = True

        if self.info_pub is not None:
            self.info_pub.publish(self.make_camera_info(fmt, stamp))

    def make_camera_info(self, fmt, stamp):
        """Intrinsics for the PUBLISHED image, derived from a FOV estimate."""
        scale, sx, sy, pad_x, pad_y = fmt
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = self.out_w or self.cap_w
        info.height = self.out_h or self.cap_h

        # Base intrinsics for the CAPTURE image.
        w, h = self.cap_w, self.cap_h
        fx = (w / 2.0) / max(0.01, math.tan(self.hfov / 2.0))
        fy = fx
        cx, cy = w / 2.0, h / 2.0

        # Map through the fit transform: scale then translate by the pad offset.
        fx_o, fy_o = fx * sx, fy * sy
        cx_o = cx * sx + pad_x
        cy_o = cy * sy + pad_y

        info.k = [fx_o, 0.0, cx_o,
                  0.0, fy_o, cy_o,
                  0.0, 0.0, 1.0]
        info.p = [fx_o, 0.0, cx_o, 0.0,
                  0.0, fy_o, cy_o, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        return info

    def report_fps(self):
        now = self.get_clock().now()
        dt = (now - self._t0).nanoseconds / 1e9
        if dt <= 0:
            return
        fps = self._frames / dt
        self.get_logger().info(
            f'{self.out_w or self.cap_w}x{self.out_h or self.cap_h} '
            f'@ {fps:.1f} fps (capture {self.cap_w}x{self.cap_h})')
        self._frames = 0
        self._t0 = now

    def destroy_node(self):
        if getattr(self, 'cap', None) is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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
