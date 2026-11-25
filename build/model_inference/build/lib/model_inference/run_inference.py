#!/usr/bin/env python3
"""ROS2 node: deteksi objek YOLOv11n (HEF dengan NMS on-chip) di Hailo.

Subscribe : /image_raw (sensor_msgs/Image)
Publish   : /yolo_image (sensor_msgs/Image) -> frame dengan kotak + label
            /yolo_detections (std_msgs/String) -> "label score x1 y1 x2 y2" per baris

Output NMS Hailo per kelas: [ymin, xmin, ymax, xmax, score], ternormalisasi 0..1
terhadap gambar input model (setelah letterbox).
"""
import contextlib
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from hailo_platform import (
    HEF, VDevice, HailoStreamInterface, InferVStreams,
    ConfigureParams, InputVStreamParams, OutputVStreamParams, FormatType,
)


def letterbox(img, w, h, pad_value=114):
    ih, iw = img.shape[:2]
    scale = min(w / iw, h / ih)
    nw, nh = int(round(iw * scale)), int(round(ih * scale))
    canvas = np.full((h, w, 3), pad_value, np.uint8)
    px, py = (w - nw) // 2, (h - nh) // 2
    canvas[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh))
    return canvas, scale, px, py


def color_for(class_id):
    rng = np.random.RandomState(class_id * 7 + 3)
    return tuple(int(c) for c in rng.randint(60, 255, 3))


class YoloV11nNode(Node):
    def __init__(self):
        super().__init__("yolov11n_hailo")

        self.declare_parameter("hef_path", "/home/capstone/download/yolov11n.hef")
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("labels_file", "")
        self.declare_parameter("conf", 0.25)

        hef_path = self.get_parameter("hef_path").value
        image_topic = self.get_parameter("image_topic").value
        self.conf = float(self.get_parameter("conf").value)

        self.labels = []
        lf = self.get_parameter("labels_file").value
        if lf and os.path.isfile(lf):
            with open(lf) as f:
                self.labels = [l.strip() for l in f if l.strip()]

        self.bridge = CvBridge()

        # Hailo: buka device & network group SEKALI, dipakai ulang tiap frame
        self._stack = contextlib.ExitStack()
        self.hef = HEF(hef_path)
        self.in_info = self.hef.get_input_vstream_infos()[0]
        self.out_info = self.hef.get_output_vstream_infos()[0]
        self.in_h, self.in_w, _ = self.in_info.shape

        if "NMS" not in str(self.out_info.format.order):
            raise RuntimeError(
                f"Output '{self.out_info.name}' not an NMS ({self.out_info.format.order}). "
                "Recompile models using 'hailomz' to get the NMS")

        target = self._stack.enter_context(VDevice())
        cfg = ConfigureParams.create_from_hef(self.hef, interface=HailoStreamInterface.PCIe)
        ng = target.configure(self.hef, cfg)[0]
        ng_params = ng.create_params()
        in_p = InputVStreamParams.make(ng, format_type=FormatType.UINT8)
        out_p = OutputVStreamParams.make(ng, format_type=FormatType.FLOAT32)
        self.pipeline = self._stack.enter_context(InferVStreams(ng, in_p, out_p))
        self._stack.enter_context(ng.activate(ng_params))

        # ROS I/O
        self.sub = self.create_subscription(Image, image_topic, self.on_image, 1)
        self.pub_img = self.create_publisher(Image, "/yolo_image", 1)
        self.pub_det = self.create_publisher(String, "/yolo_detections", 10)

        self.get_logger().info(
            f"Siap. input={self.in_info.name} {self.in_info.shape}, "
            f"output={self.out_info.format.order}, topic={image_topic}")

    # ------------------------------------------------------------------
    def detect(self, frame):
        h, w = frame.shape[:2]
        canvas, scale, px, py = letterbox(frame, self.in_w, self.in_h)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        batch = np.expand_dims(rgb, 0).astype(np.uint8)
        result = self.pipeline.infer({self.in_info.name: batch})
        per_class = result[self.out_info.name][0]  # batch ke-0

        dets = []
        for cid, arr in enumerate(per_class):
            arr = np.asarray(arr)
            if arr.size == 0:
                continue
            for ymin, xmin, ymax, xmax, score in arr.reshape(-1, 5):
                if score < self.conf:
                    continue
                x1 = (xmin * self.in_w - px) / scale
                y1 = (ymin * self.in_h - py) / scale
                x2 = (xmax * self.in_w - px) / scale
                y2 = (ymax * self.in_h - py) / scale
                x1, x2 = np.clip([x1, x2], 0, w - 1)
                y1, y2 = np.clip([y1, y2], 0, h - 1)
                if x2 > x1 and y2 > y1:
                    dets.append((int(x1), int(y1), int(x2), int(y2), float(score), cid))
        return dets

    def name_of(self, cid):
        return self.labels[cid] if cid < len(self.labels) else f"class{cid}"

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        dets = self.detect(frame)

        lines = []
        for x1, y1, x2, y2, score, cid in dets:
            name = self.name_of(cid)
            lines.append(f"{name} {score:.3f} {x1} {y1} {x2} {y2}")

            col = color_for(cid)
            text = f"{name} {score:.2f}"
            cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
            top = max(y1 - th - 6, 0)
            cv2.rectangle(frame, (x1, top), (x1 + tw + 4, top + th + 6), col, -1)
            cv2.putText(frame, text, (x1 + 2, top + th + 1),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2, cv2.LINE_AA)

        self.pub_det.publish(String(data="\n".join(lines)))

        out = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out.header = msg.header
        self.pub_img.publish(out)

    def destroy_node(self):
        self._stack.close()  # tutup pipeline, activation, dan VDevice
        super().destroy_node()


def main():
    rclpy.init()
    node = YoloV11nNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()