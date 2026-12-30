#!/usr/bin/env python3
"""Lightweight native V4L2 MJPEG passthrough ROS 2 publisher for OBSBOT Meet SE.

Reads hardware-encoded MJPEG frames directly from V4L2 (CAP_PROP_CONVERT_RGB=0)
and publishes /obsbot/image_raw/compressed + /obsbot/camera_info with zero JPEG
decoding or re-encoding on CPU.
"""

import argparse
import os
from pathlib import Path
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

cv2.setNumThreads(1)

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from obsbot_perception import load_camera_calibration  # noqa: E402

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def build_camera_info_msg(calib_path: str | None, frame_id: str, width: int, height: int) -> CameraInfo:
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width = width
    msg.height = height
    if calib_path and os.path.isfile(calib_path):
        c = load_camera_calibration(calib_path)
        msg.width = c.width
        msg.height = c.height
        msg.distortion_model = c.distortion_model
        msg.d = [float(x) for x in c.D.flatten()]
        msg.k = [float(x) for x in c.K.flatten()]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        p = [0.0] * 12
        p[0], p[2], p[5], p[6], p[10] = c.fx, c.cx, c.fy, c.cy, 1.0
        msg.p = p
    return msg


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--device", default="/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--frame-id", default="camera_optical_frame")
    parser.add_argument("--calib", default=str(SCRIPTS_DIR.parent / "calibration" / "obsbot_meet_se_720p.yaml"))
    args = parser.parse_args()

    real_dev = os.path.realpath(args.device)
    cap = cv2.VideoCapture(real_dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open V4L2 device {real_dev}")

    rclpy.init()
    node = Node("obsbot_v4l2_pub")
    img_pub = node.create_publisher(CompressedImage, "/obsbot/image_raw/compressed", SENSOR_QOS)
    info_pub = node.create_publisher(CameraInfo, "/obsbot/camera_info", SENSOR_QOS)
    info_template = build_camera_info_msg(args.calib, args.frame_id, args.width, args.height)

    try:
        while rclpy.ok():
            ok, buf = cap.read()
            if not ok or buf is None:
                time.sleep(0.005)
                continue
            stamp = node.get_clock().now().to_msg()
            msg = CompressedImage()
            msg.header.stamp = stamp
            msg.header.frame_id = args.frame_id
            msg.format = "jpeg"
            msg.data = bytes(buf.ravel())
            img_pub.publish(msg)

            info_template.header.stamp = stamp
            info_pub.publish(info_template)
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
