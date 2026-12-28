#!/usr/bin/env python3
"""Offline comparison between physical 2D LiDAR /scan and CamNav-style virtual camera scans from a ROS 2 bag."""

import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from obsbot_camnav_observer import (  # noqa: E402
    CameraGroundProjector,
    FloorColorModel,
    compare_virtual_vs_lidar_scan,
    extract_virtual_wall_points,
)


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("bag_dir", help="Path to recorded ROS 2 bag directory")
    parser.add_argument("--height-m", type=float, default=1.0)
    parser.add_argument("--mount-pitch-deg", type=float, default=-35.0)
    parser.add_argument("--fov-y-deg", type=float, default=65.0)
    args = parser.parse_args()

    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(args.bag_dir), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    type_map = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}

    floor = FloorColorModel()
    calibrated = False
    last_lidar = None
    errs = []
    frames_evaluated = 0

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in type_map:
            continue
        msg = deserialize_message(data, type_map[topic])
        if topic == "/scan":
            last_lidar = msg
        elif topic == "/obsbot/image_raw/compressed":
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            rgb = bgr[:, :, ::-1]
            if not calibrated:
                floor.fit_patch(rgb)
                calibrated = True
                continue
            if last_lidar is None:
                continue
            h, w = rgb.shape[:2]
            proj = CameraGroundProjector(w, h, fov_y_deg=args.fov_y_deg, mount_pitch_deg=args.mount_pitch_deg)
            fwd, right, _ = extract_virtual_wall_points(rgb, floor, proj, height_m=args.height_m)
            comp = compare_virtual_vs_lidar_scan(
                fwd, right, last_lidar.ranges, last_lidar.angle_min, last_lidar.angle_increment
            )
            frames_evaluated += 1
            if comp["median_abs_err_m"] is not None:
                errs.append(comp["median_abs_err_m"])

    summary = {
        "bag_dir": str(args.bag_dir),
        "frames_evaluated": frames_evaluated,
        "frames_with_lidar_overlap": len(errs),
        "overall_median_abs_err_m": round(float(np.median(errs)), 3) if errs else None,
        "status": "CONSISTENT" if errs and float(np.median(errs)) <= 0.25 else ("INSUFFICIENT_OVERLAP" if not errs else "DIVERGENT"),
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
