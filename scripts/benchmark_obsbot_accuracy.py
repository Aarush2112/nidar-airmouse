#!/usr/bin/env python3
"""Stationary physical wall-distance accuracy benchmark for calibrated OBSBOT Meet SE.

Requires real calibration YAML + independently measured ground-truth distances.
Saves JSON, CSV, and accuracy plots to docs/assets/ and px4_flight_tests/logs/.
"""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from obsbot_perception import (  # noqa: E402
    AdaptiveFloorWallSegmenter,
    CalibratedGroundProjector,
    analyze_geometry_and_structures,
    load_camera_calibration,
    undistort_image,
)


def compute_accuracy_metrics(records: list[dict]) -> dict:
    """Compute MAE, RMSE, median, P95, max error, systematic bias, and detection rate."""
    valid = [r for r in records if r.get("estimated_m") is not None and r.get("gt_m") is not None]
    if not valid:
        return {"sample_count": len(records), "valid_count": 0, "detection_rate": 0.0}
    signed = np.array([r["estimated_m"] - r["gt_m"] for r in valid], dtype=float)
    abserr = np.abs(signed)
    return {
        "sample_count": len(records),
        "valid_count": len(valid),
        "detection_rate": round(len(valid) / len(records), 3),
        "mae_m": round(float(np.mean(abserr)), 4),
        "rmse_m": round(float(np.sqrt(np.mean(signed ** 2))), 4),
        "median_abs_err_m": round(float(np.median(abserr)), 4),
        "p95_abs_err_m": round(float(np.percentile(abserr, 95)), 4),
        "max_abs_err_m": round(float(np.max(abserr)), 4),
        "systematic_bias_m": round(float(np.mean(signed)), 4),
    }


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--calib", required=True, help="Path to calibrated obsbot_meet_se_720p.yaml")
    parser.add_argument("--height-m", type=float, required=True, help="Measured camera height above floor (m)")
    parser.add_argument("--pitch-deg", type=float, required=True, help="Measured downward pitch (deg, e.g. -35)")
    parser.add_argument("--gt-m", type=float, required=True, help="Independently measured wall distance (m)")
    parser.add_argument("--sector", choices=("frontal", "left", "right"), default="frontal")
    parser.add_argument("--frames", type=int, default=15)
    parser.add_argument("--lighting", default="indoor_normal")
    parser.add_argument("--ros-topic", action="store_true", help="Read /obsbot/image_raw/compressed instead of V4L2")
    parser.add_argument("--device", default="/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0")
    parser.add_argument("--out-json", default=str(SCRIPTS_DIR.parent / "docs" / "assets" / "obsbot_accuracy_records.json"))
    args = parser.parse_args()

    calib = load_camera_calibration(args.calib)
    proj = CalibratedGroundProjector(calib, mount_pitch_deg=args.pitch_deg)
    seg = AdaptiveFloorWallSegmenter()

    new_records = []

    def process_bgr(bgr: np.ndarray) -> None:
        t0 = time.perf_counter()
        und = undistort_image(bgr, calib)
        s = seg.segment(und, proc_width=320)
        vr = s["wall_rows"] >= 0
        xf, yl, vm = proj.ground_points(s["cols"][vr], s["wall_rows"][vr], height_m=args.height_m, already_undistorted=True)
        geom = analyze_geometry_and_structures(xf, yl, vm, s["col_conf"][vr])
        lat_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        est = geom.get(f"{args.sector}_m")
        new_records.append({
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "sector": args.sector,
            "gt_m": args.gt_m,
            "estimated_m": est,
            "signed_err_m": round(est - args.gt_m, 4) if est is not None else None,
            "abs_err_m": round(abs(est - args.gt_m), 4) if est is not None else None,
            "confidence": geom.get("confidence"),
            "classification": geom.get("classification"),
            "height_m": args.height_m,
            "pitch_deg": args.pitch_deg,
            "lighting": args.lighting,
            "latency_ms": lat_ms,
        })

    if args.ros_topic:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        rclpy.init()
        node = Node("obsbot_accuracy_bench")
        latest = [None]
        node.create_subscription(CompressedImage, "/obsbot/image_raw/compressed", lambda m: latest.__setitem__(0, m.data), qos_profile_sensor_data)
        try:
            t_start = time.monotonic()
            while rclpy.ok() and len(new_records) < args.frames and time.monotonic() - t_start < 15.0:
                rclpy.spin_once(node, timeout_sec=0.05)
                if latest[0] is not None:
                    buf = latest[0]
                    latest[0] = None
                    bgr = cv2.imdecode(np.frombuffer(buf, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is not None:
                        process_bgr(bgr)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        cap = cv2.VideoCapture(str(Path(args.device).resolve()), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, calib.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, calib.height)
        if not cap.isOpened():
            raise RuntimeError(f"Unable to open OBSBOT {args.device}")
        try:
            for _ in range(args.frames):
                ok, bgr = cap.read()
                if ok:
                    process_bgr(bgr)
        finally:
            cap.release()

    out_p = Path(args.out_json)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    existing = json.loads(out_p.read_text()) if out_p.is_file() else {"records": []}
    existing["records"].extend(new_records)
    existing["summary"] = compute_accuracy_metrics(existing["records"])
    out_p.write_text(json.dumps(existing, indent=2))

    csv_p = out_p.with_suffix(".csv")
    if existing["records"]:
        with csv_p.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(existing["records"][0].keys()))
            w.writeheader()
            w.writerows(existing["records"])

    print(f"BENCHMARK_BATCH_DONE added={len(new_records)} total={len(existing['records'])} | Summary: {json.dumps(existing['summary'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
