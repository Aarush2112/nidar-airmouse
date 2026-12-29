#!/usr/bin/env python3
"""Interactive checkerboard intrinsic calibration for OBSBOT Meet SE -> ROS camera_info.yaml.

Includes V4L2 focus/zoom lock, spatial coverage tracking, per-image reprojection error
diagnostics, outlier rejection (> 1.5 px), and an independent validation split.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import yaml


def _lock_v4l2(dev: str) -> None:
    try:
        subprocess.run(
            ["v4l2-ctl", "-d", dev, "--set-ctrl",
             "focus_automatic_continuous=0,focus_absolute=33,zoom_absolute=0,pan_absolute=0,tilt_absolute=0"],
            check=False, capture_output=True, timeout=2.0,
        )
    except Exception:
        pass


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--device", default="/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0")
    parser.add_argument("--cols", type=int, default=8, help="Inner checkerboard corners across")
    parser.add_argument("--rows", type=int, default=6, help="Inner checkerboard corners down")
    parser.add_argument("--square-m", type=float, default=0.025, help="Checkerboard square size in metres")
    parser.add_argument("--samples", type=int, default=22, help="Target valid checkerboard captures (20-25)")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--timeout-s", type=float, default=120.0)
    parser.add_argument("--min-sharpness", type=float, default=55.0, help="Min Laplacian variance to reject blur")
    parser.add_argument("--min-move-px", type=float, default=25.0, help="Min corner centroid move to reject duplicates")
    parser.add_argument("--ros-topic", action="store_true", help="Subscribe to /obsbot/image_raw/compressed instead of opening V4L2")
    parser.add_argument("--output", default=str(Path(__file__).resolve().parents[1] / "calibration" / "obsbot_meet_se_720p.yaml"))
    args = parser.parse_args()

    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square_m
    objpoints, imgpoints, regions = [], [], []
    rejected_blur = 0
    rejected_dup = 0
    prev_sig = None

    print(f"Capturing {args.samples} diverse views ({args.cols}x{args.rows}, square={args.square_m}m, {args.width}x{args.height})...")
    t0 = time.monotonic()
    last_cap = 0.0

    def process_frame(frame: np.ndarray) -> None:
        nonlocal last_cap, rejected_blur, rejected_dup, prev_sig
        if frame.shape[1] != args.width or frame.shape[0] != args.height:
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        if sharpness < args.min_sharpness:
            rejected_blur += 1
            return
        found, corners = cv2.findChessboardCorners(gray, (args.cols, args.rows), None)
        if found and time.monotonic() - last_cap >= 0.8:
            corners2 = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
            )
            pts = corners2.reshape(-1, 2)
            cx_px, cy_px = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
            span_px = float(np.linalg.norm(pts[-1] - pts[0]))
            ang_deg = float(np.degrees(np.arctan2(pts[args.cols - 1, 1] - pts[0, 1], pts[args.cols - 1, 0] - pts[0, 0])))
            if prev_sig is not None:
                pcx, pcy, pspan, pang = prev_sig
                move = float(np.hypot(cx_px - pcx, cy_px - pcy))
                scale_diff = abs(span_px - pspan) / max(1.0, pspan)
                ang_diff = abs(ang_deg - pang)
                if move < args.min_move_px and scale_diff < 0.06 and ang_diff < 5.0:
                    rejected_dup += 1
                    return

            prev_sig = (cx_px, cy_px, span_px, ang_deg)
            cx, cy = cx_px / args.width, cy_px / args.height
            reg = ("T" if cy < 0.4 else ("B" if cy > 0.6 else "C")) + ("L" if cx < 0.4 else ("R" if cx > 0.6 else "C"))
            objpoints.append(objp)
            imgpoints.append(corners2)
            regions.append(reg)
            last_cap = time.monotonic()
            print(f"Captured {len(objpoints)}/{args.samples} [region={reg}, sharp={sharpness:.1f}]", flush=True)

    if args.ros_topic:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage

        rclpy.init()
        node = Node("obsbot_calib_collector")
        latest = [None]
        node.create_subscription(CompressedImage, "/obsbot/image_raw/compressed", lambda m: latest.__setitem__(0, m.data), qos_profile_sensor_data)
        try:
            while rclpy.ok() and len(objpoints) < args.samples and time.monotonic() - t0 < args.timeout_s:
                rclpy.spin_once(node, timeout_sec=0.05)
                if latest[0] is not None:
                    buf = latest[0]
                    latest[0] = None
                    bgr = cv2.imdecode(np.frombuffer(buf, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is not None:
                        process_frame(bgr)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        real_dev = os.path.realpath(args.device)
        _lock_v4l2(real_dev)
        cap = cv2.VideoCapture(real_dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        if not cap.isOpened():
            raise RuntimeError(f"Unable to open camera {real_dev}")
        try:
            while len(objpoints) < args.samples and time.monotonic() - t0 < args.timeout_s:
                ok, frame = cap.read()
                if ok:
                    process_frame(frame)
        finally:
            cap.release()

    if len(objpoints) < 8:
        print(f"CALIBRATION_FAILED: only {len(objpoints)} checkerboard views captured (need >= 8)")
        return 1

    # Reserve last ~20% (min 2) as independent validation split
    val_n = max(2, len(objpoints) // 5)
    train_obj, val_obj = objpoints[:-val_n], objpoints[-val_n:]
    train_img, val_img = imgpoints[:-val_n], imgpoints[-val_n:]

    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(train_obj, train_img, (args.width, args.height), None, None)

    per_img_err = []
    inlier_obj, inlier_img, rejected = [], [], []
    for i, (op, ip, rv, tv) in enumerate(zip(train_obj, train_img, rvecs, tvecs)):
        proj_pts, _ = cv2.projectPoints(op, rv, tv, mtx, dist)
        err = float(cv2.norm(ip, proj_pts, cv2.NORM_L2) / np.sqrt(len(proj_pts)))
        per_img_err.append(round(err, 4))
        if err <= 1.5:
            inlier_obj.append(op)
            inlier_img.append(ip)
        else:
            rejected.append({"index": i, "reproj_err_px": round(err, 4)})

    if len(inlier_obj) >= 6 and rejected:
        ret, mtx, dist, _, _ = cv2.calibrateCamera(inlier_obj, inlier_img, (args.width, args.height), None, None)

    # Independent validation reprojection error
    val_errs = []
    for op, ip in zip(val_obj, val_img):
        ok, rv, tv = cv2.solvePnP(op, ip, mtx, dist)
        if ok:
            proj_pts, _ = cv2.projectPoints(op, rv, tv, mtx, dist)
            val_errs.append(float(cv2.norm(ip, proj_pts, cv2.NORM_L2) / np.sqrt(len(proj_pts))))
    val_rms = round(float(np.sqrt(np.mean(np.square(val_errs)))), 4) if val_errs else None

    proj = np.zeros((3, 4), dtype=float)
    proj[:3, :3] = mtx
    data = {
        "image_width": args.width,
        "image_height": args.height,
        "camera_name": "obsbot_meet_se",
        "camera_matrix": {"rows": 3, "cols": 3, "data": [float(x) for x in mtx.flatten()]},
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {"rows": 1, "cols": 5, "data": [float(x) for x in dist.flatten()[:5]]},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]},
        "projection_matrix": {"rows": 3, "cols": 4, "data": [float(x) for x in proj.flatten()]},
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(data, sort_keys=False))

    diag = {
        "total_captured": len(objpoints),
        "rejected_blur": rejected_blur,
        "rejected_duplicate": rejected_dup,
        "train_count": len(train_obj),
        "inlier_count": len(inlier_obj),
        "rejected": rejected,
        "val_count": len(val_obj),
        "regions_covered": sorted(set(regions)),
        "train_rms_reproj_err_px": round(float(ret), 4),
        "val_rms_reproj_err_px": val_rms,
        "per_image_errors_px": per_img_err,
        "fx": round(float(mtx[0, 0]), 2),
        "fy": round(float(mtx[1, 1]), 2),
        "cx": round(float(mtx[0, 2]), 2),
        "cy": round(float(mtx[1, 2]), 2),
        "distortion_k1_k2_p1_p2_k3": [round(float(x), 6) for x in dist.flatten()[:5]],
    }
    diag_path = out.with_name(out.stem + "_diagnostics.json")
    diag_path.write_text(json.dumps(diag, indent=2))
    print(f"CALIBRATION_DONE train_rms={diag['train_rms_reproj_err_px']}px val_rms={val_rms}px regions={diag['regions_covered']} | Saved: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
