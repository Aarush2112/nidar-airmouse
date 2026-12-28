#!/usr/bin/env python3
"""Offline checkerboard intrinsic calibration for OBSBOT Meet SE -> ROS camera_info.yaml."""

import argparse
from pathlib import Path
import time

import cv2
import numpy as np
import yaml


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--device", default="/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0")
    parser.add_argument("--cols", type=int, default=8, help="Inner checkerboard corners across")
    parser.add_argument("--rows", type=int, default=6, help="Inner checkerboard corners down")
    parser.add_argument("--square-m", type=float, default=0.025, help="Checkerboard square size in metres")
    parser.add_argument("--samples", type=int, default=20, help="Target valid checkerboard captures")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--output", default=str(Path(__file__).resolve().parents[1] / "calibration" / "obsbot_meet_se_720p.yaml"))
    args = parser.parse_args()

    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square_m
    objpoints, imgpoints = [], []

    cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        raise RuntimeError(f"Unable to open camera {args.device}")

    print(f"Capturing up to {args.samples} checkerboard views ({args.cols}x{args.rows}, square={args.square_m}m)...")
    last_cap = 0.0
    try:
        while len(objpoints) < args.samples:
            ok, frame = cap.read()
            if not ok:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(gray, (args.cols, args.rows), None)
            if found and time.monotonic() - last_cap >= 0.8:
                corners2 = cv2.cornerSubPix(
                    gray, corners, (11, 11), (-1, -1),
                    (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
                )
                objpoints.append(objp)
                imgpoints.append(corners2)
                last_cap = time.monotonic()
                print(f"Captured sample {len(objpoints)}/{args.samples}")
    finally:
        cap.release()

    ret, mtx, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, (args.width, args.height), None, None)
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
    print(f"CALIBRATION_DONE rms_reproj_err={ret:.4f}px | Saved: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
