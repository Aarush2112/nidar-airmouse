#!/usr/bin/env python3
"""Independent ROS 2 human/survivor detector using YOLOX-Nano (OpenCV DNN).

Subscribes to /obsbot/image_raw/compressed with latest-frame-only buffering
(BEST_EFFORT, KEEP_LAST(1)), runs configurable-FPS inference in a worker thread,
and publishes JSON detections to /obsbot/survivor_detections.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time
from typing import Any

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = REPO_ROOT / "models" / "yolox_nano.onnx"


def _build_yolox_grids(input_size: int = 416) -> tuple[np.ndarray, np.ndarray]:
    """Precompute YOLOX multi-scale anchor grids and strides."""
    grids, strides = [], []
    for stride in (8, 16, 32):
        gsize = input_size // stride
        yv, xv = np.meshgrid(np.arange(gsize), np.arange(gsize), indexing="ij")
        grid = np.stack((xv, yv), axis=2).reshape(-1, 2).astype(np.float32)
        grids.append(grid)
        strides.append(np.full((grid.shape[0], 1), float(stride), dtype=np.float32))
    return np.concatenate(grids, axis=0), np.concatenate(strides, axis=0)


class YoloxHumanDetector:
    """Lightweight YOLOX-Nano person detector backed by OpenCV DNN (FP32 ONNX)."""

    def __init__(
        self,
        model_path: str | Path = DEFAULT_MODEL,
        input_size: int = 416,
        conf_threshold: float = 0.40,
        nms_threshold: float = 0.45,
        num_threads: int = 1,
    ) -> None:
        self.model_path = Path(model_path)
        if not self.model_path.is_file():
            raise FileNotFoundError(f"YOLOX model not found: {self.model_path}")
        self.input_size = int(input_size)
        self.conf_threshold = float(conf_threshold)
        self.nms_threshold = float(nms_threshold)
        self.num_threads = max(1, int(num_threads))
        cv2.setNumThreads(self.num_threads)

        self.net = cv2.dnn.readNetFromONNX(str(self.model_path))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self._grids, self._strides = _build_yolox_grids(self.input_size)
        self._letterbox_buf = np.full(
            (self.input_size, self.input_size, 3), 114, dtype=np.uint8
        )

    def detect_bgr(self, bgr: np.ndarray, coord_scale: float = 1.0) -> tuple[list[dict[str, Any]], float]:
        """Run person detection on a BGR image; returns (detections, inference_ms)."""
        t0 = time.perf_counter()
        h, w = bgr.shape[:2]
        r = min(self.input_size / float(h), self.input_size / float(w))
        nh, nw = int(h * r), int(w * r)
        resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        self._letterbox_buf.fill(114)
        self._letterbox_buf[:nh, :nw] = resized

        blob = cv2.dnn.blobFromImage(
            self._letterbox_buf, 1.0, (self.input_size, self.input_size),
            swapRB=False, crop=False,
        )
        self.net.setInput(blob)
        out = self.net.forward()[0]  # (3549, 85)

        obj = out[:, 4:5]
        person_cls = out[:, 5:6]  # COCO class 0 == person
        scores = (obj * person_cls).ravel()
        mask = scores >= self.conf_threshold

        detections: list[dict[str, Any]] = []
        if np.any(mask):
            xy = (out[mask, :2] + self._grids[mask]) * self._strides[mask]
            wh = np.exp(np.clip(out[mask, 2:4], -10.0, 10.0)) * self._strides[mask]
            inv_r = coord_scale / r
            x1 = np.clip((xy[:, 0] - wh[:, 0] * 0.5) * inv_r, 0.0, w * coord_scale)
            y1 = np.clip((xy[:, 1] - wh[:, 1] * 0.5) * inv_r, 0.0, h * coord_scale)
            bw = np.maximum(1.0, wh[:, 0] * inv_r)
            bh = np.maximum(1.0, wh[:, 1] * inv_r)
            xywh = np.stack([x1, y1, bw, bh], axis=1)
            filtered_scores = scores[mask]

            idxs = cv2.dnn.NMSBoxes(
                xywh.tolist(), filtered_scores.tolist(),
                self.conf_threshold, self.nms_threshold,
            )
            for idx in np.array(idxs).ravel():
                bx, by, b_w, b_h = xywh[idx]
                detections.append({
                    "class": "person",
                    "class_id": 0,
                    "confidence": round(float(filtered_scores[idx]), 4),
                    "bbox_xywh": [int(round(bx)), int(round(by)), int(round(b_w)), int(round(b_h))],
                })
        detections.sort(key=lambda d: d["confidence"], reverse=True)
        infer_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        return detections, infer_ms

    def detect_compressed(self, jpeg_bytes: bytes) -> tuple[list[dict[str, Any]], float, int, int]:
        """Decode JPEG at 1/2 resolution (SIMD IDCT) and run person detection."""
        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        bgr_half = cv2.imdecode(arr, cv2.IMREAD_COLOR | cv2.IMREAD_REDUCED_COLOR_2)
        if bgr_half is None:
            return [], 0.0, 0, 0
        h2, w2 = bgr_half.shape[:2]
        dets, infer_ms = self.detect_bgr(bgr_half, coord_scale=2.0)
        return dets, infer_ms, w2 * 2, h2 * 2


def main() -> None:
    parser = argparse.ArgumentParser(description="OBSBOT YOLOX-Nano human/survivor detector")
    parser.add_argument("--model", default=str(DEFAULT_MODEL))
    parser.add_argument("--topic-in", default="/obsbot/image_raw/compressed")
    parser.add_argument("--topic-out", default="/obsbot/survivor_detections")
    parser.add_argument("--fps", type=float, default=5.0)
    parser.add_argument("--conf", type=float, default=0.40)
    parser.add_argument("--nms", type=float, default=0.45)
    parser.add_argument("--threads", type=int, default=1)
    args = parser.parse_args()

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    detector = YoloxHumanDetector(
        model_path=args.model,
        conf_threshold=args.conf,
        nms_threshold=args.nms,
        num_threads=args.threads,
    )

    rclpy.init()
    node = Node("obsbot_human_detector")
    qos_sub = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    pub = node.create_publisher(String, args.topic_out, 10)

    lock = threading.Lock()
    cond = threading.Condition(lock)
    latest_jpeg: bytes | None = None
    latest_seq = 0
    stop = False

    def _on_image(msg: CompressedImage) -> None:
        nonlocal latest_jpeg, latest_seq
        with cond:
            latest_jpeg = bytes(msg.data)
            latest_seq += 1
            cond.notify()

    node.create_subscription(CompressedImage, args.topic_in, _on_image, qos_sub)

    period_s = 1.0 / max(0.5, float(args.fps))

    def _worker() -> None:
        last_seq = 0
        next_t = time.monotonic()
        while not stop:
            now = time.monotonic()
            if now < next_t:
                time.sleep(min(0.05, next_t - now))
                continue
            with cond:
                if latest_seq == last_seq or latest_jpeg is None:
                    cond.wait(timeout=0.2)
                    continue
                jpg = latest_jpeg
                last_seq = latest_seq
            next_t = time.monotonic() + period_s
            dets, infer_ms, orig_w, orig_h = detector.detect_compressed(jpg)
            payload = {
                "stamp_utc": datetime.now(timezone.utc).isoformat(),
                "frame_id": "camera_optical_frame",
                "image_width": orig_w,
                "image_height": orig_h,
                "model": "yolox_nano",
                "backend": "opencv_dnn",
                "inference_ms": infer_ms,
                "count": len(dets),
                "detections": dets,
            }
            out_msg = String()
            out_msg.data = json.dumps(payload, separators=(",", ":"))
            pub.publish(out_msg)

    worker = threading.Thread(target=_worker, daemon=True)
    worker.start()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        stop = True
        with cond:
            cond.notify_all()
        worker.join(timeout=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
