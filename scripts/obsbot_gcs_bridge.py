#!/usr/bin/env python3
"""Read-only ROS 2 -> NIDAR-GCS HTTP/MJPEG bridge for OBSBOT Meet SE.

Subscribes to /obsbot/image_raw/compressed and /obsbot/health with BEST_EFFORT QoS
and serves the air-mouse-gcs camera_proxy API on port 8081 without opening /dev/video0
directly (preventing V4L2 device conflicts with usb_cam).
"""

import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


class SharedCameraState:
    def __init__(self, stale_timeout_s: float = 2.0):
        self.lock = threading.Lock()
        self.stale_timeout_s = stale_timeout_s
        self.last_jpeg: bytes | None = None
        self.last_rx_mono: float | None = None
        self.last_frame_iso: str | None = None
        self.health: dict = {"status": "CONNECTING", "fps": 0.0, "width": None, "height": None}

    def update_frame(self, data: bytes) -> None:
        now = time.monotonic()
        iso = datetime.now(timezone.utc).isoformat()
        with self.lock:
            self.last_jpeg = bytes(data)
            self.last_rx_mono = now
            self.last_frame_iso = iso

    def update_health(self, payload: dict) -> None:
        with self.lock:
            self.health = payload

    def snapshot_status(self) -> dict:
        now = time.monotonic()
        with self.lock:
            age = round(now - self.last_rx_mono, 3) if self.last_rx_mono is not None else None
            h = dict(self.health)
            if self.last_rx_mono is None:
                state = "OFFLINE"
                err = "No OBSBOT frames received yet on /obsbot/image_raw/compressed"
            elif age is not None and age > self.stale_timeout_s:
                state = "OFFLINE"
                err = f"OBSBOT frame stale ({age:.2f}s > {self.stale_timeout_s:.1f}s)"
            elif h.get("status") == "STALE":
                state = "ERROR"
                err = f"Low FPS or delayed frames (fps={h.get('fps')}, age={age}s)"
            else:
                state = "ONLINE"
                err = None
            w, ht = h.get("width"), h.get("height")
            return {
                "status": state,
                "device": "/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0",
                "backend": "ros2_usb_cam",
                "resolution": f"{w}x{ht}" if (w and ht) else None,
                "fps": h.get("fps", 0.0),
                "frame_age_s": age,
                "last_frame_at": self.last_frame_iso,
                "calibrated": h.get("calibrated", False),
                "error": err,
            }

    def get_fresh_jpeg(self) -> bytes | None:
        now = time.monotonic()
        with self.lock:
            if self.last_jpeg is None or self.last_rx_mono is None:
                return None
            if now - self.last_rx_mono > self.stale_timeout_s:
                return None
            return self.last_jpeg


def make_handler(shared: SharedCameraState, max_stream_fps: float):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send_json(self, code: int, obj: dict) -> None:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                st = shared.snapshot_status()
                self._send_json(200, {"ok": True, "camera_status": st["status"]})
                return
            if self.path == "/camera/status":
                self._send_json(200, shared.snapshot_status())
                return
            if self.path == "/camera/info":
                st = shared.snapshot_status()
                st["max_stream_fps"] = max_stream_fps
                st["topic"] = "/obsbot/image_raw/compressed"
                self._send_json(200, st)
                return
            if self.path == "/camera/frame":
                jpg = shared.get_fresh_jpeg()
                if jpg is None:
                    self._send_json(503, {"detail": shared.snapshot_status()["error"] or "Camera offline"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
                return
            if self.path == "/camera/video":
                if shared.get_fresh_jpeg() is None:
                    self._send_json(503, {"detail": shared.snapshot_status()["error"] or "Camera offline"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                interval = 1.0 / max(1.0, max_stream_fps)
                try:
                    while True:
                        jpg = shared.get_fresh_jpeg()
                        if jpg is None:
                            break
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                        self.wfile.flush()
                        time.sleep(interval)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self._send_json(404, {"detail": "Not found"})

    return Handler


class ObsbotGcsBridgeNode(Node):
    def __init__(self, shared: SharedCameraState):
        super().__init__("obsbot_gcs_bridge")
        self.shared = shared
        self.create_subscription(
            CompressedImage, "/obsbot/image_raw/compressed",
            lambda m: self.shared.update_frame(m.data), qos_profile_sensor_data,
        )
        self.create_subscription(
            String, "/obsbot/health",
            lambda m: self.shared.update_health(json.loads(m.data)), 10,
        )


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--max-stream-fps", type=float, default=15.0)
    args = parser.parse_args()

    shared = SharedCameraState()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(shared, args.max_stream_fps))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    rclpy.init()
    node = ObsbotGcsBridgeNode(shared)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
