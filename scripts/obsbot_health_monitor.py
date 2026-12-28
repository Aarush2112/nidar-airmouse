#!/usr/bin/env python3
"""Read-only ROS 2 health & diagnostics monitor for OBSBOT Meet SE (/obsbot/*).

Uses qos_profile_sensor_data (BEST_EFFORT) so camera stalls or disconnects never
block or degrade PX4 telemetry or LiDAR SLAM.
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import String


def classify_camera_health(frame_age_s: float | None, fps: float) -> str:
    if frame_age_s is None or frame_age_s > 3.0:
        return "OFFLINE"
    if frame_age_s > 1.0 or fps < 5.0:
        return "STALE"
    return "ONLINE"


class ObsbotHealthMonitor(Node):
    def __init__(self):
        super().__init__("obsbot_health_monitor")
        self._timestamps: list[float] = []
        self._last_msg: CompressedImage | None = None
        self._last_info: CameraInfo | None = None
        self._last_rx: float | None = None

        self.create_subscription(
            CompressedImage, "/obsbot/image_raw/compressed", self._on_image, qos_profile_sensor_data
        )
        self.create_subscription(CameraInfo, "/obsbot/camera_info", self._on_info, qos_profile_sensor_data)
        self._pub = self.create_publisher(String, "/obsbot/health", 10)
        self.create_timer(0.5, self._publish_health)

    def _on_image(self, msg: CompressedImage) -> None:
        now = time.monotonic()
        self._last_rx = now
        self._last_msg = msg
        self._timestamps.append(now)
        cutoff = now - 2.0
        self._timestamps = [t for t in self._timestamps if t >= cutoff]

    def _on_info(self, msg: CameraInfo) -> None:
        self._last_info = msg

    def _publish_health(self) -> None:
        now = time.monotonic()
        age = round(now - self._last_rx, 3) if self._last_rx is not None else None
        fps = 0.0
        if len(self._timestamps) >= 2:
            span = self._timestamps[-1] - self._timestamps[0]
            if span > 0.0:
                fps = round((len(self._timestamps) - 1) / span, 2)

        calibrated = bool(
            self._last_info is not None
            and len(self._last_info.k) == 9
            and self._last_info.k[0] > 0.0
        )
        payload = {
            "status": classify_camera_health(age, fps),
            "fps": fps,
            "frame_age_s": age,
            "width": int(self._last_info.width) if self._last_info else None,
            "height": int(self._last_info.height) if self._last_info else None,
            "encoding": self._last_msg.format if self._last_msg else None,
            "calibrated": calibrated,
            "qos": "SENSOR_DATA_BEST_EFFORT",
        }
        self._pub.publish(String(data=json.dumps(payload)))


def main() -> int:
    rclpy.init()
    node = ObsbotHealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
