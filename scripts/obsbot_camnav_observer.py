#!/usr/bin/env python3
"""Observation-only vision perception inspired by Dyotis/camnav for NIDAR AirMouse.

Safety:
- Strictly observation-only: publishes ONLY /obsbot/virtual_scan (LaserScan) and
  /obsbot/vision_consistency (JSON diagnostics).
- Never modifies PX4 parameters, EKF2 inputs, LiDAR SLAM, or flight-control topics.
"""

import argparse
import json
import math
import time

import numpy as np


class CameraGroundProjector:
    """Projects image pixels (u, v) onto the level floor plane using TF02-Pro height & IMU attitude."""

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fov_y_deg: float = 65.0,
        mount_pitch_deg: float = -35.0,
        fwd_offset_m: float = 0.0,
    ):
        self.w = width
        self.h = height
        self.mount_pitch = math.radians(mount_pitch_deg)
        self.fy = (height / 2.0) / math.tan(math.radians(fov_y_deg) / 2.0)
        self.fx = self.fy
        self.cx = (width - 1) / 2.0
        self.cy = (height - 1) / 2.0
        self.fwd_offset_m = fwd_offset_m

    def ground_point(
        self, u, v, height_m: float, body_roll_rad: float = 0.0, body_pitch_rad: float = 0.0
    ) -> tuple[np.ndarray, np.ndarray]:
        u_arr = np.asarray(u, dtype=float)
        v_arr = np.asarray(v, dtype=float)
        if not math.isfinite(height_m) or height_m <= 0.05:
            nan = np.full_like(u_arr, np.nan, dtype=float)
            return nan, nan.copy()

        xc = (u_arr - self.cx) / self.fx
        yc = -(v_arr - self.cy) / self.fy
        cp, sp = math.cos(self.mount_pitch), math.sin(self.mount_pitch)
        fwd = cp - yc * sp
        right = xc
        up = yc * cp + sp

        if body_roll_rad or body_pitch_rad:
            cr, sr = math.cos(body_roll_rad), math.sin(body_roll_rad)
            right, up = right * cr + up * sr, -right * sr + up * cr
            cb, sb = math.cos(body_pitch_rad), math.sin(body_pitch_rad)
            fwd, up = fwd * cb - up * sb, fwd * sb + up * cb

        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(up < -1e-6, -height_m / up, np.nan)
        return t * fwd + self.fwd_offset_m, t * right


class FloorColorModel:
    """Gaussian Mahalanobis floor classifier calibrated from a bottom-center floor patch."""

    def __init__(self, thresh_sigma: float = 4.0):
        self.thresh_sigma = thresh_sigma
        self.mean: np.ndarray | None = None
        self.inv_cov: np.ndarray | None = None

    def fit_patch(self, rgb_img: np.ndarray) -> None:
        h, w = rgb_img.shape[:2]
        patch = rgb_img[int(h * 0.75) :, int(w * 0.30) : int(w * 0.70)].reshape(-1, 3).astype(float)
        self.mean = patch.mean(axis=0)
        cov = np.cov(patch.T) + np.eye(3) * 4.0
        self.inv_cov = np.linalg.inv(cov)

    def is_floor(self, rgb_img: np.ndarray) -> np.ndarray:
        if self.mean is None or self.inv_cov is None:
            raise RuntimeError("FloorColorModel must be calibrated before is_floor()")
        diff = rgb_img.astype(float) - self.mean
        dist_sq = np.einsum("...i,ij,...j->...", diff, self.inv_cov, diff)
        return dist_sq < (self.thresh_sigma ** 2)


def extract_virtual_wall_points(
    rgb_img: np.ndarray,
    floor_model: FloorColorModel,
    projector: CameraGroundProjector,
    *,
    height_m: float,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    max_range_m: float = 3.5,
    min_run_rows: int = 8,
    min_nonfloor_frac: float = 0.85,
    col_step: int = 8,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (fwd_m, right_m, range_m) for detected wall-base columns."""
    h, w = rgb_img.shape[:2]
    cols = np.arange(0, w, col_step)
    sub = rgb_img[:, cols, :]
    not_floor = ~floor_model.is_floor(sub)

    nf = not_floor[::-1].astype(float)
    cs = np.vstack([np.zeros((1, len(cols))), np.cumsum(nf, axis=0)])
    n = min(min_run_rows, h)
    win = np.zeros_like(nf)
    win[: h - n + 1] = (cs[n:] - cs[: h - n + 1]) / n
    hit = (nf > 0.5) & (win >= min_nonfloor_frac)
    has_hit = hit.any(axis=0)
    first_row_from_bottom = np.argmax(hit, axis=0)
    v = (h - 1) - first_row_from_bottom

    fwd, right = projector.ground_point(cols, v, height_m, roll_rad, pitch_rad)
    rng = np.hypot(fwd, right)
    valid = has_hit & np.isfinite(rng) & (rng > 0.10) & (rng <= max_range_m)
    return fwd[valid], right[valid], rng[valid]


def compare_virtual_vs_lidar_scan(
    virt_fwd: np.ndarray,
    virt_right: np.ndarray,
    lidar_ranges: list[float] | np.ndarray,
    angle_min: float,
    angle_increment: float,
) -> dict:
    """Compare virtual camera wall ranges against physical 2D LiDAR in overlapping bearings."""
    if len(virt_fwd) == 0 or len(lidar_ranges) == 0:
        return {"overlap_count": 0, "median_abs_err_m": None, "status": "INSUFFICIENT_DATA"}

    lr = np.asarray(lidar_ranges, dtype=float)
    errs = []
    for f, r in zip(virt_fwd, virt_right):
        bearing = math.atan2(-r, f)  # ROS base_link: +x forward, +y left
        idx = int(round((bearing - angle_min) / angle_increment))
        if 0 <= idx < len(lr):
            ld = float(lr[idx])
            if math.isfinite(ld) and 0.10 < ld < 12.0:
                errs.append(abs(math.hypot(f, r) - ld))

    if not errs:
        return {"overlap_count": 0, "median_abs_err_m": None, "status": "NO_OVERLAP"}
    med_err = round(float(np.median(errs)), 3)
    return {
        "overlap_count": len(errs),
        "median_abs_err_m": med_err,
        "status": "CONSISTENT" if med_err <= 0.25 else "DIVERGENT",
    }


def grid_line_residual(wx: np.ndarray, wy: np.ndarray, grid_spacing_m: float = 1.0) -> tuple[float, float] | None:
    """Estimate (dx, dy) offset of wall points relative to integer 1 m arena grid lines."""
    if len(wx) < 5:
        return None
    dx = float(np.median(wx - np.round(wx / grid_spacing_m) * grid_spacing_m))
    dy = float(np.median(wy - np.round(wy / grid_spacing_m) * grid_spacing_m))
    return round(dx, 3), round(dy, 3)


def run_ros_observer(height_fallback_m: float = 1.0, max_hz: float = 5.0) -> int:
    import cv2
    cv2.setNumThreads(1)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Imu, LaserScan, Range
    from std_msgs.msg import String

    class CamnavObserverNode(Node):
        def __init__(self):
            super().__init__("obsbot_camnav_observer")
            self.floor = FloorColorModel()
            self.calibrated = False
            self.projector = CameraGroundProjector()
            self.height_m = height_fallback_m
            self.roll_rad = 0.0
            self.pitch_rad = 0.0
            self.last_lidar: LaserScan | None = None
            self.last_proc_t = 0.0
            self.min_period = 1.0 / max(0.5, max_hz)

            self.create_subscription(CompressedImage, "/obsbot/image_raw/compressed", self._on_img, qos_profile_sensor_data)
            self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "last_lidar", m), qos_profile_sensor_data)
            self.create_subscription(Range, "/tf02_pro/range", self._on_range, qos_profile_sensor_data)
            self.create_subscription(Imu, "/mavros/imu/data", self._on_imu, qos_profile_sensor_data)
            self.pub_cons = self.create_publisher(String, "/obsbot/vision_consistency", 10)

        def _on_range(self, msg: Range) -> None:
            if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
                self.height_m = float(msg.range)

        def _on_imu(self, msg: Imu) -> None:
            q = msg.orientation
            sinr = 2.0 * (q.w * q.x + q.y * q.z)
            cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
            self.roll_rad = math.atan2(sinr, cosr)
            sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
            self.pitch_rad = math.asin(sinp)

        def _on_img(self, msg: CompressedImage) -> None:
            now = time.monotonic()
            if now - self.last_proc_t < self.min_period:
                return
            self.last_proc_t = now
            bgr = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape[0] < 16 or bgr.shape[1] < 16:
                return
            arr = bgr[:, :, ::-1]
            if not self.calibrated:
                self.floor.fit_patch(arr)
                self.calibrated = True
                return
            img_h, img_w = arr.shape[:2]
            self.projector = CameraGroundProjector(width=img_w, height=img_h)
            fwd, right, _ = extract_virtual_wall_points(
                arr, self.floor, self.projector,
                height_m=self.height_m, roll_rad=self.roll_rad, pitch_rad=self.pitch_rad,
            )
            comp = (
                compare_virtual_vs_lidar_scan(
                    fwd, right, self.last_lidar.ranges,
                    self.last_lidar.angle_min, self.last_lidar.angle_increment,
                )
                if self.last_lidar is not None
                else {"overlap_count": 0, "median_abs_err_m": None, "status": "NO_LIDAR"}
            )
            comp["virtual_wall_points"] = int(len(fwd))
            comp["height_m"] = round(self.height_m, 3)
            comp["observation_only"] = True
            self.pub_cons.publish(String(data=json.dumps(comp)))

    rclpy.init()
    node = CamnavObserverNode()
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
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--height-m", type=float, default=1.0)
    args = parser.parse_args()
    raise SystemExit(run_ros_observer(args.height_m))
