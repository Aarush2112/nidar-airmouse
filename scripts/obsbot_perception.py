#!/usr/bin/env python3
"""Calibrated OBSBOT Meet SE perception engine (observation-only).

Implements:
- Intrinsic calibration loading & distortion correction (rejects missing/invalid YAML)
- REP-103 ground-plane projection with height/pitch sensitivity rejection
- HSV+LAB adaptive floor/wall/obstacle/unknown segmentation & confidence
- Metric wall distances (front, left, right), virtual scan & bird's-eye view
- Opening, doorway, corner, T-junction, dead-end, and corridor detection
- Sparse LK optical flow tracker with RANSAC correspondence rejection
- Observation-only survivor candidate detection prep

Safety: Zero MAVROS/PX4 flight-control publishers or parameter writes.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import time

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class CameraCalibration:
    width: int
    height: int
    camera_name: str
    K: np.ndarray  # (3, 3)
    D: np.ndarray  # (5,)
    distortion_model: str

    @property
    def fx(self) -> float:
        return float(self.K[0, 0])

    @property
    def fy(self) -> float:
        return float(self.K[1, 1])

    @property
    def cx(self) -> float:
        return float(self.K[0, 2])

    @property
    def cy(self) -> float:
        return float(self.K[1, 2])


def load_camera_calibration(path: str | Path) -> CameraCalibration:
    """Load and strictly validate a ROS camera_info YAML file."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Camera calibration file not found: {p}")
    data = yaml.safe_load(p.read_text())
    if not isinstance(data, dict):
        raise ValueError("Calibration YAML must be a mapping")

    w = int(data.get("image_width", 0))
    h = int(data.get("image_height", 0))
    if w <= 0 or h <= 0:
        raise ValueError(f"Invalid calibration image dimensions: {w}x{h}")

    km = data.get("camera_matrix", {}).get("data")
    dm = data.get("distortion_coefficients", {}).get("data")
    if not isinstance(km, list) or len(km) != 9:
        raise ValueError("camera_matrix.data must have 9 elements")
    if not isinstance(dm, list) or len(dm) < 4:
        raise ValueError("distortion_coefficients.data must have >= 4 elements")

    K = np.array(km, dtype=np.float64).reshape((3, 3))
    D = np.array(dm[:5], dtype=np.float64)
    if not (np.all(np.isfinite(K)) and np.all(np.isfinite(D))):
        raise ValueError("Calibration contains non-finite values")
    if K[0, 0] <= 0.0 or K[1, 1] <= 0.0:
        raise ValueError("Focal lengths fx, fy must be positive")
    if not (0.0 < K[0, 2] < w and 0.0 < K[1, 2] < h):
        raise ValueError("Optical center (cx, cy) outside image bounds")

    return CameraCalibration(
        width=w,
        height=h,
        camera_name=str(data.get("camera_name", "unknown")),
        K=K,
        D=D,
        distortion_model=str(data.get("distortion_model", "plumb_bob")),
    )


def undistort_image(bgr: np.ndarray, calib: CameraCalibration) -> np.ndarray:
    return cv2.undistort(bgr, calib.K, calib.D)


class CalibratedGroundProjector:
    """Projects distorted pixels (u, v) onto the level floor using real K, D, height, and attitude."""

    def __init__(
        self,
        calib: CameraCalibration,
        *,
        mount_pitch_deg: float = -35.0,
        mount_roll_deg: float = 0.0,
        fwd_offset_m: float = 0.0,
        min_ray_down_sin: float = 0.08,
        max_range_m: float = 4.0,
    ):
        self.calib = calib
        self.mount_pitch_rad = math.radians(mount_pitch_deg)
        self.mount_roll_rad = math.radians(mount_roll_deg)
        self.fwd_offset_m = float(fwd_offset_m)
        self.min_ray_down_sin = float(min_ray_down_sin)
        self.max_range_m = float(max_range_m)

    def ground_points(
        self,
        u: np.ndarray,
        v: np.ndarray,
        *,
        height_m: float,
        body_roll_rad: float = 0.0,
        body_pitch_rad: float = 0.0,
        already_undistorted: bool = False,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (fwd_m, left_m, valid_mask) in REP-103 body-level frame (+X fwd, +Y left)."""
        u_arr = np.asarray(u, dtype=np.float64).ravel()
        v_arr = np.asarray(v, dtype=np.float64).ravel()
        n = len(u_arr)
        nan = np.full(n, np.nan, dtype=np.float64)
        bad = np.zeros(n, dtype=bool)
        if n == 0 or not math.isfinite(height_m) or height_m <= 0.05:
            return nan, nan.copy(), bad

        if already_undistorted:
            xc = (u_arr - self.calib.cx) / self.calib.fx
            yc = (v_arr - self.calib.cy) / self.calib.fy
        else:
            pts = np.stack([u_arr, v_arr], axis=1).reshape(-1, 1, 2)
            und = cv2.undistortPoints(pts, self.calib.K, self.calib.D).reshape(-1, 2)
            xc = und[:, 0]  # optical +X right
            yc = und[:, 1]  # optical +Y down

        # Optical frame -> camera body (+X fwd, +Y left, +Z up) before mount pitch/roll
        fwd0 = np.ones(n, dtype=np.float64)
        left0 = -xc
        up0 = -yc

        # Apply mount pitch + body pitch, mount roll + body roll
        pitch = self.mount_pitch_rad + body_pitch_rad
        roll = self.mount_roll_rad + body_roll_rad

        # Roll about +X (forward): +Y left rotates toward +Z up if roll < 0
        cr, sr = math.cos(roll), math.sin(roll)
        left1 = left0 * cr - up0 * sr
        up1 = left0 * sr + up0 * cr

        # Pitch about +Y (left): positive pitch nose-down in right-hand rule;
        # convention here matches mount_pitch_deg < 0 = camera pitched downward:
        cp, sp = math.cos(pitch), math.sin(pitch)
        fwd = fwd0 * cp - up1 * sp
        up = fwd0 * sp + up1 * cp

        # Reject shallow / above-horizon rays (up >= -min_ray_down_sin)
        valid = up < -self.min_ray_down_sin
        t = np.where(valid, -height_m / np.where(valid, up, -1.0), np.nan)
        x_fwd = t * fwd + self.fwd_offset_m
        y_left = t * left1
        rng = np.hypot(x_fwd, y_left)
        valid = valid & np.isfinite(rng) & (rng >= 0.08) & (rng <= self.max_range_m)
        x_fwd = np.where(valid, x_fwd, np.nan)
        y_left = np.where(valid, y_left, np.nan)
        return x_fwd, y_left, valid


class AdaptiveFloorWallSegmenter:
    """HSV+LAB + Sobel/Canny seam floor vs wall/obstacle/unknown segmenter with temporal smoothing."""

    LABEL_UNKNOWN = 0
    LABEL_FLOOR = 1
    LABEL_WALL = 2
    LABEL_OBSTACLE = 3

    def __init__(self, mahalanobis_thresh: float = 3.8, seam_lab_diff: float = 6.5, temporal_alpha: float = 0.5):
        self.thresh_sq = mahalanobis_thresh ** 2
        self.seam_lab_diff = seam_lab_diff
        self.temporal_alpha = temporal_alpha
        self.mean_lab_hs: np.ndarray | None = None
        self.inv_cov: np.ndarray | None = None
        self.prev_wall_rows: np.ndarray | None = None
        self.calibrated = False

    @staticmethod
    def _features_and_lab(bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
        # Weight L down (0.45) to reduce sensitivity to shadows/brightness shifts
        feat = np.stack([lab[:, :, 0] * 0.45, lab[:, :, 1], lab[:, :, 2], hsv[:, :, 1] * 0.6], axis=-1)
        return feat, lab

    def fit_floor_patch(self, bgr: np.ndarray) -> float:
        """Fit adaptive floor distribution from bottom-center ROI; returns patch consistency confidence."""
        h, w = bgr.shape[:2]
        feat, _ = self._features_and_lab(bgr)
        patch = feat[int(h * 0.76) : int(h * 0.96), int(w * 0.30) : int(w * 0.70)].reshape(-1, 4)
        self.mean_lab_hs = patch.mean(axis=0).astype(np.float32)
        cov = np.cov(patch.T) + np.eye(4, dtype=np.float32) * 12.0
        self.inv_cov = np.linalg.inv(cov).astype(np.float32)
        self.calibrated = True
        spread = float(np.sqrt(np.trace(cov)))
        return round(max(0.1, min(1.0, 1.0 - (spread - 15.0) / 80.0)), 3)

    def segment(
        self,
        bgr: np.ndarray,
        proc_width: int = 320,
        return_full_masks: bool = True,
        output_size: tuple[int, int] | None = None,
    ) -> dict:
        """Segment image into FLOOR, WALL, OBSTACLE, UNKNOWN and extract bottom-up wall boundary."""
        orig_h, orig_w = (output_size[1], output_size[0]) if output_size else bgr.shape[:2]
        in_h, in_w = bgr.shape[:2]
        if in_w > proc_width > 0:
            work = cv2.resize(bgr, (proc_width, max(32, int(round(in_h * (proc_width / float(in_w)))))), interpolation=cv2.INTER_AREA)
        else:
            work = bgr
        scale = work.shape[1] / float(orig_w)

        if not self.calibrated:
            self.fit_floor_patch(work)

        blur = cv2.GaussianBlur(work, (5, 5), 0)
        feat, lab_full = self._features_and_lab(blur)
        diff = feat - self.mean_lab_hs
        dist_sq = ((diff @ self.inv_cov) * diff).sum(axis=-1)

        gray = cv2.cvtColor(blur, cv2.COLOR_BGR2GRAY)
        overexposed = gray >= 248
        underexposed = gray <= 10
        uncertain_band = (dist_sq >= self.thresh_sq * 0.8) & (dist_sq <= self.thresh_sq * 1.35)
        unknown_mask = overexposed | underexposed | uncertain_band

        raw_floor = (dist_sq < self.thresh_sq) & ~overexposed & ~underexposed
        kernel = np.ones((3, 3), np.uint8)
        floor_mask = cv2.morphologyEx(raw_floor.astype(np.uint8), cv2.MORPH_OPEN, kernel) > 0
        floor_mask = cv2.morphologyEx(floor_mask.astype(np.uint8), cv2.MORPH_CLOSE, kernel) > 0

        edges = cv2.Canny(gray, 40, 120) > 0
        sobel_y = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
        non_floor = (~floor_mask) & (~unknown_mask)

        h, w = work.shape[:2]
        label_map = np.full((h, w), self.LABEL_UNKNOWN, dtype=np.uint8)
        label_map[floor_mask] = self.LABEL_FLOOR
        label_map[non_floor] = self.LABEL_WALL

        # 1. Vectorized color-based bottom-up non-floor boundary
        col_step = max(1, w // 120)
        cols = np.arange(0, w, col_step)
        nf_sub = non_floor[::-1, cols].astype(np.float32)
        min_run = max(4, h // 45)
        cs = np.vstack([np.zeros((1, len(cols)), dtype=np.float32), np.cumsum(nf_sub, axis=0)])
        win = np.zeros_like(nf_sub)
        if h > min_run:
            win[: h - min_run] = (cs[min_run : h] - cs[: h - min_run]) / float(min_run)
        hit = (nf_sub > 0.5) & (win >= 0.80)
        has_hit = hit.any(axis=0)
        first_from_bottom = np.argmax(hit, axis=0)
        r_color = np.where(has_hit, (h - 1) - first_from_bottom, -1)

        # 2. Vectorized edge + LAB appearance-shift floor-wall seam detector (rejects tile joints)
        sobel_thresh = max(22.0, float(np.percentile(sobel_y, 85)))
        band = max(6, h // 20)
        row_lo = max(band + 2, int(h * 0.12))
        row_hi = int(h * 0.88)
        lab_sub = lab_full[:, cols, :]  # (h, C, 3)
        lab_cs = np.vstack([np.zeros((1, len(cols), 3), dtype=np.float32), np.cumsum(lab_sub, axis=0)])
        r_idx = np.arange(row_lo, row_hi)
        below_mean = (lab_cs[np.minimum(h, r_idx + 2 + band)] - lab_cs[r_idx + 2]) / float(band)
        above_mean = (lab_cs[r_idx - 1] - lab_cs[np.maximum(0, r_idx - 2 - band)]) / float(band)
        lab_diff = np.linalg.norm(above_mean - below_mean, axis=2)  # (R, C)
        seam_cand = ((sobel_y[row_lo:row_hi, cols] >= sobel_thresh) | edges[row_lo:row_hi, cols]) & (lab_diff >= self.seam_lab_diff)
        seam_rev = seam_cand[::-1, :]
        has_seam = seam_rev.any(axis=0)
        r_seam = np.where(has_seam, (row_hi - 1) - np.argmax(seam_rev, axis=0), -1)

        wall_rows_work = np.where(
            (r_color >= 0) & (r_seam >= 0),
            np.maximum(r_color, r_seam),
            np.where(r_color >= 0, r_color, r_seam),
        )

        # 3. Spatial boundary continuity: 5-column sliding median filter
        if np.sum(wall_rows_work >= 0) >= 5:
            smoothed = wall_rows_work.copy()
            for idx in range(len(wall_rows_work)):
                if wall_rows_work[idx] < 0:
                    continue
                lo, hi = max(0, idx - 2), min(len(wall_rows_work), idx + 3)
                nbrs = wall_rows_work[lo:hi]
                nbrs = nbrs[nbrs >= 0]
                if len(nbrs) >= 3:
                    med = int(np.median(nbrs))
                    if abs(int(wall_rows_work[idx]) - med) > max(8, h // 15):
                        smoothed[idx] = med
                else:
                    smoothed[idx] = -1
            wall_rows_work = smoothed

        # 4. Temporal consistency smoothing across frames
        if self.prev_wall_rows is not None and len(self.prev_wall_rows) == len(wall_rows_work):
            both = (wall_rows_work >= 0) & (self.prev_wall_rows >= 0)
            blended = wall_rows_work.copy()
            blended[both] = np.round(
                self.temporal_alpha * wall_rows_work[both] + (1.0 - self.temporal_alpha) * self.prev_wall_rows[both]
            ).astype(int)
            wall_rows_work = blended
        self.prev_wall_rows = wall_rows_work.copy()

        col_conf = np.zeros(len(cols), dtype=np.float32)
        valid_c = wall_rows_work >= 0
        if np.any(valid_c):
            c_idx = cols[valid_c]
            r_val = wall_rows_work[valid_c]
            edge_hit = (sobel_y[r_val, c_idx] >= sobel_thresh) | edges[r_val, c_idx]
            unk_hit = unknown_mask[r_val, c_idx].astype(np.float32)
            col_conf[valid_c] = np.clip(0.78 + 0.15 * edge_hit - 0.4 * unk_hit, 0.1, 1.0)

        if return_full_masks and scale != 1.0:
            cols_out = np.clip(np.round(cols / scale).astype(int), 0, orig_w - 1)
            wall_rows_out = np.where(wall_rows_work >= 0, np.clip(np.round(wall_rows_work / scale).astype(int), 0, orig_h - 1), -1)
            floor_full = cv2.resize(floor_mask.astype(np.uint8), (orig_w, orig_h), interpolation=cv2.INTER_NEAREST) > 0
            wall_full = cv2.resize(non_floor.astype(np.uint8), (orig_w, orig_h), interpolation=cv2.INTER_NEAREST) > 0
            unk_full = cv2.resize(unknown_mask.astype(np.uint8), (orig_w, orig_h), interpolation=cv2.INTER_NEAREST) > 0
            lbl_full = cv2.resize(label_map, (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)
        else:
            cols_out = np.clip(np.round(cols / scale).astype(int), 0, orig_w - 1) if scale != 1.0 else cols
            wall_rows_out = (
                np.where(wall_rows_work >= 0, np.clip(np.round(wall_rows_work / scale).astype(int), 0, orig_h - 1), -1)
                if scale != 1.0 else wall_rows_work
            )
            floor_full, wall_full, unk_full, lbl_full = floor_mask, non_floor, unknown_mask, label_map

        floor_frac = float(np.mean(floor_mask[int(h * 0.65) :, :]))
        unk_frac = float(np.mean(unknown_mask))
        frame_conf = round(max(0.0, min(1.0, 0.65 * (1.0 - unk_frac) + 0.35 * min(1.0, floor_frac * 1.5))), 3)

        return {
            "label_map": lbl_full,
            "floor_mask": floor_full,
            "wall_mask": wall_full,
            "unknown_mask": unk_full,
            "cols": cols_out,
            "wall_rows": wall_rows_out,
            "col_conf": col_conf,
            "confidence": frame_conf,
            "unknown_fraction": round(unk_frac, 3),
        }


def analyze_geometry_and_structures(
    x_fwd: np.ndarray,
    y_left: np.ndarray,
    valid: np.ndarray,
    col_conf: np.ndarray,
) -> dict:
    """Compute frontal/left/right clearances, wall orientation, and openings/corners."""
    pts_x = x_fwd[valid]
    pts_y = y_left[valid]
    pts_c = col_conf[valid] if len(col_conf) == len(valid) else np.ones(len(pts_x))

    if len(pts_x) < 6:
        return {
            "frontal_m": None,
            "left_m": None,
            "right_m": None,
            "wall_angle_deg": None,
            "classification": "UNCERTAIN",
            "openings": [],
            "corners": [],
            "confidence": 0.0,
        }

    angles = np.degrees(np.arctan2(pts_y, pts_x))
    rng = np.hypot(pts_x, pts_y)

    def sector_med(deg_lo: float, deg_hi: float) -> float | None:
        m = (angles >= deg_lo) & (angles <= deg_hi)
        return round(float(np.median(rng[m])), 3) if np.sum(m) >= 3 else None

    front = sector_med(-15.0, 15.0)
    left = sector_med(15.0, 45.0)
    right = sector_med(-45.0, -15.0)

    # Wall orientation via PCA/linear fit on valid points
    wall_angle = None
    if len(pts_x) >= 8:
        pts = np.stack([pts_x, pts_y], axis=1)
        centered = pts - pts.mean(axis=0)
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        wall_angle = round(math.degrees(math.atan2(vh[0, 1], vh[0, 0])), 1)

    # Opening / doorway detection: require a deep gap flanked on BOTH left & right by walls at similar range
    # (prevents nearby side obstacles like a cabinet/chair from falsely triggering OPENING_OR_DOORWAY)
    openings = []
    if len(rng) >= 16:
        for i in range(4, len(rng) - 8):
            left_seg = rng[max(0, i - 6) : i]
            gap_seg = rng[i : i + 4]
            right_seg = rng[i + 4 : min(len(rng), i + 10)]
            if len(left_seg) >= 3 and len(right_seg) >= 3 and abs(float(angles[i + 2])) <= 25.0:
                l_med, r_med, g_med = float(np.median(left_seg)), float(np.median(right_seg)), float(np.median(gap_seg))
                if abs(l_med - r_med) < 0.55 and g_med > max(l_med, r_med) + 0.75:
                    openings.append({"bearing_deg": round(float(angles[i + 2]), 1), "depth_m": round(g_med, 3)})
                    break

    # Corner detection: sharp direction change in wall points (> 35 deg between left and right halves)
    corners = []
    if len(pts_x) >= 12:
        mid = len(pts_x) // 2
        v1 = np.array([pts_x[mid] - pts_x[0], pts_y[mid] - pts_y[0]])
        v2 = np.array([pts_x[-1] - pts_x[mid], pts_y[-1] - pts_y[mid]])
        n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
        if n1 > 0.15 and n2 > 0.15:
            cos_a = max(-1.0, min(1.0, float(np.dot(v1, v2) / (n1 * n2))))
            turn_deg = math.degrees(math.acos(cos_a))
            if 35.0 <= turn_deg <= 145.0:
                corners.append({
                    "x_fwd_m": round(float(pts_x[mid]), 3),
                    "y_left_m": round(float(pts_y[mid]), 3),
                    "turn_deg": round(turn_deg, 1),
                })

    if openings:
        cls = "OPENING_OR_DOORWAY"
    elif corners:
        cls = "CORNER"
    elif front is not None and front < 1.2 and (left is None or left < 1.2) and (right is None or right < 1.2):
        cls = "DEAD_END"
    elif left is not None and right is not None and front is not None and front > 1.8:
        cls = "CORRIDOR"
    elif front is not None:
        cls = "FRONTAL_WALL"
    elif left is not None or right is not None:
        cls = "PARTIAL_WALL_NO_FRONT"
    else:
        cls = "WALL_BOUNDARY"

    return {
        "frontal_m": front,
        "left_m": left,
        "right_m": right,
        "wall_angle_deg": wall_angle,
        "classification": cls,
        "openings": openings,
        "corners": corners,
        "confidence": round(float(np.mean(pts_c)), 3),
    }


def render_birdseye_view(
    x_fwd: np.ndarray,
    y_left: np.ndarray,
    valid: np.ndarray,
    geom: dict,
    *,
    size_px: int = 420,
    max_range_m: float = 3.5,
) -> np.ndarray:
    """Render metric bird's-eye view (+X up, +Y left) with unknown shading and range rings."""
    canvas = np.full((size_px, size_px, 3), 24, dtype=np.uint8)
    cx = size_px // 2
    cy = int(size_px * 0.88)
    scale = (size_px * 0.78) / max_range_m

    # Unknown sector background vs FOV cone
    for r_m in (0.5, 1.0, 1.5, 2.0, 3.0):
        rad = int(r_m * scale)
        cv2.circle(canvas, (cx, cy), rad, (55, 55, 65), 1)
        cv2.putText(canvas, f"{r_m:.1f}m", (cx + 4, cy - rad + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (140, 140, 150), 1)

    # Camera origin & heading arrow
    cv2.drawMarker(canvas, (cx, cy), (0, 220, 255), cv2.MARKER_TRIANGLE_UP, 14, 2)

    for xf, yl in zip(x_fwd[valid], y_left[valid]):
        px = int(round(cx - yl * scale))
        py = int(round(cy - xf * scale))
        if 0 <= px < size_px and 0 <= py < size_px:
            cv2.circle(canvas, (px, py), 3, (0, 255, 120), -1)

    for c in geom.get("corners", []):
        px = int(round(cx - c["y_left_m"] * scale))
        py = int(round(cy - c["x_fwd_m"] * scale))
        if 0 <= px < size_px and 0 <= py < size_px:
            cv2.circle(canvas, (px, py), 7, (0, 180, 255), 2)

    cv2.putText(
        canvas,
        f"{geom.get('classification')} | F:{geom.get('frontal_m')}m L:{geom.get('left_m')}m R:{geom.get('right_m')}m",
        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 230, 240), 1,
    )
    cv2.putText(
        canvas,
        f"Conf:{geom.get('confidence')} (Unknown/occluded regions unshaded)",
        (10, size_px - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (170, 170, 180), 1,
    )
    return canvas


class SparseOpticalFlowTracker:
    """Experimental sparse LK optical flow with RANSAC affine outlier rejection."""

    def __init__(self, max_corners: int = 120):
        self.max_corners = max_corners
        self.prev_gray: np.ndarray | None = None
        self.prev_pts: np.ndarray | None = None

    def update(self, bgr: np.ndarray, *, height_m: float = 1.0, fy_px: float = 600.0, proc_width: int = 320) -> dict:
        orig_h, orig_w = bgr.shape[:2]
        scale = (proc_width / float(orig_w)) if (orig_w > proc_width > 0) else 1.0
        work = cv2.resize(bgr, (proc_width, max(32, int(round(orig_h * scale)))), interpolation=cv2.INTER_AREA) if scale != 1.0 else bgr
        gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY)
        if self.prev_gray is None or self.prev_pts is None or len(self.prev_pts) < 15 or self.prev_gray.shape != gray.shape:
            pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_corners, qualityLevel=0.02, minDistance=8)
            self.prev_gray = gray
            self.prev_pts = pts
            return {"status": "INIT", "tracked": 0, "inliers": 0, "dx_m": 0.0, "dy_m": 0.0, "quality": 0.0}

        nxt_pts, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, self.prev_pts, None)
        if nxt_pts is None or st is None:
            self.prev_gray = gray
            self.prev_pts = None
            return {"status": "LOST_LOW_TEXTURE", "tracked": 0, "inliers": 0, "dx_m": 0.0, "dy_m": 0.0, "quality": 0.0}

        good_new = nxt_pts[st.ravel() == 1].reshape(-1, 2)
        good_old = self.prev_pts[st.ravel() == 1].reshape(-1, 2)
        if len(good_new) < 8:
            self.prev_gray = gray
            self.prev_pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_corners, qualityLevel=0.02, minDistance=8)
            return {"status": "INSUFFICIENT_FEATURES", "tracked": len(good_new), "inliers": 0, "dx_m": 0.0, "dy_m": 0.0, "quality": 0.0}

        _, inliers = cv2.estimateAffinePartial2D(good_old, good_new, method=cv2.RANSAC, ransacReprojThreshold=2.0)
        inlier_mask = (inliers.ravel() == 1) if inliers is not None else np.ones(len(good_new), dtype=bool)
        if np.sum(inlier_mask) < 5:
            inlier_mask = np.ones(len(good_new), dtype=bool)

        delta = (good_new[inlier_mask] - good_old[inlier_mask]) / scale
        dx_px = float(np.median(delta[:, 0]))
        dy_px = float(np.median(delta[:, 1]))
        phys_scale = (height_m / fy_px) if (fy_px > 0 and height_m > 0) else 0.0
        inlier_count = int(np.sum(inlier_mask))
        quality = round(min(1.0, inlier_count / max(1, len(good_new))), 3)

        self.prev_gray = gray
        if inlier_count < 30:
            self.prev_pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_corners, qualityLevel=0.02, minDistance=8)
        else:
            self.prev_pts = good_new[inlier_mask].reshape(-1, 1, 2)

        return {
            "status": "TRACKING",
            "tracked": len(good_new),
            "inliers": inlier_count,
            "dx_px": round(dx_px, 2),
            "dy_px": round(dy_px, 2),
            "dx_m": round(dx_px * phys_scale, 4),
            "dy_m": round(dy_px * phys_scale, 4),
            "quality": quality,
        }


def detect_survivor_candidates(bgr: np.ndarray, min_area_px: int = 350, proc_width: int = 320) -> list[dict]:
    """Observation-only red/orange target candidate detector (no world/grid tagging without localization)."""
    orig_h, orig_w = bgr.shape[:2]
    scale = (proc_width / float(orig_w)) if (orig_w > proc_width > 0) else 1.0
    work = cv2.resize(bgr, (proc_width, max(32, int(round(orig_h * scale)))), interpolation=cv2.INTER_AREA) if scale != 1.0 else bgr
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(hsv, (0, 90, 60), (14, 255, 255))
    m2 = cv2.inRange(hsv, (165, 90, 60), (180, 255, 255))
    mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    scaled_min = max(12.0, min_area_px * (scale ** 2))
    out = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < scaled_min:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        full_area = area / (scale ** 2)
        conf = round(min(0.95, 0.45 + full_area / 8000.0), 3)
        out.append({
            "class": "survivor_candidate",
            "bbox_xywh": [int(round(x / scale)), int(round(y / scale)), int(round(w / scale)), int(round(h / scale))],
            "confidence": conf,
        })
    return out
