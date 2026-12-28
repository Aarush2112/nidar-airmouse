"""Unit tests for OBSBOT health monitor, GCS bridge state, and observation-only camnav geometry."""

from pathlib import Path
import sys

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from obsbot_camnav_observer import (  # noqa: E402
    CameraGroundProjector,
    FloorColorModel,
    compare_virtual_vs_lidar_scan,
    extract_virtual_wall_points,
    grid_line_residual,
)
from obsbot_gcs_bridge import SharedCameraState  # noqa: E402
from obsbot_health_monitor import classify_camera_health  # noqa: E402


def test_camera_health_classification():
    assert classify_camera_health(None, 0.0) == "OFFLINE"
    assert classify_camera_health(3.5, 29.0) == "OFFLINE"
    assert classify_camera_health(1.5, 29.0) == "STALE"
    assert classify_camera_health(0.1, 2.0) == "STALE"
    assert classify_camera_health(0.05, 29.8) == "ONLINE"


def test_gcs_bridge_state_never_fabricates_frames():
    st = SharedCameraState(stale_timeout_s=2.0)
    assert st.get_fresh_jpeg() is None
    assert st.snapshot_status()["status"] == "OFFLINE"

    st.update_frame(b"\xff\xd8\xff\xe0testjpeg")
    st.update_health({"status": "ONLINE", "fps": 30.0, "width": 1280, "height": 720, "calibrated": False})
    assert st.get_fresh_jpeg() == b"\xff\xd8\xff\xe0testjpeg"
    snap = st.snapshot_status()
    assert snap["status"] == "ONLINE"
    assert snap["resolution"] == "1280x720"


def test_camnav_ground_projection_and_virtual_scan_consistency():
    proj = CameraGroundProjector(width=160, height=120, fov_y_deg=70.0, mount_pitch_deg=-40.0)
    fwd, right = proj.ground_point(79.5, 59.5, height_m=1.0)
    # Optical axis pitched -40 deg at 1.0 m height -> fwd = 1.0 / tan(40 deg) ~= 1.192 m
    assert abs(float(fwd) - (1.0 / np.tan(np.radians(40.0)))) < 1e-3
    assert abs(float(right)) < 1e-6

    # Synthetic image: lower half gray floor, upper half dark wall
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    img[60:, :, :] = 150
    img[:60, :, :] = 20
    floor = FloorColorModel(thresh_sigma=4.0)
    floor.fit_patch(img)
    vf, vr, vrng = extract_virtual_wall_points(img, floor, proj, height_m=1.0, col_step=10)
    assert len(vf) > 0
    assert np.all(vrng > 0.5)

    # Matching LiDAR scan at the same forward distance
    lidar_ranges = [float(np.median(vrng))] * 360
    comp = compare_virtual_vs_lidar_scan(vf, vr, lidar_ranges, angle_min=-np.pi, angle_increment=2 * np.pi / 360)
    assert comp["status"] == "CONSISTENT"
    assert comp["median_abs_err_m"] < 0.25

    res = grid_line_residual(np.array([1.03, 1.02, 1.04, 1.01, 1.02]), np.array([2.0, 2.0, 2.0, 2.0, 2.0]))
    assert res == (0.02, 0.0)
