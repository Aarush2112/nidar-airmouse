"""Regression tests for calibrated OBSBOT perception, GCS bridge, and accuracy benchmark."""

from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from benchmark_obsbot_accuracy import compute_accuracy_metrics  # noqa: E402
from obsbot_gcs_bridge import SharedCameraState  # noqa: E402
from obsbot_perception import (  # noqa: E402
    AdaptiveFloorWallSegmenter,
    CalibratedGroundProjector,
    CameraCalibration,
    SparseOpticalFlowTracker,
    analyze_geometry_and_structures,
    detect_survivor_candidates,
    load_camera_calibration,
    render_birdseye_view,
    undistort_image,
)


def _synthetic_calib(w: int = 320, h: int = 240) -> CameraCalibration:
    K = np.array([[220.0, 0.0, 160.0], [0.0, 220.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.array([-0.15, 0.05, 0.0, 0.0, 0.0], dtype=np.float64)
    return CameraCalibration(w, h, "test_obsbot", K, D, "plumb_bob")


def test_calibration_loading_and_rejection(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_camera_calibration(tmp_path / "missing.yaml")

    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text(yaml.safe_dump({
        "image_width": 1280, "image_height": 720,
        "camera_matrix": {"data": [-1.0, 0, 640, 0, 500, 360, 0, 0, 1]},
        "distortion_coefficients": {"data": [0, 0, 0, 0, 0]},
    }))
    with pytest.raises(ValueError):
        load_camera_calibration(bad_yaml)

    good_yaml = tmp_path / "good.yaml"
    good_yaml.write_text(yaml.safe_dump({
        "image_width": 320, "image_height": 240, "camera_name": "obsbot_test",
        "camera_matrix": {"data": [220.0, 0.0, 160.0, 0.0, 220.0, 120.0, 0.0, 0.0, 1.0]},
        "distortion_coefficients": {"data": [0.0, 0.0, 0.0, 0.0, 0.0]},
    }))
    c = load_camera_calibration(good_yaml)
    assert c.fx == 220.0 and c.cx == 160.0


def test_ground_projection_and_invalid_ray_rejection():
    K = np.array([[220.0, 0.0, 160.0], [0.0, 220.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    calib = CameraCalibration(320, 240, "pinhole", K, np.zeros(5), "plumb_bob")
    proj = CalibratedGroundProjector(calib, mount_pitch_deg=-35.0, max_range_m=4.0)

    # Center ray pitched -35 deg at 1.0 m height -> 1.0 / tan(35 deg) ~= 1.428 m
    xf, yl, valid = proj.ground_points(np.array([160.0, 160.0]), np.array([120.0, 0.0]), height_m=1.0)
    assert valid[0] is np.True_
    assert abs(float(xf[0]) - (1.0 / np.tan(np.radians(35.0)))) < 0.01
    assert abs(float(yl[0])) < 0.01
    # Top row (v=0) is above horizon -> rejected
    assert valid[1] is np.False_

    # Invalid height rejected
    _, _, valid_bad = proj.ground_points(np.array([160.0]), np.array([120.0]), height_m=0.0)
    assert valid_bad[0] is np.False_


def test_segmentation_distance_birdseye_and_undistort():
    calib = _synthetic_calib()
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    img[130:, :, :] = (160, 160, 160)  # floor
    img[:130, :, :] = (30, 30, 40)     # wall
    und = undistort_image(img, calib)
    assert und.shape == img.shape

    seg = AdaptiveFloorWallSegmenter()
    res = seg.segment(und)
    assert res["confidence"] > 0.3
    vr = res["wall_rows"] >= 0
    assert np.sum(vr) > 20

    proj = CalibratedGroundProjector(calib, mount_pitch_deg=-35.0)
    xf, yl, vm = proj.ground_points(res["cols"][vr], res["wall_rows"][vr], height_m=1.0)
    geom = analyze_geometry_and_structures(xf, yl, vm, res["col_conf"][vr])
    assert geom["frontal_m"] is not None
    bird = render_birdseye_view(xf, yl, vm, geom)
    assert bird.shape == (420, 420, 3)


def test_optical_flow_survivor_and_accuracy_metrics():
    tracker = SparseOpticalFlowTracker()
    rng = np.random.default_rng(7)
    f1 = rng.integers(40, 200, size=(240, 320, 3), dtype=np.uint8)
    f2 = np.roll(f1, shift=6, axis=1)
    assert tracker.update(f1)["status"] == "INIT"
    out = tracker.update(f2, height_m=1.0, fy_px=220.0)
    assert out["status"] == "TRACKING"
    assert abs(out["dx_px"] - 6.0) < 1.5

    # Red survivor candidate in BGR
    simg = np.zeros((240, 320, 3), dtype=np.uint8)
    cv2.rectangle(simg, (100, 100), (140, 150), (0, 0, 230), -1)
    cands = detect_survivor_candidates(simg)
    assert len(cands) == 1

    m = compute_accuracy_metrics([
        {"gt_m": 1.0, "estimated_m": 1.05},
        {"gt_m": 1.5, "estimated_m": 1.45},
        {"gt_m": 2.0, "estimated_m": None},
    ])
    assert m["valid_count"] == 2 and m["detection_rate"] == 0.667 and m["mae_m"] == 0.05


def test_gcs_bridge_stale_and_uncalibrated_behavior():
    st = SharedCameraState(stale_timeout_s=0.05, calib_path=None)
    assert st.snapshot_status()["status"] == "OFFLINE"
    assert st.last_perc_summary["calibrated"] is False
    assert st.get_fresh_jpeg("combined") is None


def test_out_of_fov_rejection_for_bench_geometry():
    # At h=0.76m, pitch=-21.07deg, bottom of 720p frame is ~0.84m; 0.50m is below bottom FOV, >4.0m exceeds max_range_m.
    calib = _synthetic_calib(1280, 720)
    # Use realistic 933px focal length matching OBSBOT 720p
    K = np.array([[934.2, 0.0, 635.7], [0.0, 932.8, 355.1], [0.0, 0.0, 1.0]], dtype=np.float64)
    calib = CameraCalibration(1280, 720, "obsbot_720p", K, np.zeros(5), "plumb_bob")
    proj = CalibratedGroundProjector(calib, mount_pitch_deg=-21.07, max_range_m=4.0)

    # Bottom row v=719 is ~0.84m (cannot see 0.50m); top row v=0 is above horizon (rejected);
    # row v=410 is ~1.15m (valid); row v=110 is >4.0m (rejected by max_range_m=4.0)
    xf, yl, valid = proj.ground_points(
        np.array([635.7, 635.7, 635.7, 635.7]),
        np.array([719.0, 410.0, 110.0, 0.0]),
        height_m=0.76,
        already_undistorted=True,
    )
    assert valid[0] is np.True_ and float(xf[0]) > 0.75  # 0.50 m is physically outside bottom FOV
    assert valid[1] is np.True_ and 1.5 < float(xf[1]) < 1.8  # v=410 projects to ~1.67 m
    assert valid[2] is np.False_  # > 4.0 m rejected
    assert valid[3] is np.False_  # above horizon rejected


def test_side_obstacle_does_not_trigger_false_doorway():
    # Simulate 1.50 m frontal wall with a 1.05 m side cabinet on the right (must NOT be OPENING_OR_DOORWAY)
    n = 40
    y_left = np.linspace(1.0, -1.0, n)
    x_fwd = np.full(n, 1.50)
    x_fwd[-10:] = 1.05  # right-side cabinet
    geom = analyze_geometry_and_structures(x_fwd, y_left, np.ones(n, dtype=bool), np.ones(n))
    assert geom["classification"] != "OPENING_OR_DOORWAY"

    # Simulate true flanked doorway gap in frontal sector
    x_door = np.full(n, 1.20)
    x_door[17:23] = 2.60
    geom_door = analyze_geometry_and_structures(x_door, y_left, np.ones(n, dtype=bool), np.ones(n))
    assert geom_door["classification"] == "OPENING_OR_DOORWAY"


def test_native_v4l2_camera_info_loader(tmp_path):
    from obsbot_v4l2_pub import build_camera_info_msg

    calib_p = Path(__file__).resolve().parents[1] / "calibration" / "obsbot_meet_se_720p.yaml"
    info = build_camera_info_msg(str(calib_p), "camera_optical_frame", 1280, 720)
    assert info.width == 1280 and info.height == 720
    assert info.k[0] > 900.0 and info.header.frame_id == "camera_optical_frame"


def test_yolox_human_detector_grid_and_blank_frame():
    from obsbot_human_detector import YoloxHumanDetector, _build_yolox_grids

    grids, strides = _build_yolox_grids(416)
    assert grids.shape == (3549, 2)
    assert strides.shape == (3549, 1)

    det = YoloxHumanDetector(conf_threshold=0.40, num_threads=1)
    blank = np.zeros((360, 640, 3), dtype=np.uint8)
    dets, infer_ms = det.detect_bgr(blank, coord_scale=2.0)
    assert dets == []
    assert infer_ms > 0.0

    ok, enc = cv2.imencode(".jpg", np.zeros((720, 1280, 3), dtype=np.uint8))
    assert ok
    dets_c, infer_ms_c, w, h = det.detect_compressed(enc.tobytes())
    assert dets_c == []
    assert infer_ms_c > 0.0
    assert (w, h) == (1280, 720)


def test_gcs_bridge_external_detections_state():
    from obsbot_gcs_bridge import SharedCameraState

    st = SharedCameraState(calib_path="")
    sample = [{"class": "person", "class_id": 0, "confidence": 0.85, "bbox_xywh": [50, 100, 120, 300]}]
    st.update_external_detections(sample)
    assert len(st.external_detections) == 1
    assert st.external_detections[0]["class"] == "person"
    assert st.external_det_mono > 0.0

