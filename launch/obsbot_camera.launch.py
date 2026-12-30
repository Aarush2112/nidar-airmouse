#!/usr/bin/env python3
"""ROS 2 Jazzy launch file for OBSBOT Meet SE camera + health diagnostics.

Features:
- Resolves persistent /dev/v4l/by-id/... symlink to real /dev/videoN (works around usb_cam 0.8.1 relative symlink bug).
- Locks focus, zoom, pan, and tilt via v4l2-ctl (disables dynamic cropping/zoom/autofocus).
- Launches usb_cam under /obsbot namespace with sensor_data QoS isolation.
- Launches obsbot_health_monitor.py publishing /obsbot/health.
- Publishes base_link -> camera_link -> camera_optical_frame TF2 ONLY if config/nidar_camera_mount.yaml has measured: true.
"""

import math
import os
from pathlib import Path
import subprocess
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BY_ID = "/dev/v4l/by-id/usb-Remo_Tech_Co.__Ltd._OBSBOT_Meet_SE-video-index0"
DEFAULT_CONFIG = str(REPO_ROOT / "config" / "obsbot_meet_se.yaml")
DEFAULT_MOUNT = str(REPO_ROOT / "config" / "nidar_camera_mount.yaml")


def _configure_v4l2_controls(dev: str) -> None:
    """Disable autofocus/zoom/pan/tilt on OBSBOT Meet SE if v4l2-ctl is available."""
    ctrls = (
        "focus_automatic_continuous=0,"
        "focus_absolute=33,"
        "zoom_absolute=0,"
        "pan_absolute=0,"
        "tilt_absolute=0"
    )
    try:
        subprocess.run(
            ["v4l2-ctl", "-d", dev, "--set-ctrl", ctrls],
            check=False,
            capture_output=True,
            timeout=2.0,
        )
    except Exception:
        pass


def _launch_setup(context, *args, **kwargs):
    by_id_path = LaunchConfiguration("device_by_id").perform(context)
    cfg_path = LaunchConfiguration("config_file").perform(context)
    mount_path = LaunchConfiguration("mount_file").perform(context)
    calib_path = LaunchConfiguration("calibration_file").perform(context)
    launch_gcs_bridge = LaunchConfiguration("launch_gcs_bridge").perform(context).lower() == "true"
    launch_human_detector = LaunchConfiguration("launch_human_detector").perform(context).lower() == "true"
    use_native_mjpeg = LaunchConfiguration("use_native_mjpeg").perform(context).lower() == "true"
    perc_hz = LaunchConfiguration("perception_hz").perform(context)

    if not os.path.exists(by_id_path):
        raise RuntimeError(f"OBSBOT Meet SE persistent device not found: {by_id_path}")

    real_dev = os.path.realpath(by_id_path)
    _configure_v4l2_controls(real_dev)

    extra_params = {"video_device": real_dev}
    if calib_path and os.path.isfile(calib_path):
        extra_params["camera_info_url"] = f"file://{os.path.abspath(calib_path)}"

    if use_native_mjpeg:
        cam_action = ExecuteProcess(
            cmd=[
                sys.executable, str(REPO_ROOT / "scripts" / "obsbot_v4l2_pub.py"),
                "--device", by_id_path, "--calib", calib_path,
            ],
            output="screen",
        )
    else:
        cam_action = Node(
            package="usb_cam",
            executable="usb_cam_node_exe",
            namespace="obsbot",
            name="usb_cam",
            output="screen",
            parameters=[cfg_path, extra_params],
            respawn=True,
            respawn_delay=3.0,
        )

    actions = [
        cam_action,
        ExecuteProcess(
            cmd=[sys.executable, str(REPO_ROOT / "scripts" / "obsbot_health_monitor.py")],
            output="screen",
        ),
    ]
    if launch_gcs_bridge:
        sw = LaunchConfiguration("stream_width").perform(context)
        sh = LaunchConfiguration("stream_height").perform(context)
        jq = LaunchConfiguration("jpeg_quality").perform(context)
        mf = LaunchConfiguration("max_stream_fps").perform(context)
        bh = LaunchConfiguration("bench_height_m").perform(context)
        bp = LaunchConfiguration("bench_pitch_deg").perform(context)
        actions.append(
            ExecuteProcess(
                cmd=[
                    sys.executable, str(REPO_ROOT / "scripts" / "obsbot_gcs_bridge.py"),
                    "--stream-width", sw, "--stream-height", sh,
                    "--jpeg-quality", jq, "--max-stream-fps", mf,
                    "--height-m", bh, "--pitch-deg", bp,
                    "--perception-hz", perc_hz,
                ],
                output="screen",
            )
        )

    if launch_human_detector:
        hf = LaunchConfiguration("human_detector_fps").perform(context)
        hc = LaunchConfiguration("human_detector_conf").perform(context)
        actions.append(
            ExecuteProcess(
                cmd=[
                    sys.executable, str(REPO_ROOT / "scripts" / "obsbot_human_detector.py"),
                    "--fps", hf, "--conf", hc,
                ],
                output="screen",
            )
        )

    if os.path.isfile(mount_path):
        mount_data = yaml.safe_load(Path(mount_path).read_text()) or {}
        tf_cfg = mount_data.get("transform", {})
        coords = [tf_cfg.get(k) for k in ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")]
        if tf_cfg.get("measured") is True and all(isinstance(v, (int, float)) and math.isfinite(v) for v in coords):
            actions.append(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name="obsbot_mount_tf",
                    arguments=[
                        "--x", str(coords[0]), "--y", str(coords[1]), "--z", str(coords[2]),
                        "--roll", str(coords[3]), "--pitch", str(coords[4]), "--yaw", str(coords[5]),
                        "--frame-id", str(tf_cfg.get("parent_frame", "base_link")),
                        "--child-frame-id", str(tf_cfg.get("child_frame", "camera_link")),
                    ],
                )
            )
            actions.append(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name="obsbot_optical_tf",
                    arguments=[
                        "--x", "0", "--y", "0", "--z", "0",
                        "--roll", str(-math.pi / 2.0), "--pitch", "0", "--yaw", str(-math.pi / 2.0),
                        "--frame-id", str(tf_cfg.get("child_frame", "camera_link")),
                        "--child-frame-id", str(tf_cfg.get("optical_frame", "camera_optical_frame")),
                    ],
                )
            )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device_by_id", default_value=DEFAULT_BY_ID),
        DeclareLaunchArgument("config_file", default_value=DEFAULT_CONFIG),
        DeclareLaunchArgument("mount_file", default_value=DEFAULT_MOUNT),
        DeclareLaunchArgument(
            "calibration_file",
            default_value=str(REPO_ROOT / "calibration" / "obsbot_meet_se_720p.yaml"),
        ),
        DeclareLaunchArgument("launch_gcs_bridge", default_value="true"),
        DeclareLaunchArgument("launch_human_detector", default_value="false"),
        DeclareLaunchArgument("human_detector_fps", default_value="5.0"),
        DeclareLaunchArgument("human_detector_conf", default_value="0.40"),
        DeclareLaunchArgument("use_native_mjpeg", default_value="true"),
        DeclareLaunchArgument("perception_hz", default_value="5.0"),
        DeclareLaunchArgument("stream_width", default_value="640"),
        DeclareLaunchArgument("stream_height", default_value="360"),
        DeclareLaunchArgument("jpeg_quality", default_value="65"),
        DeclareLaunchArgument("max_stream_fps", default_value="20.0"),
        DeclareLaunchArgument("bench_height_m", default_value="0.76"),
        DeclareLaunchArgument("bench_pitch_deg", default_value="-30.0"),
        OpaqueFunction(function=_launch_setup),
    ])
