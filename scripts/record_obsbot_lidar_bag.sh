#!/usr/bin/env bash
# Synchronized ROS 2 bag recording for OBSBOT Meet SE, 2D LiDAR, TF02-Pro, IMU, and localization.
# Safety: Read-only recording; does not arm or publish flight commands.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
DURATION_S="${1:-20}"
OUT_DIR="${2:-$REPO_ROOT/bags/obsbot_lidar_$(date -u +%Y%m%d_%H%M%S)}"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0

mkdir -p "$(dirname "$OUT_DIR")"
echo "Recording synchronized perception bag for ${DURATION_S}s to: $OUT_DIR"

timeout "$DURATION_S" ros2 bag record -o "$OUT_DIR" \
  /obsbot/image_raw/compressed \
  /obsbot/camera_info \
  /obsbot/health \
  /obsbot/vision_consistency \
  /scan \
  /tf \
  /tf_static \
  /mavros/imu/data \
  /mavros/local_position/pose \
  /mavros/local_position/velocity_local \
  /tf02_pro/range \
  /odom_icp \
  /map || true

echo "BAG_RECORD_DONE: $OUT_DIR"