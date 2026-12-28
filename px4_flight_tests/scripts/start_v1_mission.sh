#!/usr/bin/env bash
# Unified GCS-free startup workflow for Autonomous Flight V1 (telemetry-only mode).
# Safety: COMMAND_TRANSMISSION_ENABLED remains False; never arms or transmits setpoints.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
FCU_DEV="/dev/serial/by-id/usb-YARI_YARI_FMU_v6X.x_0-if00"
DURATION_S="${1:-20.0}"
MAV_PID_FILE="/tmp/nidar_v1_mavros.pid"
LOG_DIR="$ROOT_DIR/logs"

if [[ ! -e "$FCU_DEV" ]]; then
  echo "ERROR: Physical YARI FCU not found at $FCU_DEV"
  exit 1
fi

mkdir -p "$LOG_DIR"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0

cleanup() {
  "$SCRIPT_DIR/stop_v1_mission.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

echo "[1/3] Starting MAVROS (ROS_DOMAIN_ID=0, FCU=$FCU_DEV:115200)..."
ros2 launch mavros px4.launch "fcu_url:=${FCU_DEV}:115200" >"$LOG_DIR/mavros_v1_runtime.log" 2>&1 &
MAV_PID=$!
echo "$MAV_PID" > "$MAV_PID_FILE"

echo "[2/3] Waiting for MAVROS /mavros/state connection..."
sleep 8

echo "[3/3] Starting autonomous_flight_v1_node.py (--mode telemetry-only, duration=${DURATION_S}s)..."
python3 "$SCRIPT_DIR/autonomous_flight_v1_node.py" \
  --mode telemetry-only \
  --config "$ROOT_DIR/config/baro_altitude_hold_10s.json" \
  --log-dir "$LOG_DIR" \
  --duration "$DURATION_S"
