#!/usr/bin/env bash
# Clean shutdown for Autonomous Flight V1 MAVROS and supervisor processes.
set -eo pipefail

MAV_PID_FILE="/tmp/nidar_v1_mavros.pid"

pkill -f "autonomous_flight_v1_node.py" 2>/dev/null || true
if [[ -f "$MAV_PID_FILE" ]]; then
  MAV_PID="$(cat "$MAV_PID_FILE" 2>/dev/null || true)"
  if [[ -n "$MAV_PID" ]]; then
    kill "$MAV_PID" 2>/dev/null || true
    wait "$MAV_PID" 2>/dev/null || true
  fi
  rm -f "$MAV_PID_FILE"
fi
pkill -f "mavros_node" 2>/dev/null || true
echo "NIDAR V1 processes stopped."
