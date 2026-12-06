#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 || ( $# -eq 2 && $2 != --wire-only ) ]]; then
  echo "Usage: bash tools/observe.sh RUN_DIR [--wire-only]" >&2
  exit 2
fi
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
run=$1
mkdir -p "$run"
if [[ -e "$run/wire.jsonl" || -e "$run/geometry.jsonl" ]]; then
  echo "Use a new run directory for each session." >&2
  exit 2
fi
export PYTHONPATH="$root/src:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
lidar=${FIELD_LIDAR_TOPIC:-/livox/lidar}
geometry=${FIELD_GEOMETRY_TOPIC:-/field/lidar_geometry}
analysis=()
if [[ "${2:-}" != --wire-only ]]; then
  analysis+=(--scan-gap "$lidar" "$run/scan_gaps.jsonl"
    --topic "$geometry" sensor_msgs/PointCloud2
    --raw-geometry "$geometry" "$run/geometry.jsonl" --return-loss)
fi
exec python3 -B -m slam_recovery.ros.wire_observer \
  --run-id "$(basename "$run")" --output "$run/wire.jsonl" \
  --topic "$lidar" livox_ros_driver2/CustomMsg \
  --topic "${FIELD_IMU_TOPIC:-/livox/imu}" sensor_msgs/Imu \
  --topic "${FIELD_ODOM_TOPIC:-/Odometry}" nav_msgs/Odometry \
  "${analysis[@]}"
