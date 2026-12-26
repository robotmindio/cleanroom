#!/usr/bin/env bash
# Publish the LD06 attached to this device machine for the compute stack.
set -Eeuo pipefail

cd "$(dirname "$0")/.."
# shellcheck source=/dev/null
source scripts/lib/runtime-common.sh
# shellcheck source=/dev/null
source scripts/lib/self-heal.sh
load_lekiwi_env
source_device_ros_env

PORT=${LEKIWI_LIDAR_PORT:-$(python3 -c 'from lekiwi_rmf.launch_validation import LD06_SERIAL_PORT; print(LD06_SERIAL_PORT)')}
if [[ ! -e $PORT ]]; then
  echo "$0: waiting for LD06 serial port: $PORT" >&2
  until [[ -e $PORT ]]; do
    sleep 2
  done
fi

self_heal "$PORT"
exec ros2 run ldlidar_stl_ros2 ldlidar_stl_ros2_node --ros-args \
  -p product_name:=LDLiDAR_LD06 -p topic_name:=/pi/lidar/scan \
  -p frame_id:=laser -p port_name:="$PORT" -p port_baudrate:=230400
