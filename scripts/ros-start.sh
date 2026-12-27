#!/usr/bin/env bash
# Bring up the full ROS stack against the real robot.
# Usage: scripts/ros-start.sh [extra launch args...]
#   scripts/ros-start.sh                                    # navigate the saved map
#   scripts/ros-start.sh slam_mode:=mapping                 # build the first map explicitly
#   scripts/ros-start.sh start_rmf:=false                   # Nav2 only
# Override per machine: LEKIWI_FRONT, LEKIWI_WS. The Astra serial is pinned
# in config/hardware.yaml so the safety camera cannot be selected ad hoc.
# The LeRobot host must already be running -- `scripts/robot-host.sh` on the robot.
set -Eeuo pipefail

cd "$(dirname "$0")/.."
# shellcheck source=/dev/null
source scripts/lib/runtime-common.sh
load_lekiwi_env
# By default the robot stays armed after a failure; only the strict opt-in is passed on.
[[ ${LEKIWI_DISARM_ON_FAILURE:-false} != true ]] || set -- safety_policy:=strict "$@"
profile=wired
launch_args=()
remote_ip_set=false
for arg in "$@"; do
  case $arg in
    profile:=*) profile=${arg#profile:=} ;;
    mode:=*|camera_source:=*|lidar_source:=*)
      echo "$0: use profile to select deployment topology instead of ${arg%%:=*}" >&2
      exit 2
      ;;
    remote_ip:=*) remote_ip_set=true; launch_args+=("$arg") ;;
    *) launch_args+=("$arg") ;;
  esac
done
case $profile in
  wired|wired-lidar-service) ;;
  split)
    if ! $remote_ip_set && [[ -n ${LEKIWI_ROBOT_HOST:-} ]]; then
      launch_args+=("remote_ip:=$LEKIWI_ROBOT_HOST")
    fi
    ;;
  *) echo "$0: expected profile wired, wired-lidar-service, or split" >&2; exit 2 ;;
esac
set -- "${launch_args[@]}"
# Exec preserves this PID through the ROS launcher.
runtime_dir="${LEKIWI_RUNTIME_DIR:-${LEKIWI_LOGS:-$HOME/.ros/lekiwi}/runtime}"
mkdir -p "$runtime_dir"
chmod 700 "$runtime_dir"
printf '%s\n' "$$" > "$runtime_dir/stack.pid"
if [[ ${LEKIWI_SLEEP_INHIBITED:-false} == true ]]; then
  export LEKIWI_DEPLOYMENT_CONTRACT="$runtime_dir/launch-contract.json"
fi
# ROS's own setup.bash reads unset variables (AMENT_TRACE_SETUP_FILES and friends),
# so `set -u` has to stand down for the sourcing.
set +u
# shellcheck source=/dev/null
source scripts/setup.bash
set -u

# /dev/videoN shifts on every USB re-enumeration and on a laptop video0 is the built-in
# webcam, so resolve the front camera by its device name -- same glob as ros-cameras.sh.
# A workstation using a remote LeKiwi host has no local camera at all.
# The writer, launcher and motor host share the same validated calibration reader.
calibration_args=()
calibration_output=$(python3 -m lekiwi_rmf.launch_calibration "$@")
if [[ -n $calibration_output ]]; then
  mapfile -t calibration_args <<< "$calibration_output"
fi

if [[ $profile != split ]]; then
  FRONT="${LEKIWI_FRONT:-$(first_match '/dev/v4l/by-id/*WEBCAM*-video-index0')}"
  [ -n "$FRONT" ] || { echo "$0: no front camera found -- set LEKIWI_FRONT or select profile:=split for service-owned cameras" >&2; exit 1; }
  # The wrist camera is optional: unplugged, or LEKIWI_WRIST=none, and the stack runs without it.
  WRIST="${LEKIWI_WRIST:-$(first_match '/dev/v4l/by-id/*JYU2C*-video-index0')}"
  require_camera_calibration
else
  FRONT=none
  WRIST=none
fi

front_camera_info="file://${LEKIWI_CAMERA_INFO:-$HOME/.ros/camera_info/lekiwi_front.yaml}"
wrist_camera_info="file://${LEKIWI_WRIST_CAMERA_INFO:-$HOME/.ros/camera_info/lekiwi_wrist.yaml}"

# The managed service waits for its companion lease; manual launches acquire their own.
sleep_inhibitor=()
if [[ ${LEKIWI_SLEEP_INHIBITED:-false} != true ]]; then
  sleep_inhibitor=(/usr/bin/python3 scripts/inhibit-robot-sleep.py)
fi
exec "${sleep_inhibitor[@]}" ros2 launch lekiwi_rmf bringup.launch.py profile:="$profile" \
  camera_device:="$FRONT" wrist_camera_device:="${WRIST:-none}" \
  camera_info_url:="$front_camera_info" wrist_camera_info_url:="$wrist_camera_info" \
  "${calibration_args[@]}" "$@"
