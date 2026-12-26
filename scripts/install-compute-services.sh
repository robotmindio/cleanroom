#!/usr/bin/env bash
# Install the compute-side boot service (lekiwi-stack.service): the ROS
# bringup -- Nav2, RTAB-Map, MoveIt, RMF, rosbridge -- wherever it should run. The
# robot's own computer and a separate desk machine are both fine, and the
# device half (motors + cameras) can sit on either one.
#
# Usage: scripts/install-compute-services.sh [--remote DEVICE_ADDR] [--rosbridge-tailnet]
#        [--service-user USER] [--workspace PATH] [--curve-dir PATH] [--no-start]
#   no --remote and no LEKIWI_ROBOT_HOST in .env: the device side runs here too; the stack is
#                 ordered after lekiwi-host.service and starts once its ZMQ
#                 port answers (profile:=wired).
#   --remote    : motors and cameras live on DEVICE_ADDR instead; compressed
#                 frames stream from there and relays in the bringup expand
#                 them into the same canonical topics. The device-side LD06
#                 service is relayed by default too.
#   --no-start  : enable the stack but leave a stopped one stopped (deploy-split.sh
#                 refreshes it between stopping and restarting the robot).
#
# Re-run any time the split changes; both installers are idempotent. A running
# stack is restarted only when its unit, drop-in or launch arguments changed.
set -Eeuo pipefail

PROJECT_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
UNIT_DIR=/etc/systemd/system
# shellcheck disable=SC1091 # PROJECT_ROOT is resolved above, not a fixed source path.
source "$PROJECT_ROOT/scripts/lib/runtime-common.sh"
load_lekiwi_env "$PROJECT_ROOT/.env"

trap 'printf "error: installer failed at line %s\n" "$LINENO" >&2' ERR

REMOTE=${LEKIWI_ROBOT_HOST:-}
SERVICE_USER_ARG=""
WORKSPACE_ARG=""
CURVE_DIR_ARG=""
ROSBRIDGE_TAILNET=false
START_STACK=true
while [[ $# -gt 0 ]]; do
  case $1 in
    --remote)
      [[ $# -ge 2 ]] || die "--remote needs a device address"
      REMOTE=$2
      shift 2
      ;;
    --service-user)
      [[ $# -ge 2 ]] || die "--service-user needs a user name"
      SERVICE_USER_ARG=$2
      shift 2
      ;;
    --workspace)
      [[ $# -ge 2 ]] || die "--workspace needs an absolute path"
      WORKSPACE_ARG=$2
      shift 2
      ;;
    --curve-dir)
      [[ $# -ge 2 ]] || die "--curve-dir needs an absolute key directory"
      CURVE_DIR_ARG=$2
      shift 2
      ;;
    --rosbridge-tailnet)
      ROSBRIDGE_TAILNET=true
      shift
      ;;
    --no-start)
      START_STACK=false
      shift
      ;;
    *) die "unknown argument: $1 (usage: $0 [--remote DEVICE_ADDR] [--service-user USER] [--workspace PATH] [--curve-dir PATH] [--rosbridge-tailnet] [--no-start])" ;;
  esac
done
[[ -z $REMOTE || $REMOTE =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || \
  die "--remote must be a hostname or IPv4 address without whitespace"

# shellcheck disable=SC1091 # PROJECT_ROOT is resolved above, not a fixed source path.
source "$PROJECT_ROOT/scripts/lib/service-install-common.sh"
# shellcheck disable=SC1091 # PROJECT_ROOT is resolved above, not a fixed source path.
source "$PROJECT_ROOT/scripts/lib/service-install-revision.sh"
resolve_service_user "$SERVICE_USER_ARG"
resolve_service_paths "$WORKSPACE_ARG" "" true false

# Keep CURVE enabled on routine service refreshes once keys are installed.
[[ -n $CURVE_DIR_ARG || ! -d $LEKIWI_SERVICE_HOME/.config/lekiwi/curve ]] || \
  CURVE_DIR_ARG=$LEKIWI_SERVICE_HOME/.config/lekiwi/curve

host_unit="$UNIT_DIR/lekiwi-host.service"
cameras_unit="$UNIT_DIR/lekiwi-cameras.service"
lidar_unit="$UNIT_DIR/lekiwi-lidar.service"
topology_dir="$UNIT_DIR/lekiwi-stack.service.d"
topology_conf="$topology_dir/topology.conf"

curve_args=""
if [[ -n $CURVE_DIR_ARG ]]; then
  [[ $CURVE_DIR_ARG == /* && $CURVE_DIR_ARG != *[[:space:]]* ]] || \
    die "--curve-dir must be an absolute path without whitespace"
  curve_client_secret="$CURVE_DIR_ARG/clients/driver.key_secret"
  curve_server_public="$CURVE_DIR_ARG/server.key"
  [[ -f $curve_client_secret && -f $curve_server_public ]] || \
    die "--curve-dir does not contain clients/driver.key_secret and server.key"
  curve_args="curve_client_secret_key_file:=$curve_client_secret curve_server_public_key_file:=$curve_server_public"
fi

if [[ -n $REMOTE ]]; then
  # There is no local host to depend on. The base unit is remote-safe; remove
  # any local-topology dependency left by an earlier installation.
  log "Remote topology: stack reaches the host at $REMOTE over the network"
  remove_unit_config "$topology_conf" lekiwi-stack.service
  if [[ -f $host_unit ]]; then
    log "warning: device services are also installed on this machine -- an"
    log "unusual split. If the devices are actually here, drop --remote."
  fi
  STACK_ARGS="profile:=split remote_ip:=$REMOTE start_moveit:=true"
else
  # All-in-one: add the local motor host dependency. systemd dependencies
  # cannot be removed by an empty drop-in, so the base unit has none.
  as_root mkdir -p "$topology_dir"
  printf -v topology '%s\n' "[Unit]" "Requires=lekiwi-host.service" \
    "PartOf=lekiwi-host.service" "After=lekiwi-host.service"
  install_unit_config "$topology_conf" lekiwi-stack.service "$topology"
  if [[ -f $cameras_unit ]]; then
    # The camera publisher service owns this machine's USB cameras. Letting the
    # stack open them again would fight it for the devices (v4l2 allows one
    # reader), so the stack takes the same compressed stream a remote machine
    # would -- over loopback.
    log "Camera publisher service found here: stack takes its frames over"
    log "loopback, so each USB device keeps exactly one reader."
    STACK_ARGS="profile:=split remote_ip:=127.0.0.1"
  else
    if [[ ! -f $host_unit ]]; then
      log "No device services here yet. If the motors and cameras end up on"
      log "this machine, also run: scripts/install-device-services.sh"
      log "Until something answers on :5555 the stack will keep retrying."
    fi
    # The standard device installer owns the LD06 serial port through its
    # service, even when this compute stack shares the same machine.
    [[ -f $lidar_unit ]] && STACK_ARGS="profile:=wired-lidar-service" || STACK_ARGS="profile:=wired"
  fi
fi

# Device sensors cross the network through the mutual-TLS zenoh bridge; make sure both
# ends have their identities (a no-op once they are installed).
if [[ $STACK_ARGS == profile:=split* || $STACK_ARGS == profile:=wired-lidar-service ]]; then
  log "Ensuring the zenoh bridge TLS identities"
  as_root "$PROJECT_ROOT/scripts/setup-zenoh-tls.sh" --user "$LEKIWI_SERVICE_USER" "${REMOTE:-local}"
fi

[[ -z $curve_args ]] || STACK_ARGS="${STACK_ARGS:+$STACK_ARGS }$curve_args"

if [[ $ROSBRIDGE_TAILNET == true ]]; then
  command -v tailscale >/dev/null || die "--rosbridge-tailnet requires tailscale"
  tailnet_ip=$(tailscale ip -4)
  [[ $tailnet_ip =~ ^[0-9]+([.][0-9]+){3}$ ]] || \
    die "tailscale did not return one IPv4 address"
  STACK_ARGS="${STACK_ARGS:+$STACK_ARGS }start_rosbridge:=true rosbridge_address:=$tailnet_ip"
fi

if [[ -n $REMOTE ]]; then
  log "Installing lekiwi-stack.service (--remote $REMOTE, device LD06)"
elif [[ $STACK_ARGS == profile:=split* ]]; then
  log "Installing lekiwi-stack.service (camera and lidar services over loopback)"
elif [[ $STACK_ARGS == profile:=wired-lidar-service* ]]; then
  log "Installing lekiwi-stack.service (local cameras and lidar service)"
else
  log "Installing lekiwi-stack.service (local cameras)"
fi
# A changed resource slice applies to the stack only after it restarts.
slice_before=$(as_root sha256sum "$UNIT_DIR/lekiwi.slice" 2>/dev/null || true)
render_systemd_unit "$PROJECT_ROOT/systemd/lekiwi.slice" "$UNIT_DIR/lekiwi.slice"
[[ $slice_before == "$(as_root sha256sum "$UNIT_DIR/lekiwi.slice")" ]] || queue_restart lekiwi-stack.service
install_unit lekiwi-awake.service
install_unit lekiwi-stack.service
log "Installing ROS log rotation"
install_log_rotation
log "Installing disk hygiene"
install_disk_hygiene
as_root "$PROJECT_ROOT/scripts/install-time-sync.sh" compute ${REMOTE:+"$REMOTE"}
log "Validating rendered systemd unit"
verify_systemd_units lekiwi.slice lekiwi-awake.service lekiwi-stack.service
verify_systemd_units lekiwi-ros-logrotate.service lekiwi-ros-logrotate.timer \
  lekiwi-disk-hygiene.service lekiwi-disk-hygiene.timer

stack_env=/etc/default/lekiwi-stack
printf -v stack_config '# Written by scripts/install-compute-services.sh.\nLEKIWI_STACK_ARGS=%s\n' "$STACK_ARGS"
install_unit_config "$stack_env" lekiwi-stack.service "$stack_config"

log "Disabling Wi-Fi power saving on the telemetry receiver"
as_root "$PROJECT_ROOT/scripts/install-wifi-powersave.sh"

# Superseded by the root-owned native inhibitor unit, without a Polkit grant.
as_root rm -f /etc/polkit-1/rules.d/49-lekiwi-sleep.rules

log "Reloading systemd and enabling lekiwi-stack.service"
as_root systemctl daemon-reload
# Restart first: try-restart skips a stopped stack, which enable --now then starts
# once, already with the new configuration. An unchanged running stack is left alone.
# shellcheck disable=SC2119 # blocking on purpose: the stack must be up before enable --now
restart_changed_units
if [[ $START_STACK == true ]]; then
  as_root systemctl enable --now lekiwi-stack.service
else
  as_root systemctl enable lekiwi-stack.service
fi
as_root systemctl enable --now lekiwi-ros-logrotate.timer lekiwi-disk-hygiene.timer

log "Granting $LEKIWI_SERVICE_USER non-interactive deployment control"
as_root "$PROJECT_ROOT/scripts/install-deploy-sudoers.sh" compute --user "$LEKIWI_SERVICE_USER"
record_service_fingerprint compute

cat <<EOF
Done. Check on it with:
  systemctl status lekiwi-stack.service
  journalctl -u lekiwi-stack.service -f

This installer rewrites $(printf %q "$stack_env") on every run (deploy-split.sh
runs it again whenever the service configuration changes), so do not add launch
arguments there. Extra ones (slam_mode:=localization and friends) belong in a
drop-in, which the installer leaves alone:
  sudo systemctl edit lekiwi-stack.service
    [Service]
    ExecStart=
    ExecStart=$PROJECT_ROOT/scripts/ros-start.sh \$LEKIWI_STACK_ARGS slam_mode:=localization
EOF
if [[ -n $REMOTE ]]; then
  cat <<EOF
Camera calibration lives on the device machine (ros-cameras.sh refuses to
publish without it) and crosses the network with the frames, so nothing
camera-related is needed on this one.
EOF
fi
