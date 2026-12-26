# Real robot

Part of the [LeKiwi README](../README.md). Network exposure and its
protection are in the README's [Network security](../README.md#network-security).

`lekiwi-stack.service` waits for `lekiwi-awake.service` to acquire a blocking
sleep inhibitor before starting ROS. The companion uses native systemd tools as
root, without a desktop login or a Polkit grant; ROS stays unprivileged. Losing
the companion stops the stack. Ordered shutdown keeps the lease until ROS has
stopped and then releases it. Manual launches acquire their own lease in the
launcher process, preserving the same PID and single-signal ROS shutdown.

The remote sensor bridge uses three mTLS connections on port 7447: scan/control,
depth/metadata and image previews. Loss or backlog in a preview stream therefore
does not hold up scan/depth on the same TCP stream. Three independent compute clients use disjoint import lists, without listeners
or scouting; their reconnect backoff is 100 ms to 1 s.
Freshness and motion gates still stop on a complete outage and recover only
when current inputs return. `test/test_zenoh_tls.py` runs a two-domain ROS/mTLS
probe when the pinned bridge is installed: startup without the device, delayed
camera and depth links that do not block scan, and reconnection of all three
clients. It is software fault injection, not a physical Wi-Fi outage trial;
remaining acceptance is in [DEFERRED.md](../DEFERRED.md).

Before anything here, bring the robot up under plain LeRobot: motor IDs,
calibration, cameras, and keyboard teleoperation. See
[HARDWARE.md](../HARDWARE.md). If teleoperation does not work there, nothing in
this section will.

Once the calibration steps below have been done once, the wired robot — motors on
the machine that runs ROS — comes up with one command:

```bash
scripts/up.sh
```

It starts the LeRobot host, waits for the nine servos to answer, and brings up the
ROS navigation stack; logs land in `~/.ros/lekiwi`. Run `scripts/rviz.sh` to watch it. With
`LEKIWI_DISARM_ON_FAILURE=true` real mode stays motion-denied until the production
safety supervisor has current healthy inputs and `config/safety_acceptance.yaml`
has been replaced by a validated physical acceptance record; by default the
supervisor only reports them. A successful launch alone does not mean the robot
is safe to move. On the 4 GB robot computer, MoveIt and RViz are intentionally
opt-in so they cannot starve camera safety. In a split deployment, the compute
installer and `scripts/workstation-up.sh` enable MoveIt on the workstation by
default.

With a robot computer holding the devices, its half runs there instead:

```bash
scripts/pi-up.sh                 # on the robot computer
scripts/workstation-up.sh        # on the workstation
```

`pi-up.sh` starts the motor host, cameras, LD06, Astra, and zenoh sensor bridge.
`workstation-up.sh` starts the ROS stack (MoveIt, remote cameras and lidar) and
RViz against the robot named by `LEKIWI_ROBOT_HOST`; pass the address as the first
argument to override it, and any following `name:=value` arguments go to the ROS
launch file, e.g. `scripts/workstation-up.sh slam_mode:=localization`. The device
half has to be up first — the driver gives up and exits if no host answers on
`5555/tcp`. `scripts/ros-stop.sh` stops what `up.sh`, `pi-up.sh` and
`workstation-up.sh` started; it never touches systemd-owned units, only reports
them.

## Configuration

Real RGB-D-plus-scan SLAM accepts samples only with a fresh measured travel stow
on `/safety/arm_stowed`; its first map must describe the room, not the gripper
covering the camera. Mapping input pauses during manipulation and resumes at
stow. Raw range and camera safety topics continue throughout. With an empty
database, RTAB-Map/Nav2 startup waits for this posture; the arm remains usable.
The cameras face different directions. Installed `pointcloud_to_depthimage` and
`rgbd_sync` nodes provide two calibrated views: Astra RGB with its own dense
registered depth, and front RGB with visible returns projected from the fused
Astra/LD06 cloud. Raw RGB is rectified inside RTAB-Map. The Pi sends compact
points, JPEG RGB and lossless PNG depth; both Astra images are capped at 2 Hz.
RTAB-Map receives both
views and the fused range cloud. Visual registration supplies the global pose hypothesis
and ICP refines it. RGB with an unregistered scan cloud alone does not create
the metric visual features required for restart relocalization.

Copy `.env.example` to `.env` in the repository root. Scripts read exactly three
keys from it: `LEKIWI_ROBOT_HOST` (the robot computer's hostname or IPv4 address,
used by `workstation-up.sh`, `ros-start.sh`, `deploy-split.sh` and the compute
installer), `LEKIWI_DISARM_ON_FAILURE` (`true` or `false`) and
`LEKIWI_WIFI_COUNTRY` (the two-letter Wi-Fi regulatory country, default `ID`,
applied by `install.sh` and `install-device-services.sh`). A value already
present in the environment wins. Every other `LEKIWI_*` override (`LEKIWI_WS`,
`LEKIWI_LOGS`, `LEKIWI_FRONT`, `LEKIWI_WRIST`, `LEKIWI_PORT`, `LEKIWI_ID`,
`LEKIWI_STACK_ARGS`, ...) is honoured only as an environment variable; the same
name in `.env` is ignored. Under systemd the compute stack's extra launch
arguments live in `/etc/default/lekiwi-stack` (`LEKIWI_STACK_ARGS`), written by
the installer.

## Boot services

The bringup splits into services named for what they own rather than which
computer they run on. Every topology works: everything on the robot's
computer, devices there and compute on a desk machine, or a wired robot with
both on one desktop.

```bash
scripts/install-device-services.sh          # where motors and cameras plug in
scripts/install-compute-services.sh         # where the ROS stack should run
```

Both installers require a non-root service account. When run through `sudo`,
the invoking account is selected; a direct root invocation must name it. Use
these explicit options when the workspace or virtual environment is not under
the account's default paths:

```bash
sudo scripts/install-device-services.sh \
  --service-user "$USER" --workspace "$HOME/lekiwi_ws" \
  --lerobot-venv "$HOME/lekiwi_ws/.venv-lerobot"
sudo scripts/install-compute-services.sh \
  --service-user "$USER" --workspace "$HOME/lekiwi_ws"
```

Both fail early if the selected workspace or LeRobot Python is missing. They
render, verify, reload, and enable the units.

For a split device/compute deployment, install the device units on the motor
machine, then configure the compute machine with:

```bash
# From the compute machine: -t lets the device's sudo ask for the one-time
# bootstrap password.
ssh -t USER@DEVICE_IP 'cd /path/to/cleanroom && sudo ./scripts/install-device-services.sh'

# On the compute machine.
sudo scripts/install-compute-services.sh --service-user "$USER" \
  --workspace "$HOME/lekiwi_ws" --remote DEVICE_IP
```

With `LEKIWI_ROBOT_HOST` set in `.env` the compute installer uses it as
`--remote`. After changing it, reinstall that compute service with
`scripts/reinstall-compute.sh`. The installers restart a running service only
when its unit file or installed configuration changed.

Units installed:

| Machine | Unit | Owns |
| --- | --- | --- |
| Device | `lekiwi-host.service` | The motor bus, camera-less: motion on `5555/tcp`, observations on `5556/tcp`, torque safety on `5557/tcp` |
| Device | `lekiwi-cameras.service` | Front and wrist cameras, published by `v4l2_camera` right where they are plugged in — never read by the motor host: one reader per device, so a stalled camera frame cannot abort the motor bus (installed when `v4l2_camera` is available) |
| Device | `lekiwi-astra.service` | The Astra Pro RGB-D publisher (installed when `astra_camera` is available) |
| Device | `lekiwi-lidar.service` | The LD06 serial port; publishes the private `/pi/lidar/scan` |
| Device | `lekiwi-zenoh.service` | Zenoh bridge exporting the sensor topics to the compute machine on `7447/tcp` |
| Compute | `lekiwi-stack.service` | The ROS bringup (`scripts/ros-start.sh`), in `lekiwi.slice` |
| Compute | `lekiwi.slice` | Keeps 2 GB of the stack's memory resident (`MemoryMin=2G`) and gives it ten times the default CPU and disk weight, so other workloads on a shared compute host cannot swap it out or starve it |
| Both | `lekiwi-ros-logrotate.timer` | ROS log rotation and the logrotate state that schedules it |
| Both | `lekiwi-disk-hygiene.timer` | Daily disk reclamation: journal, rotated system logs, package caches, release workspaces, Trash and retired RTAB-Map databases (see [operations budgets and data](operations.md#disk-budget-and-automatic-cleanup)) |

The compute installer picks the topology:

- without arguments it assumes the device side is this same machine and
  orders itself after the host, starting only once its ZMQ port answers. If a
  `lekiwi-cameras.service` is installed here too, the stack takes that
  service's compressed frames over loopback (`profile:=split`) — v4l2
  allows one reader per camera, and the service already holds them. If only
  the lidar service is installed, the installer selects `profile:=wired-lidar-service`
  so the stack opens the cameras locally and consumes the lidar stream;
- with `--remote <device-address>` it reaches a host on another machine;
  rate-limited compressed camera previews, the compact Astra cloud, and the
  device LD06's `/pi/lidar/scan` arrive through the zenoh bridge; image relays
  in the bringup expand them into
  the same canonical topics (`/scan` has the body-masked LD06 as its sole publisher
  by default), so nothing downstream can tell the topologies apart.

Both installers are re-runnable when the split changes. They install chrony via
`scripts/install-time-sync.sh compute|device`. The tracked
`config/chrony-compute.conf` makes the Lenovo the NTP server for
`192.168.110.0/24` and the device's Tailscale address `100.107.20.66`;
`config/chrony-device.conf` prefers `andres-Lenovo.local` over the LAN and
also follows the same compute host at `100.87.252.60` over Tailscale every
4–8 seconds. This keeps the shared reference reachable when the compute host
changes Wi-Fi or DHCP address. These are site settings: update both tracked
files if the hosts' identities change. UDP port 123 must be reachable on the
selected route; the LAN route also needs working mDNS resolution.
The installer owns `/etc/chrony/chrony.conf`, excludes DHCP time sources,
and replaces the earlier timesyncd/Cloudflare configuration. Corrections slew
without clock steps, including on daemon startup, to protect live acquisition
stamps. A large initial error therefore takes time to converge. The device
holds over when the compute reference is unavailable; it does not switch to an
independent Internet source. No `local` directive advertises an unsynchronised
compute clock as accurate. Check `chronyc tracking`, `chronyc sources -v` and
`chronyc sourcestats -v` on both machines; on the device the selected source must
be the compute LAN or Tailscale address. Camera stamps originate on the device machine and
are paired approximately. The stack keeps retrying until the
device half appears, however long the other machine takes to boot; stop
services with `systemctl`, since `scripts/ros-stop.sh` leaves them alone and
the restart policy would undo a raw kill anyway. RViz is deliberately not a
service — it needs a desktop session — so run `scripts/rviz.sh` when you sit
down at it. Inspect the units with:

```bash
systemctl status lekiwi-host.service lekiwi-cameras.service lekiwi-astra.service \
  lekiwi-lidar.service lekiwi-zenoh.service lekiwi-stack.service
journalctl -u lekiwi-host.service -f
```

All units run as the selected non-root service account with no new
privileges, a private temporary directory, a protected system tree, kernel and
control-group protection, and restrictive file creation permissions. Their
HOME remains writable for repository-managed ROS databases, logs, calibration,
and key material; serial and V4L2 devices remain visible because their dynamic
device paths are required by the host, camera and lidar services.

The motor host runs continuously. A clean stop or restart of
`lekiwi-host.service` disconnects it and cuts servo torque, and each new host
session starts with torque off; the arming policy is
described in [Arming and recovery](launch-options.md#arming-and-recovery).

## Coordinated split deployment

The normal device and compute service installers also seed a least-privilege
deployment sudo rule for their selected account. It permits only LeKiwi unit
start, stop, restart, and reset; it does not grant an arbitrary shell or root
commands. Run the service installers once after changing a unit template or
topology. Ordinary code/configuration deployments then run from the compute
checkout with one command and never prompt for a password:

```bash
scripts/deploy-split.sh
```

The initial service installation still needs an administrator authentication:
creating a passwordless privilege rule without one would be a privilege-escalation path.
Reinstalling a stale compute configuration also needs full sudo; the deployer
checks `sudo -n true` before it touches the robot and stops with the command to
run instead of waiting for a password.

For the initial migration, run the new deployer from a separate persistent Git
worktree tracking the intended pushed branch. The bootstrap service still imports
its original checkout; updating that checkout first would change live source.
Connect as each host's service account so it can read the private release files.

The local checkout must be clean and exactly match its pushed upstream revision.
The device anchor checkout also stays clean; neither checkout is advanced during
deployment. The deployer builds detached worktrees under each bootstrap
workspace's `releases/REVISION/`, applies the pinned native patches, and runs the
complete role-specific CTest suite before stopping services. Compute runs every
source test; device runs the motor-host, sensor, transport, and deployment checks
listed in `config/device_tests.txt`. Device builds omit Gazebo, MoveIt, RViz, and
compute-native patches (`build-lekiwi.sh --device`). A build or test failure
leaves the active source, installed files, and release pointers unchanged.

Deployment success also requires active Nav2 controller, planner and navigator,
a valid map and fresh map-to-base transform. Mapping profiles require current
SLAM observations, the Explorer's prerequisites and its independent ownership
guard. After the required re-arm, a fresh ARMED driver state, folded stow and base
permission must be observed. Failed re-arm returns failure and writes no verified
revision marker. The same-revision shortcut repeats these read-only checks;
installed artifacts alone do not establish readiness. `LEKIWI_DISARM_ON_FAILURE=true`
retains the existing explicit option to finish disarmed. Readiness gates retry lost
lifecycle and map-publication replies while still waiting for actual readiness.

Each qualified release contains `source/`, `build/`, `install/`, and a
`release.json` manifest. The manifest checks the exact source revision, tracked
source files, installed artifacts, private `.env` snapshot, and passing results
for every selected source test. Generated Python caches are excluded. The existing
bootstrap install remains a dependency underlay, and its virtual environments
are reused; OS packages, those environments, and local calibration files still
need separate qualification.

The patched third-party dependencies (the compute-native ROS fixes, the Astra
camera and LD06 drivers) are built once per host into
`overlays/<role>-<key>` and shared by later releases, which build only this
package on top. `scripts/dependency-overlay-key.sh` derives the key from the
pinned dependency scripts and patches, the bootstrap dependency sources and the
installed `ros-jazzy-*` packages; changing any of them builds a new overlay. An
overlay is reused only after its build completed, and each release manifest
records the hashes of its overlay's installed files. A cold overlay build can
take substantial time and disk space.

Each host keeps a bounded set of releases. Before it builds, `stage-release.sh`
applies the retention policy of `prune-release-builds.py --retain` under the
staging and deployment locks. It keeps `current`, `previous`, every release or
overlay a running process names, release checkouts held with `git worktree
lock`, and the three most recently sealed other releases. It removes every
older release whole (build, install and source checkout, with the checkout's
record in the anchor repository), every unsealed release directory left by a
failed or interrupted staging run, and every dependency overlay that no kept
release was built on, except the newest complete one. Staging then stops before
building unless the workspace filesystem has 1 GiB free on the device or 4 GiB
on compute, naming the workspace and what retention removed. A staging run that
fails or is interrupted removes its own partial release and overlay; copy any
build or test output you need from the terminal.

A removed sealed release leaves a receipt in the workspace's
`retired-release-manifests/REVISION-TIMESTAMP/`: its `release.json`, the
qualification results (`qualification.tar.gz`) and, under `source/`, the
untracked files found in its checkout, such as `.benchmarks` records of on-robot
tests. The private `.env` snapshot and Python caches are not kept. To use a
removed revision again, deploy it or run `stage-release.sh` for it: staging
rebuilds and requalifies it from Git. `prune-release-builds.py WORKSPACE
--retain` prints what the policy would remove without changing anything. Do not
delete releases or overlays by hand.

After qualification, the deployer checks for client tasks that are still queued
or executing. Settle those tasks through the running gateway before deployment. The deployer confirms
torque-off and stops the compute stack before preparing any old data formats. It
prints the opening backup directory and the release SHA that owns its layout.
The activation record at `~/.ros/lekiwi/deployment-activation.json` records both
opening pointers, the target, the data backup, and the last durable checkpoint.
Older attempts are retained under `deployment-history`. When the opening
launch supplies its active graph path, the archive includes a stopped RTAB-Map
snapshot. For a release that predates the launch record, capture the graph
separately before a format change.
Once both stacks are stopped, it atomically selects each host's `current` symlink.
Services use `current/source`
and `current/install`; the initial migration needs administrator authentication
to reinstall their paths. Stale service configuration is reinstalled with
`--no-start` while both stacks are stopped. The host, Astra, cameras, LD06, and
zenoh bridge then start before the compute stack. The deployer verifies release
hashes, motor health, attached cameras, the Astra cloud, and the LD06 scan with
the driver disarmed. Readiness also checks the task journal and the enabled spatial
and observation services using their native query interfaces. The resolved launch
supplies these requirements and the exploration setting, including any effective
systemd drop-in arguments. It retains the existing verified-deployment re-arm unless
`LEKIWI_DISARM_ON_FAILURE=true`, which keeps the robot disarmed for an operator.
The deployer requires an effective `KillMode=mixed` on the compute unit before
changing robot state. The compute installer with `--no-start` installs and
reloads the tracked unit without starting or restarting the stack. Verify the
effective unit before deploying so RTAB-Map receives the intended shutdown
sequence.

When the target release, service configuration, deployed revision markers, and
running services already match, deployment exits without stopping the robot.
Builders refuse to rebuild sealed releases or the bootstrap workspace once
`current` exists: use the deployer to stage the next release instead. Tools that
rebuild an existing install are development workflows; deploy tracked planner
changes as a new release once staging is in use.

For recovery from a supported posture with the driver already disarmed,
`reload-moveit.py --release /absolute/workspace/releases/REVISION` can select a
sealed compute release containing only collision-rule, support-reference,
reload-tool, test and documentation changes. It verifies both seals, identical
dependency/settings records, the managed planner's `current` paths and fresh
disarmed state under the deployment lock. It refreshes the tracked support
reference while preserving live calibrated poses and verifies the replacement
planner actually mapped the selected collision library. Motor/device services
keep running and the tool makes no torque request. It retains deployment
markers; after a guarded return to accepted `travel_stow`, finish with
`deploy-split.sh` to qualify both running roles and re-arm normally. A failed
planner recovery remains unverified and does not automatically roll back or
resume motion.

A cutover or runtime verification failure requires an operator to choose recovery.
Both release directories and the original bootstrap installation
remain available. `previous` records the previously selected release, which may
not have passed runtime verification; `~/.ros/lekiwi/deployed-revision` on each
host records the last verified deployment. Inspect service logs and those markers
before recovery. If a data restore was interrupted, use `scripts/robot-data.py recover`
under the stopped-stack procedure before selecting a release. Pass the opening
launch's `--rtabmap <tracked-db-path>` to recovery and restore when it owns a
graph. The activation record supplies that path. To restore the opening data
generation, use its associated backup and run
`scripts/robot-data.py restore <opening-backup> --release <previous-release-sha> --sealed-release <compute-release>`.
Use the new release's data tool for this offline step. It verifies the old
compute release and opens disposable copies with its owning readers before
changing the data. Changes after the opening snapshot remain in the preserved
pre-restore files. Inspect the activation record before starting either stack
after an interrupted pair selection. With both stacks stopped
and the arm supported, select the matching sealed compute and device releases
and restore their tracked service settings with the service installers. Run the
deployment checks and verify re-arm under the selected release. A deployment retry
requires the compute stack and motor host
to be running so it can confirm torque-off again. If either stopped, an operator
must secure the robot and restore the services using the repository service
installers with `--no-start` and the retained release workspace before retrying;
restarting the motor host uses its normal arming policy. Do not treat retained
files as evidence that the new revision passed physical acceptance.

The two halves can also mix ownership: keep the device services running, stop
`lekiwi-stack.service`, and run `scripts/workstation-up.sh` on the compute
machine by hand. `scripts/ros-stop.sh` stops that manual stack and leaves the
active `lekiwi-*` boot services running, reporting each, so stopping a manual
stack never takes them down with it.

To watch the robot, `scripts/rviz.sh` opens RViz on `config/lekiwi.rviz` — map,
costmaps, robot model, TF, the goal-pose tool, and a panel for each camera. The
camera panels depend on the saved dock layout in that file; the header of
`scripts/rviz.sh` explains what not to touch.

For camera frames without RViz, one window per publishing camera:

```bash
scripts/cameras.sh
```

To drive the base by hand:

```bash
scripts/teleop.sh
```

Keys go to the terminal running it, and only while that terminal has focus.
Teleoperation publishes `/cmd_vel_manual`. Nav2 and skills use
`/cmd_vel_smoothed` and `/cmd_vel_skill`. The mux forwards only the source the
gateway grants before collision monitoring. Stop or cancel a managed task and
wait for its confirmed stop before taking manual control. Press space once
when manual control returns so an earlier command cannot resume driving.

Arrows drive: up and down for forward and back, left and right to strafe, `1` and `2`
to turn, space to stop, `9` and `0` for slower and faster. Those keys send the same
character on every layout, so a Dvorak or Latin American keyboard needs no setting.

To jog the arm by hand (the base stays still):

```bash
scripts/arm-teleop.sh
```

`1`-`6` select a joint (shoulder pan, shoulder lift, elbow, wrist flex,
wrist roll, gripper), the left and right arrows step it down and up, `9` and `0`
shrink and grow the step. Each step is one short trajectory on
`/arm_controller/follow_joint_trajectory`, the same guarded action MoveIt uses, so the
arm permission lease, calibration, joint limits and workspace stop all apply; the
driver holds the reached pose between steps. `scripts/arm-jog.sh JOINT DELTA --yes`
sends a single explicit step instead.

To drive it from RViz instead, click **2D Goal Pose**, then press on the map where the
robot should end up and drag before releasing to set which way it should face.

## Choosing what publishes /scan

Nav2's obstacle layer and the SLAM cloud both read `/scan`, and `laser_source` decides who
produces it on the real robot. LD06 scans pass through `scan_self_filter` first, which drops
the returns from the robot's own body (`config/lidar_self_mask.yaml`); without it those
points sit inside the collision monitor's stop zone and hold the base at zero. Re-measure the
sector with a stationary, stowed robot after changing anything mounted within 20 cm of the lidar. In simulation Gazebo always provides it and this argument
does nothing.

`laser_source:=camera` forces the camera fallback. `laser_source:=auto` (the default) uses
the LD06 only when its known CP2102 by-id path is present; otherwise it uses the camera. The
camera fallback needs no extra hardware: the floor is flat, so every
floor pixel is at a known distance, and the first pixel that stops looking like floor is an
obstacle.

It only means anything once the camera's geometry is measured. Lay the printed 8x6
checkerboard flat on the floor in view of the camera and, on a wired robot,
run `scripts/calibrate.sh height`, or with the stack running run:

```bash
ros2 run lekiwi_rmf free_space.py --ros-args -p calibrate:=true \
  -r image:=/camera/front/image_raw -r camera_info:=/camera/front/camera_info
```

It prints and saves the camera height and pitch in `~/.ros/lekiwi_launch_calibration.conf`.
Every launch through `scripts/ros-start.sh` (`scripts/up.sh`, `scripts/workstation-up.sh`,
`lekiwi-stack.service`) uses them automatically; an explicit launch argument overrides
the saved value:

```bash
scripts/up.sh laser_source:=camera
```

Watch the LaserScan in RViz before trusting it. It reads a uniform floor: patterned tiles,
hard shadows and reflections come back as obstacles, an object the colour of the floor comes
back as nothing, and it measures where things touch the floor, so a table is as far away as
its legs. Wrong height or pitch puts phantom walls in the costmap.

`laser_source:=ld06` replaces all of that guesswork with a real LDROBOT LD06 on its
RobotSkin base -- see HARDWARE.md for the mount, port and permissions. The
normal startup scripts detect its stable `/dev/serial/by-id` device themselves.

The standard device installer starts `lekiwi-lidar.service` on the robot host,
and the standard compute installer publishes its private scan, with the robot's own
body masked out, as the sole `/scan` publisher. No LD06-specific installation or launch flag is needed.

Its 12 m range makes the camera trick redundant, which is why the two are
mutually exclusive. `laser_source:=none` is rejected in real mode: production
navigation must retain either camera or LD06 obstacle sensing. It is useful
only for non-motion diagnosis where the real driver is not launched.

The rest of this section walks through bringing up the real robot and the
calibration each piece depends on.

## 1. Start the LeRobot host

The computer attached to the motors and cameras needs LeRobot with the `lekiwi` extra. If it is a separate Raspberry Pi, copy this repository there and install the Pi side:

```bash
./scripts/install-pi.sh
```

It needs a 64-bit image with Python 3.12+. Use Ubuntu 24.04 when the Pi publishes cameras to this Jazzy workstation; Raspberry Pi OS Trixie can run the LeRobot host only. Then, on the Pi:

```bash
scripts/pi-up.sh
```

Keep the host watchdog enabled. Ports `5555/tcp`, `5556/tcp`, and `5557/tcp`
bind all interfaces by default (see [Network exposure](../README.md#network-security)) and
must be reachable from the ROS computer only; do not expose them to an untrusted
network. Check the repository health handshake on the Pi before starting ROS:

In real mode, MoveIt uploads each complete arm trajectory to the existing motor
host on the Pi. That host interpolates targets and checks path and final-position
tolerances against its local servo readings. Missing fresh compute permission
pauses its execution clock and holds a fixed measured pose; reconnecting resumes
the retained goal without replaying elapsed time. Explicit cancellation, motor
faults, confirmed MoveIt collisions, and a host restart still invalidate the goal.
The collision monitor publishes confirmed faults separately from missing checks;
late joint states, perception updates or service replies pause the retained goal
even when motor telemetry has already recovered. MoveIt wall-clock duration
monitoring is disabled in real mode because the Pi owns the settling deadline.
Planning, collision checks, SLAM and Nav2 continue to run on compute.
The observation stream on port 5556 has one consumer: the driver. A second PULL
client takes some of its samples. Read-only diagnostics should query `state` on
the authenticated port 5557 instead; that reply includes the retained trajectory
status without another motor-bus read.

```bash
"$HOME/lekiwi_ws/.venv-lerobot/bin/python" scripts/host-health-check.py \
  --host 127.0.0.1
```

## 2. Calibrate the front camera

Calibration is required for the camera-scan fallback and for any calibrated use of
the front camera. Use the exact camera resolution, lens focus, and mounting that will be used in operation. The example target is an 8-by-6 inner-corner checkerboard with 25 mm squares.

Run the calibration on the machine the camera is plugged into (the robot computer
in a split deployment; it needs that machine's camera publisher stopped first). It
runs the checkerboard calibrator and saves the result:

```bash
scripts/calibrate.sh camera
```

The saved file is:

```text
~/.ros/camera_info/lekiwi_front.yaml
```

Verify it before moving on:

```bash
ros2 topic hz /camera/front/image_raw
ros2 topic echo /camera/front/camera_info --once
```

The camera matrix `k` must not be all zeroes.

## 3. Calibrate wheel odometry

Place LeKiwi at the measured starting pose of the approved test area. Measure commanded versus actual straight-line travel and rotation, then tune these driver parameters if needed (`scripts/calibrate.sh wheels` shows the measurement procedure and saves the results):

```text
xy_velocity_scale
yaw_velocity_scale
```

Accurate wheel scale matters: RTAB-Map's ICP starts from wheel odometry, and Nav2 tracks it.

## 4. Build the map

Hardware defaults to localization on the saved map. Use the explicit mapping
command below to build the first map; exploration tasks temporarily enable
mapping and restore localization when they finish. Repeated hardware starts
must not create unanchored mapping sessions after wheel odometry resets.

The CAD floor correction places `base_link` 40.6 mm above `base_footprint`
(previously 93 mm) and lowers every mounted sensor frame by 52.4 mm. Before
rolling this correction onto a robot with an existing RTAB-Map database, back
up that database separately from the robot's journals and records. The physical
launch defaults now select `~/.ros/lekiwi_rtabmap_floor_v2.db`; simulation keeps
its separate database. Explicit database overrides must also use a fresh path
when migrating from the old geometry. Rebuild and qualify the map
with the corrected sensor extrinsics; keep the old database for rollback.
Recheck stored object heights and map-bound observations before using them for
manipulation. The geometric regression checks the vendored CAD contact plane;
it does not replace a physical height or arm-calibration measurement.

Create a consistent SQLite snapshot, including committed WAL data, before
cutover. The destination must be new; the tool checks integrity and records its
size and SHA-256 in a private manifest:

```bash
python3 scripts/rtabmap-db-maintenance.py --backup \
  "$HOME/.ros/lekiwi_rtabmap.db" "$HOME/.ros/lekiwi/backups/pre-floor-v2"
```

Repeat into another new destination after the old SLAM process has shut down
cleanly, so its saved in-memory graph is included. Keep the original database
and both snapshots for rollback. Managed releases capture the graph, journals,
observation evidence, spatial memory and arm calibration together through
`scripts/robot-data.py backup --rtabmap <tracked-db-path>`.

Use a new database filename for the first mapping run. Start the workstation side
(the robot address comes from `LEKIWI_ROBOT_HOST`; on a wired robot use
`scripts/up.sh` with the same arguments):

```bash
scripts/workstation-up.sh localization:=visual_slam slam_mode:=mapping \
  rtabmap_database:=$HOME/.ros/lekiwi_rtabmap_floor_v2.db
```

For an authenticated ZMQ link add `curve_client_secret_key_file:=/secure/path/driver.key_secret`
and `curve_server_public_key_file:=/secure/path/server.key`; the boot service takes
them from `install-compute-services.sh --curve-dir`.

This is the mapping procedure, not a safety bypass: with
`LEKIWI_DISARM_ON_FAILURE=true` the production profile still denies motion until
its required health inputs and physical acceptance record are installed. Do not
weaken the supervisor just to map; use a reviewed mapping configuration and retain
the hardwired E-stop.

Drive slowly around the complete route and return to previously visited areas so RTAB-Map can close loops. RTAB-Map combines the two camera views with the merged LD06 scan and Astra cloud. Global relocalization needs visible features with measured depth; ICP refines the resulting pose. A camera outage pauses visual mapping, while the raw range safety topics remain independent. Long featureless corridors and repetitive walls remain weak cases for registration.

In mapping mode every start begins a new RTAB-Map session in the same database, so an unknown environment is mapped immediately without first recognising a known place. The live map shows the current session; when a verified loop closure links it to an earlier session, RTAB-Map merges them into one graph.

Stop with `scripts/ros-stop.sh`; RTAB-Map persists the database at the configured path.

## 5. Operate from the saved map

Start from the charger pose and switch RTAB-Map to localization mode:

```bash
scripts/workstation-up.sh localization:=visual_slam slam_mode:=localization \
  rtabmap_database:=$HOME/.ros/lekiwi_cleanroom.db
```

Then dispatch Nav2 goals. RMF tasks additionally need `localization:=amcl` and an
approved map bundle with a measured `initial_pose`. It names `x`, `y`, `yaw`,
`position_variance_m2` and `yaw_variance_rad2`. Position the robot at that site
pose before starting AMCL. The bundle validator checks footprint clearance at
the pose. [Immutable map bundles](../README.md#immutable-map-bundles)


RViz camera teardown uses `lekiwi_rmf/Image` for the three tracked image panels.
It clears the filter connection before base destruction can disconnect it again.
`scripts/rviz.sh` keeps the configured Cyclone implementation loaded for the process
lifetime because its ROS loader finalizer can otherwise unload code under a live
DDS worker. This workaround retains the normal signal/exit result; it does not
hide shutdown failures. Two real-camera SIGINT/SIGTERM checks exited zero; see
[evidence/rviz-shutdown-20261116.json](evidence/rviz-shutdown-20261116.json).
