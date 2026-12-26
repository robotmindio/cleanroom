# Scripts

Start with one of these:

| Goal | Command |
| --- | --- |
| Run a wired robot | `scripts/up.sh` |
| Run the device side of a split robot | `scripts/pi-up.sh` |
| Run the workstation side of a split robot | `scripts/workstation-up.sh [DEVICE]` |
| Run simulation | `scripts/sim-up.sh` |
| Stop a manually launched stack | `scripts/ros-stop.sh` |
| Calibrate the robot | `scripts/calibrate.sh` |
| Drive with the keyboard | `scripts/teleop.sh` |
| Start attended exploration | `scripts/explore.sh` |
| Open RViz or camera views | `scripts/rviz.sh`, `scripts/cameras.sh` |
| Install pinned cup-recognition weights | `scripts/install-object-model.py` |
| Start perception beside the camera stack (normal bringup defaults are tracked in `config/object_perception_deployment.yaml`) | `scripts/object-perception.sh` |
| Evaluate recorded labeled scenes | `scripts/evaluate-object-recognition.py MANIFEST --output REPORT` |
| Select a proposal profile on held-out evidence | `scripts/calibrate-perception-profile.py MANIFEST --model-name NAME --candidates FILE --output REPORT` |
| Teach a new category from gallery views | `scripts/learn-perception-concept.py MANIFEST` |
| Replay a stored capture | `scripts/replay-perception.py RECORD ARTIFACT --model-name NAME --output REPORT` |
| Fit search or input-quality thresholds from evaluator reports | `scripts/calibrate-thresholds.py search --report CAMERA=REPORT... --output RESULT` |
| Record a multimodal episode | `scripts/record-episode.py DIR --task TEXT` |
| Export episodes to LeRobot | `scripts/install-lerobot-export.sh`, then `scripts/export-lerobot.py EPISODE... --root DATASET` |
| Train a skill policy (local or `--cluster`) | `scripts/train-skill.py DATASET --output RUN` |
| Register or promote a skill | `scripts/register-skill.py ID --training RUN --version N --description TEXT` or `--promote REPORT...` |
| Evaluate a skill (observations, a stored `--suite`, or a sim scene) | `scripts/evaluate-skill.py ID --success JSON --output REPORT [--sim-scene ID]` |
| Generate scripted sim episodes | `scripts/sim-episodes.py --scene ID --program JSON --task TEXT --output DIR` |
| Freeze taught/corrected views into a dataset | `scripts/build-perception-dataset.py ANNOTATIONS --output DATASET` |
| Fine-tune a recognizer (local or `--cluster`) | `scripts/train-recognizer.py DATASET --output RUN [--resume]` |
| Register or promote a recognizer | `scripts/register-recognizer.py NAME --training RUN` or `--promote REPORT [--regression REPORT]` |

Configuration comes from `.env` (only `LEKIWI_ROBOT_HOST`,
`LEKIWI_DISARM_ON_FAILURE` and `LEKIWI_WIFI_COUNTRY`) and from `LEKIWI_*`
environment variables; see [Configuration](../docs/real-robot.md#configuration).
Scripts that systemd, ROS or another script runs are kept here because installed
units refer to them directly.

`checkerboard.py` and `render-model.py` are optional calibration/model tools.
Install their plotting dependency with `sudo apt install python3-matplotlib`
before using them; the robot runtime does not require it.

## Installation and deployment

- `install.sh [--simulation]` installs a workstation, or with `--simulation` a simulation-only machine.
- `install-pi.sh` installs the Pi host and enables the Pi 5 USB current setting by default; this requires a 5 V / 5 A supply.
- `install-device-services.sh` installs the device boot services (motor host, cameras, Astra, LD06, zenoh bridge).
- `install-compute-services.sh [--remote DEVICE] [--no-start]` installs `lekiwi-stack.service`; it restarts a running stack only when its configuration changed.
- `install-device-network.sh --user USER [--country CC]` sets the Wi-Fi country, turns off Wi-Fi power saving, persists 8 MiB DDS socket-buffer limits and grants the deploy user NetworkManager control.
- `switch-device-wifi.sh SSID` creates or reuses the matching 5 GHz profile with priority above the active fallback and a native timed rollback; it retains the original profile and does not expose credentials.
- `install-wifi-powersave.sh` disables Wi-Fi power saving on the active interface and on future NetworkManager connections; both service installers run it.
- `install-wifi-regdom.sh [CC]` sets the Wi-Fi regulatory country (default `LEKIWI_WIFI_COUNTRY`, else `ID`) now and at every boot.
- `install-time-sync.sh compute|device` installs the split robot's chrony configuration for that role; the service installers run it.
- `install-motor-network-guard.sh` installs the opt-in nftables unit that restricts the motor ports (TCP 5555-5557) to loopback and `tailscale0`; CURVE authentication is still required.
- `enable-pi5-usb-current.sh` persists `usb_max_current_enable=1` in the Pi 5 boot configuration (run as root by `install-pi.sh` and the device deployment; no effect on other boards).
- `build-vl805-fix.py --build-root DIR [--activate|--install]` builds the upstream VL805 DMA fix for the pinned Pi kernel; it builds only by default and never unloads `xhci_hcd`, restarts services or reboots.
- `install-deploy-sudoers.sh` grants the deploy user passwordless start/stop of the LeKiwi units only.
- `setup-zenoh-tls.sh DEVICE` creates the private CA and mutual-TLS identities of the zenoh bridge on both machines.
- `deploy-split.sh [DEVICE]` deploys one pushed revision to the compute machine and its device host.
- `check-travel-stow.py` exits 0 only when fresh `/joint_states` put the arm in SRDF `travel_stow` within the production `stow_tolerance`; anything that cuts arm torque runs it first. It never commands motion.
- `stage-release.sh compute|device WORKSPACE REVISION` builds and tests a detached release before cutover, retaining the active workspace.
- `check-release.py seal|verify RELEASE REVISION compute|device` checks source, installed artifacts, local settings, and complete passing CTest evidence.
- `prune-release-builds.py WORKSPACE --retain [--need-free BYTES] [--apply]` applies the release retention policy that `stage-release.sh` runs before every build: it keeps `current`, `previous`, process-referenced and locked releases and the three newest sealed ones, and removes older releases whole, unsealed leftovers of failed staging and unreferenced dependency overlays. `prune-release-builds.py WORKSPACE REVISION [REVISION ...] [--apply]` removes only the generated build/install/log/test files of the named inactive releases and keeps their sources. Both are dry-run by default, lock staging/deployment, archive the seal and qualification evidence under `retired-release-manifests/` and remove the seal before deleting. Restage a removed revision before activation. Run with access to the managed user's process details; if elevated, retain the deployment's `LEKIWI_LOGS` so it locks the same `deploy.lock`.
- `reinstall-compute.sh` reinstalls the compute service from `.env` (`LEKIWI_ROBOT_HOST`) with MoveIt enabled.
- `build-lekiwi.sh [--device] [--dependencies]` rebuilds this package; `--device` omits compute-only plugins and selects the tracked device tests, and `--dependencies` builds only the patched camera and lidar drivers for a dependency overlay.
- `dependency-overlay-key.sh compute|device SOURCE WORKSPACE` prints the content key that decides when staging reuses a built dependency overlay.
- `reload-moveit.py` reloads installed collision rules through the managed planner's respawn while the driver is already DISARMED. It preserves live poses and calibration and leaves motor services and torque alone. Source `scripts/setup.bash` first.
- `build-native.sh` builds pinned class_loader 2.7.1, rclcpp 28.1.22 and Nav2 1.3.13 lifecycle, collision-status and full-body omnidirectional planning patches into the compute workspace. `/opt/ros` remains a dependency underlay.
- `rebuild-all.sh` verifies and vendors the LeKiwi model, renders it, rebuilds and runs the CTest suite.
- `thirdparty-common.sh` holds the pinned third-party sources and download helpers. Both Ubuntu installers use its pinned Jazzy apt source. `checkout_with_patches <dependency> <url> <dest> <revision>` applies every `thirdparty/<dependency>/*.patch` to the pinned revision.

## Launchers

- `up.sh` starts the LeRobot host and ROS stack on a wired robot.
- `pi-up.sh` starts the device half of a split robot: motor host, cameras, LD06, Astra and zenoh bridge.
- `workstation-up.sh [DEVICE] [launch args]` starts the split ROS stack and RViz. Select the device with `DEVICE` or `LEKIWI_ROBOT_HOST`. The wrapper refuses while a recorded stack or `lekiwi-stack.service` runs.
- `sim-up.sh [launch args]` checks the renderer and starts a headless stack with the `sim` profile. The wrapper reserves the profile argument.
- `ros-start.sh [launch args]` runs the real stack with `profile:=wired` by default. `workstation-up.sh` chooses `profile:=split` and the compute installer records the service profile.
- `inhibit-robot-sleep.py COMMAND...` takes logind's sleep inhibitor and execs the command, so `ros-start.sh` keeps the machine awake while the stack runs.
- `ros-stop.sh` stops the process groups the launchers recorded and leaves systemd units alone.
- `robot-host.sh [calibrate]` runs the camera-less LeRobot motor host or its motor calibration; `lekiwi-host.service` executes it.
- `torque-host.py` is the LeRobot motor host with the torque-safety endpoint that `robot-host.sh` runs.
- `robot-host.sh --telemetry-fault-test` runs the same host with a qualification-only observation wrapper (`test-host-telemetry.py`): SIGUSR1 injects motor diagnostic ERROR and SIGUSR2 repeats the last valid frame; each expires after eight seconds to cover the stop observation. Stop the normal host first, use a finite systemd test unit, and restore the normal service afterward. It never writes diagnostic faults to servos.
- `test-acceptance-gates.py obstacle|workspace` checks a real lidar obstacle or a temporary MoveIt collision object and rejects arm movement during the collision; it restores production and does not approve acceptance.
- `ros-astra.sh`, `ros-cameras.sh`, `ros-lidar.sh`, `ros-zenoh.sh` publish the Astra, the V4L2 cameras, the LD06 and the zenoh bridge on the device.
- `camera-supervisor.sh` keeps one `v4l2_camera` node alive across USB resets.
- `setup.bash` (sourced, bash or zsh) loads ROS, the workspace and its virtual environment.
- `setup-pi.bash` (sourced) loads the minimal environment for the Pi's camera publishers.
- `rviz.sh` opens RViz on a running stack; `cameras.sh` opens one viewer per published camera.
- `foxglove.sh` opens Foxglove Desktop on the local read-only bridge.
- `teleop.sh` and `teleop.py` drive the robot from the keyboard.
- `explore.sh` submits a managed `explore` task, revisits known space and uses the tracked duration and radius limits. Ctrl-C cancels by the printed task ID. See [exploration](../docs/exploration.md).

## Calibration and hardware tools

- `calibrate.sh` runs every missing motor, pose, camera, height and wheel calibration.
- `calibrate-camera.sh` calibrates one local camera; `checkerboard.py` prints its checkerboard PDF.
- `sync-calibration.sh` copies this robot's calibration files from the machine that produced them.
- `arm-jog.sh` and `arm_jog.py` send one bounded physical arm-joint jog.
- `arm_calibration.py` captures raw joint values for the SO-101 zero pose.
- `capture_stow.py` records the held arm's stow pose into both `safety_production.yaml` and `safety_acceptance.yaml`.
- `gripper-calibrate.py` records and applies a gripper-only calibration; `gripper-diagnose.py` reads its registers.
- `odom_scale.py` measures the odometry scale against a checkerboard.
- `lidar-self-mask.py` measures the LD06 returns from the stationary robot's own body and proposes `config/lidar_self_mask.yaml`.
- `rearm-robot.sh` explicitly re-arms a running real-robot stack; it exits nonzero on rejection, transport failure, or timeout.
- `generate-zmq-keys.py` generates the CURVE server identity and authorized client keys.
- `host-health-check.py` checks that the motor host serves both protocols (the host unit's start gate).
- `recover-device-usb.py --ssh-host HOST --uhubctl PATH [--cycle]` checks the Pi 5's USB devices from the compute host; `--cycle` switches the shared USB VBUS group, which also disconnects the motor adapter, so the motors must already be torque-off in `travel_stow`.
- `generate-navigation-footprint.py --output FILE` computes the CAD navigation envelope for the production stow pose and tolerance as reviewable JSON; it grants no physical acceptance.
- `generate-arm-collisions.py` regenerates the per-link convex collision meshes in `urdf/collision/` from the vendored CAD; `generate-chassis-guard.py` regenerates `urdf/chassis_guard.stl`.

## Maps, simulation and qualification

- `test-onboard-navigation.py` runs four short Nav2 goals and rotations with independent native Astra RGB-D odometry and snapshots from all robot cameras. It uses a temporary map, stops at an early 16 cm visual boundary, and restores production without changing its map or physical acceptance. Source `scripts/setup.bash` first; the arm must be in `travel_stow` and the attended 30 cm area clear.
- `test-onboard-braking.py --payload-g 200` records finite loaded stopping and fault checks using the robot cameras and independent raw LiDAR. It preserves production services and torque; the specification is `config/onboard_braking.yaml`. `--direction forward` runs one nominal stop without retries or a final return; obtain operator-at-power-stop confirmation before each invocation. `--resume <run-directory>` retains qualified evidence only for matching speed, load and measurement conditions, and `--center X Y YAW` selects a clear bounded test center. It never grants acceptance automatically.
- `test-onboard-braking.py --payload-g 200 --stage 0.20 --direction forward` runs one attended manual qualification pulse and returns to its fixed center in the 1 m fixture; `0.25` and `0.30` are the other stages. `--reference-run <run-directory>` retains the raw-LiDAR reference and center across stages without reusing their trials, seeding startup alignment from the last independently measured pose. After an aborted pulse, `--return-only --reference-run <run-directory>` recovers that center without starting a speed trial; the next invocation starts both hosts at the recovered center. `--fault scan_disconnect` selects one moving fault, and `--angular` selects rotation for it. Qualification temporarily replaces the compute stack, retains motor torque and restores production on exit. Run the detached test service in `lekiwi.slice` to preserve the production resource protection. `config/base_speed_qualification.yaml` supplies the speed caps, stop zones and area reserves. Production Nav2 speeds are unchanged; the 1.6 s pulse fits its final 1.0 s of independent captures and must cover 90% of the request. Qualification uncertainty is included in the fixture and braking reserves: 4 cm from the first 0.30 m/s nominal measurement, and 5 cm for the 0.25 stage after its scan-loss measurement exceeded 4 cm. Obtain operator-at-power-stop confirmation before each invocation.
- `--attended-sequence` selects a complete operator-authorized stage in one session: one nominal stop per direction at 0.20 m/s, or five per direction at 0.25 or 0.30 m/s, followed by eight moving fault checks. `--nominal-only` omits faults. The operator must remain at the motor-power stop throughout. The sequence stops at the first unqualified trial and returns to the centered pulse start before each fault; it does not retry failed qualification trials. `--resume` can finish a partially completed stage without repeating qualified measurements.
- `--faults-only` runs the stage's eight moving faults in one session, allowing measured fault stops to size the next stage before nominal repeats. It retains the same attended authorization, bounds, stop-on-failure behavior and evidence checks.
- Qualification collision zones use native holonomic velocity polygons. Pure translation retains the full stopping-time and measurement reserve along travel and the accepted lateral padding; rotation encloses the footprint at every heading. Return motion includes simultaneous linear/angular braking, and unsupported command directions keep the full conservative zone. Production collision zones and speed limits remain unchanged.
- Qualification commands carry an explicit stage to the Pi motor host (protocol 3). The host independently applies that stage's speed and center caps, holds the arm, requires fresh local feedback and stops on a 250 ms command gap. Untagged production commands retain their accepted caps. Deploy the matching compute and Pi protocol together before testing.
- `test-physical-acceptance.py` runs finite live lidar, depth and telemetry-loss checks within the attended 30 cm envelope; `--restart-tests` tests compute-driver suspension and the Pi motor-host restart. It restores services and records fault evidence without approving physical braking distances.
- `test-navigation.py` runs a finite attended base/SLAM test and restores the production service. Source `scripts/setup.bash` first; the arm must be in `travel_stow` and a 30 cm radius clear. It never changes physical acceptance.
- `test-perception-latency.py --output FILE` measures live perception latency and failover under an injected provider loss, relaying real images into an isolated test domain; the running stack and observation store are unchanged.
- `free_space.py` turns the front camera into a floor-edge `LaserScan`.
- `validate-map-bundle.py` validates an immutable map/RMF bundle.
- `rtabmap-db-maintenance.py --backup SOURCE DESTINATION` snapshots an RTAB-Map database, including committed WAL data, into a new directory with an integrity-checked manifest.
- `sim-qualification.py` collects the fail-closed simulation qualification evidence.
- `sim-renderer-check.py` fails fast without headless OpenGL 3.3.
- `sim-scan-check.py` waits for a usable simulated scan.
- `moveit-shutdown-probe.py` qualifies orderly `move_group` shutdown.
- `render-model.py` renders the zero-pose calibration reference image.
- `vendor-lekiwi-model.py` vendors the generated LeKiwi Xacro as the physical model.
- `prune-ros-logs.sh [LOGROTATE_STATE]` deletes stale ROS logs (run by `lekiwi-ros-logrotate.service`) and converges logrotate's state file: entries whose log is gone are dropped and future timestamps are moved to now.
- `disk-hygiene.sh [--apply] [--user USER] [--workspace PATH]` reclaims disk for a whole host (run daily by `lekiwi-disk-hygiene.timer`): journal, rotated system logs, snap and apt caches, release workspaces, Trash and retired RTAB-Map databases. Dry-run by default. See [operations budgets and data](../docs/operations.md#disk-budget-and-automatic-cleanup).
- `robot-data.py audit|backup|restore|recover|verify` applies the robot-local data classes of `config/data_retention.yaml`: permission audit, coherent backup of stopped owners, and staged restore with recovery, index rebuild and observation evidence verification. See [operations budgets and data](../docs/operations.md).

## lib/

Source-only shell helpers, not commands: `runtime-common.sh` (`log`/`die`, `.env`,
waits, port probes), `launcher.sh` (startup lock, recorded process groups and
their signatures, shared by the launchers and `ros-stop.sh`), `build-common.sh`
(build cache, memory and colcon checks of the two builders), `deploy-common.sh`
(revision transfer for `deploy-split.sh`), `self-heal.sh`
(service self-heal watcher), `service-install-common.sh`
(unit rendering, restart tracking) and `service-install-revision.sh` (service
configuration fingerprints).

Onboard braking measurements and CAD geometry checks use SciPy, declared as a
test dependency; install it for those tools with `sudo apt install python3-scipy`.
