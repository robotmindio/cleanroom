# Safety inputs and motor health

This document records which requested safety functions can be provided by the
current robot hardware and which require an additional physical signal source.
The repository safety supervisor denies the affected capability when a required input is
absent, stale, or unhealthy. Normal hold mode restores permission when inputs
recover, while strict mode (`LEKIWI_DISARM_ON_FAILURE=true`, which launches
`safety_policy:=strict`, and always in simulation) also latches faults. A ROS topic alone is not evidence of a real
safety function.

| Function | Software support exists? | What is required for a real implementation |
| --- | --- | --- |
| Bumper | Yes. The supervisor monitors `safety/bumper_active` when `require_bumper` is true; the production profile leaves it false because no bumper is fitted. | Install physical contact switches or an equivalent contact sensor, then add a hardware bridge that publishes its actual state. |
| E-stop | Yes. The supervisor monitors `safety/estop_active` when `require_estop` is true; the production profile leaves it false because the fitted E-stop cuts motor power outside the electronics and reports nothing. The driver can request servo torque-off. | Fitted and tested (`estop_independent_of_ros: true` in `config/safety_acceptance.yaml`). Software torque-off is not an E-stop. |
| Battery | Yes. The supervisor validates `/battery_state` when `require_battery` is true; the production profile leaves it false because no battery monitor is fitted. | Add a BMS or voltage/current monitor that publishes real, stamped battery data. Servo voltage alone is not a qualified state-of-charge source. |
| Motor health | Yes, for bus/servo telemetry. | Bench-validate the electrical and thermal thresholds before they are allowed to stop motion. |
| IMU | Yes. The safety supervisor can consume `/imu/data`; it is not required, and the EKF does not fuse it, until an IMU exists. | Add, mount, and calibrate a physical IMU and its ROS driver. |

Motor-health telemetry is the only item that can be materially extended using
the installed robot hardware plus repository software. The other items need a
physical sensor or safety component before they can provide a meaningful safety
measurement. Dummy publishers may be useful for testing, but must never be
treated as safety functionality or used to validate the production profile.

## Production safety profile

The production profile (`config/safety_production.yaml`) requires current,
stamped feedback on these inputs before it grants base or arm permission. Base
motion also requires the arm inside the accepted stow pose.

| Input | Topic | Purpose |
| --- | --- | --- |
| Driver state | `safety/driver_state` | Motor-link and torque state |
| Odometry | `/odom` | Base state |
| Joint state | `/joint_states` | Arm feedback and stow interlock |
| Motor health | `/hardware/diagnostics` | Servo and bus faults |
| Arm collision gate | `/safety/arm_workspace_clear` | Live MoveIt scene/state validity |

`/scan` and `/camera/depth/points` are mounted and published but **not
required** on the physical robot (`require_scan` and `require_depth` are
false). An offline sensor withdraws no permission: the base keeps moving while
the collision monitor's `/scan` source is silent, and the arm keeps moving
while MoveIt's workspace cloud is silent. Each is the sole guard for its scope,
so an offline sensor leaves that scope unguarded until it returns. Set either
key true to restore its freshness gate. Simulation keeps both gates true, so it
still exercises permission withdrawal.

`/imu/data`, `/battery_state`, `safety/bumper_active` and `safety/estop_active`
are not required, because the robot has no source for them (see the table
above). Production MoveIt's execution-time workspace gate needs fresh complete
joint state, a fresh `/moveit/filtered_cloud` and repeated successful
`/check_state_validity` responses; collision, timeout or perception failure
withdraws the arm lease. The camera floor-scan fallback is supplemental and
cannot see all side, rear, floor-coloured, low or overhanging obstacles.

Keep the hardwired motor-power stop reachable and supervise every hardware
run. The ROS E-stop topic, `/safety/disarm` and software torque cut are
status/control interfaces; they cannot remove actuator energy after a process,
electrical or mechanical failure. Arming and recovery behaviour is described in
[Arming and recovery](launch-options.md#arming-and-recovery) and
[Current motor-health behavior](#current-motor-health-behavior).

## Physical acceptance

Published vendor values for the parts are collected in
[hardware-reference.md](hardware-reference.md). They are reference data for
sanity-checking tracked limits and cannot grant acceptance: only measurements on
the assembled robot can.

`config/safety_acceptance.yaml` is a schema-version-4 record with
`validated: true`, validated on 2026-10-09. Its scope is **attended autonomous
base** operation:

| Condition | Accepted value |
| --- | --- |
| Operation | Attended, operator continuously at the physical motor-power stop |
| Surface | Dry concrete |
| Payload | `payload_kg: 0.2`, the installed operator-reported 200 g load |
| Arm posture | Folded `travel_stow`, as recorded in `accepted_stow_joint_positions` |
| Maximum speeds | 0.25 m/s linear, 0.40 rad/s angular (the production command limits) |
| Stopping trials | 5 per direction (forward, reverse, left, right, both rotations) |
| Worst stop + 60 mm measurement uncertainty | 447.666 mm, against the 450 mm budget |
| Worst command-stop latency | 1.525 s, against 1.6 s |
| Absent hardware | Bumper, IMU and battery monitor; their fault tests are `null` |

The evidence is
[physical-acceptance-evidence-025-200g-20261009.json](physical-acceptance-evidence-025-200g-20261009.json):
loaded stopping windows, moving-fault results, exclusions and raw-artifact
hashes. Hardware and authentication fault tests whose mechanisms did not change
with the load (independent E-stop, unauthorized ZMQ, DDS and rosbridge policy,
restarts, replay, collision-monitor and arm-workspace stops) are carried over
explicitly from the unloaded
[physical-acceptance-evidence-20261004.json](physical-acceptance-evidence-20261004.json);
they are not relabelled as loaded trials. This braking evidence is preserved.
The new footprint-prediction collision model has software coverage on isolated
DDS; its exact-body StopZone was re-measured on the assembled robot at
`travel_stow` on 2026-11-29
([acceptance gates](evidence/acceptance-gates-20261129.json)), holding the base
still against a real lidar return. That is a static-zone check, so the moving
`FootprintApproach` speed reduction for a return outside the body remains
pending.

**Sensor-gate policy change (2026-11-29):** the production supervisor no longer
gates motion on `/scan` or `/camera/depth/points` (`require_scan` and
`require_depth` are false), so a lidar or Astra disconnect no longer withdraws
base or arm permission. The record's `scan_disconnect`/`depth_disconnect` fault
tests describe the previous policy; `validate_acceptance_file` still requires
them, so the record now asserts behavior the runtime does not implement and
needs re-validation under the new policy. The physical fault runners skip those
two steps while the gates are off.

Functional loaded navigation
observations are in
[base-payload-evidence-20261006.json](base-payload-evidence-20261006.json).

The record grants no unattended scope, other load placement, larger payload or
higher speed. `payload_kg` identifies the load in the stopping measurements:
the supervisor validates its format but has no payload input and does not
compare the current load with it. The holder mass and attachment location are
unconfirmed, so 200 g is not a maximum payload rating. The arm completed a
controlled HOME cycle with this load at 0.10 velocity/acceleration scaling;
higher arm speeds, other masses, repeated cycles and thermal endurance are
untested. The operating conditions are a site procedure; software cannot
verify that the operator is present.

The record is invalid until it has reviewed limits, at least
`minimum_trials_per_direction` trials in every direction, worst-case distances
plus uncertainty, stop latency, traceable software/sensor/payload/surface
details, and every applicable fault test marked true. Its hardware record must
agree with the production profile's `require_bumper`, `require_imu` and
`require_battery` settings. At startup the supervisor also requires the
accepted footprint and padding to match both tracked Nav2 costmaps. The current
collision monitor uses that exact body for `StopZone` and `FootprintApproach`,
with no static clearance beyond it. The predictive guard uses the commanded
translation and rotation to project the body's motion, reducing speed if it
would intersect a scan return within 5 seconds. Its horizon must cover the
recorded stop latency and each direction's stopping distance plus uncertainty,
with one simulation step reserved. Side walls outside the moving body do not
stop parallel travel; a turn that sweeps a corner into them reduces speed.
Legacy static guards must still enclose the measured stopping clearance.
The [CAD-derived footprint](navigation-footprint-20261117.md) replaces the former
rectangle with an envelope of every modeled physical part, the full 0.08 rad
stow tolerance and the existing 5 mm model allowance. Nearby external returns
remain in the scan; empty rectangular corners no longer count as body overlap.
A newly captured arm stow invalidates the record. Tested speeds must cover the
tracked MPPI limits; the manual driver
uses the same limits, so slow trials cannot approve a faster command.

### Revalidating

A change to the accepted conditions (payload, surface, speed, stow, sensors or
hardware) needs new physical evidence; software tests cannot establish stopping
performance or obstacle coverage. Before base trials, physically verify a
compact arm stow, record it with `scripts/capture_stow.py`, and check that the
full arm and cable envelope fits the accepted footprint. Predeclare stopping
limits, measure at least five stops per direction on the recorded surface and
payload, and check the tracked collision guard covers the worst distance plus
measurement uncertainty. A changed collision model also needs an attended
physical obstacle-response check; the native-monitor tests use isolated DDS
and establish software behavior, not real stopping performance. Reuse qualified
evidence only for unchanged conditions, and repeat the fault cases affected by
the change. Host and ROS
restart tests must show an immediate command stop, then re-arm only once
telemetry and a base or arm permission are healthy.

Each runner below is finite, preserves production services and the SLAM
database, and records observations without granting acceptance. Run them only
with the arm in `travel_stow`, the 30 cm test area clear, and an operator at
the motor-power stop:

```bash
source scripts/setup.bash
# Loaded stopping trials and affected moving faults.
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 \
  /usr/bin/python3 scripts/test-onboard-braking.py --payload-g 200
# Short production Nav2 goals and rotations observed by the onboard cameras.
PYTHONNOUSERSITE=1 /usr/bin/python3 scripts/test-onboard-navigation.py
```

For a bounded base test inside a 30 cm radius, `python3
scripts/test-navigation.py` temporarily replaces the production compute stack
with `bounded_base_test:=true`, performs a finite route, and restores the
service on exit. The driver caps speed from the tracked production MPPI limits
and stops at a 20 cm wheel-odometry radius; the runner cancels at 18 cm. Wheel
slip still requires independent observation of physical position. All
measured arm/base inputs and a test-client lease renewed within 250 ms are
required. Production startup keeps this mode disabled. Starting a base goal
does not move the arm into `travel_stow`.

### Obstacle coverage

The LD06 produces a 360-degree scan. Its measured body mask covers 100 degrees,
leaving 260 degrees (4.54 rad) of effective coverage. The production
supervisor requires 4.3 rad (about 246 degrees), leaving roughly 14 degrees
for scan-span variation. Masked directions provide no obstacle sensing, which
is why the operator must remain at the motor-power stop. Remeasure the mask
with the arm stowed and before acceptance trials: chassis self-returns that
reach the StopZone cause intermittent false stops, and nearby hardware changes
them. Full surrounding coverage needs a moved lidar or a second sensor.

The Astra depth cloud is not a collision-monitor source: it faces
sideways/rearward and its minimum depth (~0.55 m) lies beyond both zones, so it
cannot see an obstacle inside them. `require_depth` is false on the physical
robot, so a missing, stale, malformed or blind depth stream withdraws no
permission: the base is not gated on the Astra, and the arm no longer requires
valid depth from it. The Astra still feeds the SLAM cloud and MoveIt's
workspace cloud, so an offline Astra degrades localization and arm-workspace
obstacles without withdrawing permission. Set `require_depth` true to restore
the gate. Obstacles below the LD06 plane are not detected.
The Astra compactor retains every finite return when a sparse frame fits its
existing point budget, avoiding an artificial arm-depth fault from sampling
between valid pixels. Larger frames retain the tracked eight-pixel stride;
if that grid misses every return, a bounded sample of finite points is kept.
The 10 Hz rate and minimum valid-point requirement are unchanged.

## Motor-host motion limits

MoveIt's `LeKiwiRestFCL` exempts the four SRDF `MechanicalRest` pairs by contact,
not by recorded pose. The arm has no actuator holding it off its stops: when it is
not driven it settles onto the forearm pads (the forearm against the shoulder servo
corner) and onto the wrist guide against the shoulder. Which joint values it settles
at is not knowable in advance, and its own weight has already slid it 0.24 rad along
the corner ([settled rest](evidence/settled-rest-20261129.json)). Bounding the
contact by recorded placements rejected rests the arm actually held, withdrew its
permission and left it unable to stow, so the exempt pairs are the resting
interfaces themselves: the two forearm pads and the two wrist-guide pairs, open
wherever they touch, at any pan and any wrist.
Pressing into the support is bounded by the never-exempt main forearm body, which
meets the servo 0.017 rad of elbow past `travel_stow` (0.3 mm of overlap). Across
11,564 modeled (lift, elbow) poses the deepest pad overlap with the body still clear
is 7.1 mm, so the body is the real end stop and a pose whose forearm body intersects
the servo is rejected ([rest band](evidence/rest-band-20261129.json)).
The wrist-guide pairs are exempt for a different reason: their proxies cannot
measure contact at all. The operator confirmed a visible gap at the corner fold
where the model reports 24.9 mm of overlap, and rolling the wrist 0.15 rad into the
guide reports 25.0 mm, so no depth separates a rest from a press there.
Self-contacts are ignored up to 3 mm, the proxies' measured noise. At the recorded
rests the model reports nothing outside the resting interfaces, but a settle moves
pan, lift and wrist within the range the arm holds, and there it reports 0.2-2.3 mm
between the wrist roll holder and the arm pedestal, the base and the gripper, and
the gripper and the electronics stack. Those are the contacts that disarmed the arm
on its own support. Measured interference is larger: the wrist folded into the
shoulder is 5.3-14.9 mm and the forearm body into the servo 6.1 mm. The forearm-body
stop keeps zero tolerance, and world checking (lidar, depth, floor keepout) is
untouched by any of this.
One such fold, repositioned by the operator, was planned and executed out to a
confirmed `travel_stow` on 2026-11-28; the trial, its limits and its scope are
in that fold's [recovery record](evidence/supported-fold-20261128.json).
`arm_rest_recovery` closes the loop: when the arm is armed and permitted, not
stowed, stationary and folded on its support (lift -1.83..-0.92 rad, elbow
1.40..1.69 rad, any pan and wrist), it plans and executes only the return to
`travel_stow`, with MoveIt's own plan and execution and the
same gate. It leaves every other pose alone, and after three failed attempts it
leaves the arm for an operator. It acts only while `safety/driver_state` reports
`ARMED`: a disarmed driver aborts the trajectory, so waiting keeps the attempts
and the give-up state for a real motion. Because the map is withheld until the
arm is stowed, `scripts/deploy-split.sh` arms the robot and lets recovery stow it
before it requires navigation readiness; that readiness check still requires
Nav2, the map, the stow and a fresh base lease. It has been exercised against stand-in MoveIt
services; `scripts/test-settle-recovery.py` drives the powered arm onto the
folded support at the measured placements and wrist variants, holding pan at the
stow pan because the pan servo's deadband (0.023 rad) exceeds the controller's
0.02 rad goal tolerance when the arm is driven outward, and waits for the
unattended return to `travel_stow`, recording every trial under
`docs/evidence/`. Its `--torque-cut`
step settles in `travel_stow` only, which is the one pose the rules allow to
run unpowered. The supported reference records the stable posture the assembled arm settled into, with the
operator reporting physical support; capture and CAD measurements are in [the
evidence record](evidence/supported-rest-20261116.json).
Base motion still requires the accepted `travel_stow` posture within the production
`stow_tolerance` (0.08 rad). Torque-off requires `travel_stow` or a pose folded on its
support, because there the forearm pads already carry the arm; this record grants
no new transport or physical trajectory acceptance. `scripts/deploy-split.sh`
checks that with the staged release's own support region, since that is the release
that will enforce it after the switch.

The motor host validates every streamed or locally sampled action before writing
it to LeRobot. Base commands are checked against the tracked Nav2 limits after
applying the saved wheel scales. Arm commands use the tracked joint limits and
the host's saved `~/.ros/lekiwi_arm_calibration.json`; trajectory uploads must
match that calibration. The gripper remains within its normalized 0–100 range.
Its position conversion rounds to the nearest encoder count; truncation added
1.2 mrad of target bias in the exact opening test. Gripper position gains are
P=64, I=0, D=32: both free-jaw endpoints held for eight seconds within the unchanged
0.005 rad trajectory tolerance. This does not qualify contact force or grasping.
An exact previously measured hold is retained even if torque-off sag put it
outside a joint boundary; new out-of-bounds targets are rejected. Rejected
streamed actions do not refresh the existing command watchdog or change torque.
This envelope does not establish obstacle clearance or extend physical acceptance.

## Current motor-health behavior

The motor host is the only serial-bus owner. It requests position and odometry
observations every 50 ms; the 30 Hz host loop normally publishes every two cycles.
This leaves more margin for lost telemetry within the unchanged capture-time
stationary checks. Motor-health register groups are still read at most every
100 ms, spreading torque state, position, raw status register, load, voltage,
temperature, current, and programmed voltage and temperature limits across cycles.
It sends the latest snapshot in its observation telemetry (authenticated when CURVE
is configured); the ROS driver
validates it and publishes `/hardware/diagnostics`.

By default the driver arms itself at startup and re-arms every 2 s after a
failure, but it cannot energize the servos until it has fresh host telemetry and
current safety-supervisor permission; a failure stops the base and freezes the
arm with torque on. In strict mode a failed or missing safety input disarms the
driver, cuts torque, and leaves it disarmed until an operator calls
`/safety/arm`. An operator's `/safety/disarm` holds in either mode. See
[Arming and recovery](launch-options.md#arming-and-recovery).

After a hold-mode failure, fresh healthy readbacks confirming torque is already
on allow logical recovery with a current base permission lease. That lease
requires the arm stowed. This recovery sends no torque-enable request and resets
the base command to zero; arm movement still requires its own permission lease.
Enabling torque from off or unknown state, and explicit `/safety/arm` requests,
need either lease. A blind depth camera withholds only arm permission, so the
stowed robot still arms and drives away; the arm holds its measured pose until
its own lease returns.

The diagnostics use these units:

| Value | Reported representation |
| --- | --- |
| Voltage | raw register × 0.1 V |
| Current | raw register × 6.5 mA |
| Load | raw value and signed duty-cycle estimate (`raw / 1000`), not physical torque |
| Temperature | internal servo temperature in °C |

The following conditions are `ERROR` and revoke base and arm permission in both modes;
strict mode additionally latches the fault:

- communication failure, incomplete readback, or invalid value;
- torque readback that differs from the host's safety latch; or
- nonzero raw servo `Status` register.

Voltage or temperature at/beyond a servo-programmed limit is currently a
`WARN`: it remains visible but does not revoke permission. Current and load are
telemetry only. This is deliberate—those thresholds must be qualified for this
robot before they become automatic stop conditions.

## Qualifying temperature, current, load, and voltage

1. **Confirm the installed hardware.** With power off, record each servo's
   exact model/revision, firmware, and programmed protective registers.
2. **Collect a baseline.** With the arm stowed and the base safely supported,
   record all values at 10 Hz over representative low, nominal, and peak work.
   Repeat for approved payloads, surfaces, ambient temperatures, and battery
   states.
3. **Set reviewed thresholds.** Use measured normal ranges plus margin. Use
   separate policies for arm and drive servos where their duties differ.
   - Voltage: detect persistent low/high voltage across the system.
   - Temperature: warn well before the configured torque-cut limit.
   - Current: use a duration-based threshold; acceleration spikes are normal.
   - Load: use only alongside current and velocity, since it is a duty-cycle
     estimate rather than physical torque.
4. **Track the policy.** Add thresholds, persistence intervals, and hysteresis
   to repository-owned YAML configuration. Do not rely on ROS parameters,
   RViz, or shell changes after startup.
5. **Validate fault response.** In controlled, recoverable tests, induce low
   supply voltage, sustained drive load on a safe stand, protected arm
   resistance using a fixture, thermal soak, and bus/servo faults. Never
   restrain the robot by hand.
6. **Promote proven conditions.** Start with telemetry, then warning/alerts,
   and only then promote sustained, verified conditions to `ERROR` and motion
   denial. Record physical evidence in `config/safety_acceptance.yaml` before
   treating it as production safety behavior.

## What is an IMU?

An IMU (Inertial Measurement Unit) is a compact sensor that measures
acceleration and rotational motion. It normally contains accelerometers and
gyroscopes, and may also contain a magnetometer. On this robot it would help
estimate tilt, vibration, and especially turn rate. Together with wheel
odometry, it makes the navigation state estimate more reliable.
