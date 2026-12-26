# Mapping and exploration from ROS or MCP

Normal visual-SLAM bringup starts `robot_explorer` with the rest of the repository
stack. It stays idle until an explicit goal arrives on `/robot/explore`, whose
type is `lekiwi_rmf/action/Explore`. AMCL has no exploration server; fixed-map
and RMF configurations refuse exploration. There is no startup movement or
change to arming, disarming, stow, payload acceptance or production speeds.

Start attended exploration with the default ten-metre radius from the starting
robot pose, for at most 15 minutes:

```bash
scripts/explore.sh
```

The launcher uses `~/lekiwi_ws/current` when a managed deployment is installed,
otherwise the checkout's build. It sources `scripts/setup.bash`, revisits known
space and prints stage changes and the terminal result. A workspace containing
a managed `current` release selects that release, including `LEKIWI_WS=~/lekiwi_ws`.
Python imports use
the selected installation, avoiding source packages hiding generated ROS types.
Ctrl-C requests cancellation of its own goal. To select another workspace:

```bash
LEKIWI_WS=/path/to/workspace scripts/explore.sh
```

The operator must remain at the motor-power stop with the accepted payload and
folded arm. The robot must fit through the planned route; braking protection
reduces speed when the moving body would approach an obstacle.

To set reduced limits or search frontiers only, source `scripts/setup.bash` and
use the existing ROS action directly:

```bash
ros2 action send_goal /robot/explore lekiwi_rmf/action/Explore \
  '{revisit_known: true, max_duration_sec: 0.0, max_radius_m: 0.0}' --feedback
```

`revisit_known: false` searches frontiers only. `true` first searches reachable
frontiers, then visits spaced observation poses in already-known space, so an
existing map can be refreshed even when no unknown frontier remains. This is
coverage of accessible observation poses, not a claim to see through closed
doors, walls or occlusions. Feedback reports the stage, current pose, successful
and failed target counts, and known map area in the bounded region.

## Exploring a region

`region_x`, `region_y` and `region_radius_m` (the task API's
`region {x, y, radius_m}`) name a map-frame disk to map; a zero radius means no
region. Only frontiers inside the disk are chosen, `revisit_known` visits only
its observation poses inside it, and `mapped_area_m2` counts the disk. The view of
a frontier may stand up to `observation_distance_m` outside the disk, and the
route there crosses already-known free space, planned by `ExploreKnown` as always.

The region narrows what is mapped; it is not the motion bound. Every pose of the
task, travel included, still stays inside the bound of `max_radius_m` around the
starting pose with its 1.10 m stopping inset, and the task ends if the live pose
approaches that boundary. The region's radius is limited to the tracked
`max_radius_m`, and the disk must overlap the inset motion bound: a region the
robot cannot stand in is rejected (`move_closer` through the task API).

A region is a place in a map. A goal with a region is rejected while there is no
`/map` or no map pose (`needs_localization` through the task API), and a start
whose map identity changes while mapping starts ends before any motion. Explore
without a region first. When no known free space connects the robot to the disk,
the task ends incomplete with `no known free space connects the robot to the
region` instead of reporting an unobserved region as observed.

```bash
ros2 action send_goal /robot/explore lekiwi_rmf/action/Explore \
  '{region_x: 3.2, region_y: -1.5, region_radius_m: 2.0}' --feedback
```

`max_duration_sec` and `max_radius_m` equal to zero select the tracked defaults
in `config/exploration.yaml` (900 seconds and 10 metres). Positive goal values
can only reduce these maxima. Duration counts active exploration time; recoverable
pauses preserve the remaining budget, including across a server restart. Mapping
storage and session quotas continue to apply while paused. The centre reachability prefilter is 0.136 m,
the CAD body's inscribed radius, without rounding up on the 5 cm grid.
The [CAD envelope](navigation-footprint-20261117.md) includes the full stow
tolerance and 5 mm model allowance without the empty corners of a rectangle.
Goals and preflight waypoints check the whole oriented footprint
against occupied and unknown cell areas, including the interior and corners
during turns. Cells under the robot's current body count as free: the robot
occupies them, so a mapped obstacle or unknown cell there is stale or
self-observed, and a stationary robot adds no map node that could clear it.
Real nearby obstacles are handled live by the Nav2 collision monitor's stop
zone and the local costmap. The footprint comes from the same selected
Nav2 parameter file as navigation, with zero additional padding. `StopZone` is
exactly that body, with no fixed clearance beyond it. `FootprintApproach` uses
the same body and Nav2's native holonomic collision prediction to reduce speed
only when its projected motion would intersect scan returns. Parallel walls
outside the body therefore permit straight travel; turning still checks the
corners swept by the rotation. The 5-second horizon covers the measured
linear/angular stopping bounds and uncertainty, checked against the acceptance
record at startup. Costmap inflation is a soft cost field, not extra footprint
padding; local inflation still encloses the corners so
MPPI's native footprint-check optimization remains valid. The exploration
region retains a 1.10 m body/stopping inset; targets and preflight paths stay
inside it, and the active task ends if the live pose approaches the boundary.
This inset is only the reserve at the task's maximum travel radius, not
clearance from walls or furniture. A requested radius must exceed this inset;
for example, a 2.0 m radius permits centre travel up to 0.90 m from the start.
A new goal is rejected while the map, services, SLAM/TF, motion permission or
arm stow are not healthy.

During a task, those conditions are recoverable faults: a stale SLAM update or
TF, withdrawn motion permission, an unfolded arm, a stale mapping-mode reading,
or a ROS peer that answers late. A collision-monitor stop is also a pause:
feedback identifies the triggering polygon (or invalid sensor source), and
targets stay eligible when the obstruction clears. Collision status must remain
clear for one second before movement resumes, preventing isolated clear scans
near a person's foot from repeatedly restarting navigation. Target selection combines the
SLAM map with a fresh service snapshot of Nav2's global costmap, so current LiDAR
obstacles exclude blocked goals without treating soft inflation costs as walls.
Invalid, stale or temporarily unaligned costmap replies pause exploration.
An occupied planner start is retried without declaring untried targets unreachable.
Missing or stale collision
status pauses the task as well. The native monitor publishes its current state
for every velocity input, including an unchanged stop, so a restarted Explorer
does not miss it. The task cancels its Nav2 goal so the robot stops, reports a
`paused: <reason>` feedback stage, and resumes target selection once every input
is healthy again. Only cancellation, the duration limit, the storage/session
quota, a mapping-mode change, the region boundary, another Nav2 client or an
unconfirmed navigation stop end the task. A Nav2 goal that exceeds the
navigation deadline marks that target unreachable. Hardware operation remains within the existing attended physical
acceptance; room-scale coverage has not been physically qualified by the tests.

An empty frontier list is not completion while the connected free region still
touches unknown cells or the cropped edge of an initial map. The explorer first
acquires views with 45-degree Nav2 `Spin` behaviors, checking the complete swept
body against a fresh local costmap before dispatch and throughout execution.
After a full scan without a global target, it can advance or reverse 15 cm at
5 cm/s. Translation additionally requires measured free laser rays over the
entire swept body; missing, masked or invalid returns remain unknown. Turning
sweeps the body's corners and needs the most room, so when neither turn is clear
(a robot parked against a wall or curtain) the same measured advance or reverse
is tried at once instead of ending the task. The turn angle and step length are
read from the tracked `config/explore_observe*.xml` and
`config/explore_bootstrap*.xml` trees, so the checked sweep is the commanded
motion. It never
changes unknown SLAM cells to free to manufacture a global route. Every behavior
runs beneath the same leased `NavigateToPose` parent, so cancellation, owner
failure, sensor freshness, collision monitoring, arm stow and the original time
and region bounds apply. New map observations are awaited before selecting again.
If no safe local observation motion exists, the result remains incomplete.

Local observation has a progress criterion. One round is a full scan plus one
more motion (normally the advance). When a round leaves as many connected free
cells bordering unknown space as before, further rounds would only repeat it:
glass, gaps narrower than the body and space under furniture never close. The
task then ends `complete` with the residual count in its message (`reachable
region observed; N free cells bordering unknown space stayed unobservable ...`),
or incomplete when deferred targets remain. While the map offers no usable
starting space (the robot's own cell is unknown, or the planner keeps reporting
an occupied start), a round without progress ends the task incomplete instead of
repeating until the deadline.
The same recovery runs when the global planner reports an occupied starting
footprint. Observation progress is retained while candidates exist, so repeated
global rejections can still lead to a measured local step; untried targets stay eligible.
Resuming a task repeats observation at its measured pose within the saved bounds.

The `ExploreKnown` Nav2 planner and the tracked `explore_nav_to_pose.xml` behavior
tree prohibit planning through unknown space. Ordinary `GridBased` navigation
uses the same Smac lattice planner and permits routes through unknown cells
when the native collision checks pass. Both planners require the requested goal
pose exactly. Both use the native omnidirectional motion set and the unpadded
body footprint. Reverse expansion adds a straight backward step for spaces
where neither turning nor strafing fits.
The pinned native planner patch preserves continuous positions and headings in
collision checks, validates every returned primitive pose and covered cell, and
permits the existing reverse expansion for this motion model. MPPI uses the path's
feasible body headings when aligning and scoring reverse motion. Their paths include
feasible orientations; NavFn's centreline and placeholder orientations could
fail the full-body preflight before any motion. Global inflation also includes
unknown boundaries so the planner checks footprint corners there. The existing
full-body preflight remains in place. The map's coarse centre-clearance filter
uses the metric radius without rounding it up to a whole grid cell; that rounding
added clearance beyond the body and could prevent resuming after a pause.
Exploration uses bounded Nav2 recovery: recoverable
planner/controller failures refresh the affected costmap and retry the same goal.
Repeated failures also replan after refreshing both costmaps, turning, waiting,
or backing up 0.15 m at 0.15 m/s through the existing collision-checked behavior
server and final velocity monitor. A real body overlap or invalid sensor source
still stops the task's navigation; ordinary obstacles outside the footprint do
not trigger that hard-stop pause. Failed approaches are deferred while other
targets are observed, then retried in one second pass after the settling interval.
Persistent failures produce an incomplete result; the original task deadline
also bounds these retries. Invalid planner/controller plugins end the task with
a configuration error instead of being retried as blocked destinations. A canceled/replaced Nav2 goal
ends exploration instead of fighting another navigation client. Cancel an
exploration before sending an unrelated navigation task.

The physical Nav2 pose progress checker counts either 0.10 m of translation or
0.05 rad of turning within 15 seconds. This permits slow turns toward an
observation without mistaking them for a stationary robot.

SLAM freshness uses RTAB-Map's canonical `/info` topic, matching normal bringup.
RTAB-Map starts with `--ros-args --log-level warn` to suppress routine ROS
informational logs while retaining warnings and errors.
The mode-switching services remain private to the node at `/rtabmap/set_mode_*`.
SLAM's camera-acquisition stamps have a separate tracked four-second age/liveness
budget to cover processing, transport and inter-update gaps (the latest observation
exceeded 2.5 seconds in a live timing sample). TF and motion-permission inputs retain
the one-second task budget; the independent production motion guards are unchanged.

To cancel the sole active exploration through standard ROS action services:

```bash
ros2 service call /robot/explore/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

The zero UUID/stamp selects all goals on this action, which accepts only one
at a time. Cancellation waits for the owned Nav2 goal to reach a terminal
status. If acknowledgment is delayed beyond the bounded cleanup deadline, the
result explicitly reports that the stop is unconfirmed, blocks further
exploration, and cancels a late acceptance when it arrives. Normal SIGINT and
SIGTERM keep DDS alive for that cleanup before shutting the server down.

An independent `exploration_owner_guard` watches each Explorer-generated Nav2
UUID with a one-second wall-time ownership lease. The Explorer obtains its
acknowledgment before sending navigation. If the Explorer dies, the guard cancels
that UUID and waits for a terminal Nav2 status before allowing another owner.
A restarted guard discovers prior ownership through Nav2's retained action status.
Ordinary Nav2 client UUIDs are unaffected. The mux, merged SLAM cloud, Explorer and
owner guard restart after an unexpected exit; permission and sensor leases still
apply during recovery.

`scripts/explore.sh` returns 0 only for a successful action result, 1 for an
aborted/canceled result, 2 for rejection, unavailable peers or an unconfirmed stop,
and 130 after Ctrl-C confirms cancellation. Discovery and cancellation are bounded;
the server owns the configured task duration. `/diagnostics`, status
`lekiwi/exploration`, exposes current readiness, stage and the last refusal reason.
Paused feedback updates when the blocking cause changes.
Permission pauses distinguish missing, stale and denied inputs. A denied base
permission includes the supervisor's fault when its diagnostics are fresh, such
as `denied base_motion_permitted: depth_stream: stale`.
This detail is informational; permission still comes from the supervisor and
the task resumes only after its inputs recover.
The client waits for fresh operational readiness before sending its goal, rather
than treating action-server discovery as proof that SLAM and safety inputs are
ready. If a restarted server reports idle while the old result request remains
unanswered, the client queries that exact goal again. An unknown goal counts as
stopped only after its original
acceptance and fresh idle prerequisites, including the independent ownership
guard, are confirmed. The client then resumes the saved task with
`resume_task_id` set to the original accepted goal UUID's 32 lowercase hex digits.
No task resumes merely because the server starts. A running client requests the
continuation, after the ownership guard confirms the old navigation has stopped.

Checkpoints next to the mapping database retain the original center, radius,
deadline, region, visited/deferred targets, retry pass and preceding mapping mode.
A paused checkpoint also records when the pause began, allowing recovery to
retain the same remaining active time without renewing the task's budget.
Restart recovery cannot replenish the active-time budget or recenter the travel region.
The deadline includes system suspend time. A missing, invalid, expired or
superseded checkpoint, changed host boot, another map, or reduced configuration
limits refuse continuation. The checkpoint records the `map_ref` that
[spatial memory](spatial-memory.md) publishes on `/robot/spatial/revision`; its
centre and progress points are coordinates of that map, so a resume is refused
when RTAB-Map has since started another map or the identity is not published. Cancellation and ordinary terminal results remove the checkpoint;
server shutdown preserves it for a running client's continuation. The optional
resume request uses zero duration/radius, no region and the original `revisit_known`
setting; the saved task keeps its region.

## Mapping lifecycle and quotas

The task verifies `/rtabmap/set_mode_mapping` before navigating. It preserves
`~/.ros/lekiwi_rtabmap_floor_v2.db`, without resetting, rotating or renaming the active
database. If the task began in localization, it restores localization when it
finishes, fails or is canceled; an existing mapping session remains mapping
unless it reaches a quota.

The default limits are 16 GiB of database storage and four hours per mapping
session. The always-running monitor reads RTAB-Map's `Mem/IncrementalMemory` and counts
the database plus `-wal`, `-shm` and `-journal` sidecars. Both mapping-startup
and later direct calls to `/rtabmap/set_mode_mapping` are covered. A transition
from localization starts a fresh wall-time session; a transient parameter RPC
failure does not renew its budget. At `rtabmap_mapping_max_seconds` or
`rtabmap_mapping_max_bytes`, the monitor calls `/rtabmap/set_mode_localization`;
an active exploration cancels navigation and returns incomplete. Switching
back to mapping cannot bypass a full storage quota. After a completed duration
freeze is confirmed, the next accepted task starts a fresh session without
inheriting the previous session's stop reason. The robot's normal safety
and torque policy stays unchanged.

The mapper and this quota monitor must remain running. This task runner does
not replace the existing independent motion guards or physical supervision.

## MCP / Fiber

Use the existing rosbridge connector, with `/robot/explore` explicitly included
in its tracked `allowed_actions`. No raw velocity access is needed. An example
frame for `rosbridge.exchange` is:

```json
{
  "op": "send_action_goal",
  "id": "explore-42",
  "action": "/robot/explore",
  "action_type": "lekiwi_rmf/action/Explore",
  "feedback": true,
  "args": {"revisit_known": true, "max_duration_sec": 0.0, "max_radius_m": 0.0}
}
```

Pair it with the correlated cancel frame
`{"op":"cancel_action_goal","id":"explore-42","action":"/robot/explore"}`
and an exchange deadline longer than the requested task plus cleanup. A sent
frame alone is not task completion: inspect the action status and `complete`
result. The integration's external allow-list is not changed by this ROS package.

## Verification

The source includes map/geometry tests and isolated DDS action/service tests
with simulated Nav2 and RTAB-Map peers, including success, cancellation,
concurrent-goal rejection, permission/SLAM loss, direct mapping transitions,
duration/storage quotas, delayed navigation acceptance and orderly shutdown.
The real Jazzy BT navigator also loads and executes the tracked exploration
tree against a simulated planner/controller, including controller cancellation.
Run through CTest after building; domains 85 and 86 are separate from the live
robot. These tests exercise the task runner without commanding hardware.

The planner's first lattice pose may round the measured starting heading. Route
preflight uses the measured starting footprint when that first pose is within
half a map cell; the connection to the next waypoint, all subsequent footprints,
and region bounds remain checked. Nav2 action
acknowledgements have a bounded one-second budget on the physical stack.

The global static costmap also clears cells under the robot's current footprint,
matching target preflight. Obstacles and inflated unknown space outside that
footprint still affect route planning. If the initial map leaves the starting
footprint blocked, the Explorer can gather new observations using the guarded
local motion described above. A direct navigation task returns the planner's
failure and releases the base after Nav2 confirms termination.
