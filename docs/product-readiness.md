# Product readiness and delivery epics

The capability inventory states what is implemented and what acceptance is
still required; open acceptance work with completion conditions and tracking
issues is in [DEFERRED.md](../DEFERRED.md). The delivery epics were assessed on
2026-10-13: where an epic's "current gap" differs from the inventory, the
inventory is current.

Scope: this ROS repository and its tracked
integration contracts, assuming one physical robot, one managed task at a time,
and an operator at the independent motor-power stop. A bounded read-only review
of the adjacent Fiber goal/connector code and camera deployment defaults informs
the intelligence epics below. External deployment, the assembled hardware and
the surveyed site are outside this source review.

## Product decision

The [execution plan below](#execution-sequence-and-completion-metrics) assigns
the remaining software work to phases and defines the release gates. The
[October implementation plan](robot-intelligence-implementation-plan.md)
records the earlier design.

The next user-visible capability should be **“find the blue cup and show me
where it is,” with fresh supporting evidence**. Start with stationary observation,
then add bounded search within a qualified attended site. This exercises object
recognition, world state, user goals, planning and verification before grasping
adds contact and payload risks. A repeatable attended navigation/exploration pilot
supplies the physical foundation for that moving search.

The repository has substantial execution, recovery, perception and safety
software. It does not yet establish accepted recognition accuracy, metric object
locations or verified physical outcomes. It also does not establish an unattended household robot,
a qualified manipulation product, automatic charging or production fleet operation.
Those outcomes require separate implementations, acceptance and integrations.

The immediate release concern is the current collision prediction model:
[the safety record](safety.md#physical-acceptance) explicitly says its physical
obstacle-response check is pending. The older braking evidence remains useful
within its recorded conditions; it does not qualify this changed behavior.

## Capability inventory

| User outcome | Evidence in this repository | Incomplete work |
| --- | --- | --- |
| Drive autonomously under supervision | Reviewed base stopping record: dry concrete, reported 200 g installed load, folded stow, 0.25 m/s and 0.40 rad/s | Current predictive obstacle-response check and binding reviewed evidence to safety-relevant release inputs |
| Ask the robot to explore and observe progress | Bounded Explore action, optionally narrowed to a map-frame region; managed task journal; pause, cancel and restart reconciliation | Physical room-scale acceptance and deployed Fiber/UI completion, failure and reconnect trials |
| Understand task parameters before submitting | Live Explorer defaults and capability descriptions from the gateway | External clients must consume the contract; `available` means profile enabled and action server discovered, not physical permission |
| Recognize a requested object | Pinned remote GPU recognizer with local fallback, latest-frame scheduling, source-age rejection, hashed evidence storage and explicit ambiguity/quality outcomes | Independent site corpus with accuracy, input-quality and latency acceptance; scene-specific canaries do not qualify a category detector |
| Locate it metrically | RGB-D/TF grounding with map and uncertainty gates; invalid calibration leaves observations image-only | Measured Astra intrinsics, depth scale, registration and extrinsics; independent position error; approved site map |
| Know objects, rooms and named destinations | Timestamped sightings with provenance, map revisions and capture anchors; a persistent object map of anchored, last-observed landmark estimates (unqualified); geometric occupancy map and fixed RMF graph vertices | Loop-closure, relocalization, map-merge/relink and capture/graph-race acceptance; a class label is not a stable instance identity |
| Set a durable user objective | Stationary find-object objective through Fiber: observe, resolve, verify with evidence-backed completion | Repeatable acceptance across positive, negative, ambiguous, stale, reconnect, cancellation and policy cases for the deployed tenant, profile and UI |
| Decide and verify how to achieve an objective | Nav2 plans paths, MoveIt plans arm trajectories, and Fiber can compile a plan from advertised robot capabilities. The task profile enables reach and gripper. Learned skill admission requires a registry entry, and the shipped registry is empty. | Physical arm and skill qualification, plus end-to-end outcome verification on a deployed robot |
| Search for an object while moving | Search action for any label an open-vocabulary recognizer can be asked for (the task reserves the query, the detector asks for the label and restores its own), with view selection, bounded travel/time, cancellation and coverage bookkeeping; `allow_search: true` permits explicitly requested attended trials | Live moving-search qualification, measured detectability and 3D occlusion/coverage |
| Execute arm motion reliably | MoveIt and guarded trajectories; stow and torque-hold recovery; skill registry, training and execution infrastructure; one loaded HOME cycle at 0.10 scaling | Measured workspace coverage, intrusion stopping, payload retention/endurance and wrist-camera reliability; `config/robot_skills.yaml` registers no skills, so grasp/carry/place is not delivered |
| Keep sensors and control connected | Immutable split releases, service hardening, mTLS sensor bridge on three isolated sessions, CURVE motor transport, sleep inhibitor | Sustained transport/endurance, saturation and outage acceptance; service readiness is not uninterrupted sensor freshness |
| Localize and navigate precisely | Wheel odometry, lidar/RGB-D SLAM, calibration tooling and map validation | Measured Astra calibration, site accuracy and an approved surveyed bundle |
| Operate unattended | Software checks and independent physical motor-power stop | Near-field/surround coverage, required physical sensing and a separately reviewed unattended scope |
| Run a fleet or recharge automatically | Free Fleet integration, map bundle admission and delegation of station tasks when RMF owns base motion | Approved site map, live fleet acceptance, physical battery source and charging workflow |
| Reproduce a qualified installation | Immutable releases, pinned native fixes, CI and strict qualification runners | Final hosted CI, target service evidence, qualified GPU runtime observations and recovery measurements |

Sources: [task contract](robot-tasks.md), [exploration](exploration.md),
[safety](safety.md), [deferred acceptance](../DEFERRED.md),
[simulation qualification](../QUALIFICATION.md) and
[tracked fleet configuration](../config/fleet_config.yaml).
Software support and tests are evidence of implementation, not physical acceptance.

## October 2026 review record

Reused the existing implementation from
[PR #78](https://github.com/robotmindio/cleanroom/pull/78), rather than creating a
second defaults mechanism:

- Explorer advertises its configured duration/radius to late subscribers.
- The capability catalog includes required fields, defaults, effective defaults,
  descriptions, examples and terminal states.
- Managed tasks retain requested and resolved parameters through restart and
  terminal results. Captured exploration bounds are sent on an unsent task's
  eventual dispatch, so later default increases cannot enlarge those tasks.

Completed additional admission fixes:

- Requests above known Explorer duration/radius limits are rejected before
  journal insertion, using the same limit validator as the Explorer.
- Resume requests with positive replacement bounds are rejected at the gateway.
- Excessively nested task JSON is rejected cleanly. Defaults messages also reject
  excessive size, nesting and numeric overflow without crashing the callback.
- Indexed the managed task contract and this report; corrected deferred mapping
  acceptance to match the implemented quota freeze instead of active DB rotation.
- Increased the isolated RMF ownership launch test's discovery window from one
  to five seconds after the inherited hosted run missed its peer. The assertion
  still requires the conflict exit code; production preflight settings are unchanged.

Compatibility limits remain explicit: when Explorer defaults have not been
received, effective exploration parameters are `null` and the native Explorer
resolves/enforces its bounds at dispatch. Saved native tasks retain their own
bounds. Old journal rows remain queryable. Capability discovery does not assert
the sensors are fresh or that starting a task will succeed. These changes add no
new autonomous arm/disarm policy and grant no physical acceptance.

## Delivery epics

Priority means release order: P0 blocks the corresponding safety claim; P1
completes the attended pilot and initial find-object capability; P2 expands the
product after that pilot. Object/goal epics E9–E14 are core product work and can
start with read-only perception while physical qualification proceeds.
Owners are proposed roles, not assigned people. Relative sequence is given
instead of dates because hardware, site and staffing availability are unknown.

### E1 — Bind acceptance evidence to the release (P0)

**Outcome:** a reviewer can establish which deployed behavior each physical
claim actually covers. Current validation checks geometry, limits, stow and
required fault flags, but only requires nonempty revision/sensor/date strings;
it does not read or hash `evidence_report`
([validator](../lekiwi_rmf/safety_acceptance.py)). Release sealing hashes source
and installed artifacts, which proves integrity, not physical applicability.

**Work:** define a reviewed fingerprint of safety-relevant code, configuration,
calibration and hardware; pin evidence artifacts; explicitly record unchanged
evidence reuse; perform the predictive collision-model obstacle trials and
affected fault cases. Add release validation and regression cases against that
approved evidence format. An exact source SHA alone would unnecessarily demand
new braking trials after a documentation change.

**Done:** missing/tampered evidence and changed relevant inputs fail release
qualification; unchanged evidence reuse has reviewer approval; the deployed
predictive model has measured obstacle response within declared limits.
No changes to runtime arming policy are part of this epic.

**Owner/dependency:** release maintainer and safety reviewer, with attended
hardware trials. Tracks [#6](https://github.com/robotmindio/cleanroom/issues/6)
and [#12](https://github.com/robotmindio/cleanroom/issues/12).

### E2 — Complete the operator task journey (P1)

**Outcome:** an operator can submit, see progress, cancel, reconnect and receive
the robot's final outcome. The existing workflow ends at admission; workflow
success is not physical task success.

**Work:** use the named Fiber operations and persisted status as the outcome
authority; display pause reasons and distinguish admission, cancellation request
and confirmed termination. Verify configured tenant, allow-lists and role grants.
Exercise optional L2 approval/denial/timeout and notification delivery when that
policy is enabled. Read the additive capability defaults; show unknown defaults
explicitly. Verify retries preserve task identity across client reconnects.

**Done:** deployed trials cover success, native failure, busy admission,
cancellation, connection loss and gateway/action-server restart without duplicate
motion or false completion. Physical navigation/exploration runs stay in the
accepted attended scope. If L2 is enabled, timeout never admits motion.

**Owner/dependency:** Fiber product/integration owner and ROS maintainer; E1
and the bounded physical site trials in E4. The source contract improvement is
complete on this branch; the external journey is not verified here.

### E3 — Qualify physical protection for broader operation (P0 before unattended use)

**Outcome:** obstacles and hardware failures are detected within a separately
approved operating envelope. The current LD06 mask leaves 100 degrees blind;
low obstacles are undetected. Astra freshness is not near-field base coverage.

**Work:** measure/remedy surround and low/overhanging obstacle coverage; add and
qualify contact, IMU and battery signals where required; review independent stop
design and stalled host/process behavior. Bench-qualify servo voltage,
temperature/current/load thresholds before promoting warnings into motion gates.
Track hardware bridges and policy in repository configuration once measured.

**Done:** installed sources and production requirements agree; tests cover the
reviewed surface, load and failure envelope; stopping/coverage and independent
energy removal have physical evidence. Any unattended claim requires its own
explicit scope review. Software-only dummy signals cannot close this epic.

**Owner/dependency:** hardware integrator and safety reviewer; E1 evidence
contract. Tracks [#6](https://github.com/robotmindio/cleanroom/issues/6).

### E4 — Establish site perception, localization and mapping (P1)

**Outcome:** the robot repeatedly reaches site destinations and safely explores
within measured accuracy and task bounds.

**Work:** calibrate Astra RGB/depth intrinsics, registration, scale and optical
centre; revalidate camera geometry and wheel/yaw scales. Measure room-scale drift
and destination error against independent references. Survey a map at 0.05 m or
finer, fit reference coordinates and validate clearance. Verify live quota
freezes, then offline DB closure/archive/reopen without losing the map.

**Done:** a reviewer approves site-specific accuracy criteria and measured
results; bounded physical exploration covers obstacles, pauses, cancellation
and recovery; an approved bundle pins every map/graph/fleet/report artifact.
The synthetic 0.5 m development bundle remains a development fixture.

**Owner/dependency:** perception/site integrator; E1 for changed behavior.
Tracks [#8](https://github.com/robotmindio/cleanroom/issues/8).

### E5 — Deliver one qualified manipulation task (P2)

**Outcome:** a defined object/payload can be manipulated repeatedly within a
measured workspace. Joint trajectory support alone does not deliver pick/place.

**Work:** first stabilize wrist USB and trace intermittent feedback gaps;
measure arm/cable stow and calibration envelopes, review CAD/SRDF collisions,
establish real depth workspace coverage and intrusion stopping. Qualify payload
attachment, retention, repeated cycles and thermal endurance. Select one object
and task, then implement only its missing perception/execution path and managed
task contract after requirements and physical limits are established.

**Done:** repeatable physical success against declared task criteria, accepted
scaling and payload, plus cancel, preemption, tolerance, telemetry-loss,
restart and intrusion trials. Newly launched RViz and `move_group` agree on
defaults. No household manipulation claim follows from one HOME cycle.

**Owner/dependency:** arm/perception integrator and product owner; E1, E3
workspace protections, E4 calibration, E9/E10 target grounding and E12/E14 skill
execution/verification. Tracks
[#7](https://github.com/robotmindio/cleanroom/issues/7).

### E6 — Complete controlled fleet operation and charging (P2)

**Outcome:** one navigation owner executes fleet jobs on an approved site;
charging becomes a separate qualified workflow.

**Work:** qualify Free Fleet/RMF against the surveyed bundle, including lane
clearance and task interruption; inventory external adapters and resolve
cross-domain/ownership architecture. The current startup guard is not a
distributed ownership lease. Keep charging disabled until battery measurement,
charger hardware, docking criteria and a reviewed charging interface exist.

**Done:** supervised fleet dispatch/recovery trials show one owner and correct
coordinates. Charging is complete only after physical dock, charge termination,
undock and failure-response acceptance; navigation to a vertex named `charger`
does not establish charging.

**Owner/dependency:** fleet/site integrator; E4 approved bundle, E3 battery
work for charging. Tracks [#8](https://github.com/robotmindio/cleanroom/issues/8).

### E7 — Qualify deployment and control access (P1)

**Outcome:** an exact release can be installed, restarted, rolled back and
operated through approved identities on the target hosts.

**Work:** decide and test isolated DDS versus DDS Security; enforce accepted
tailnet/proxy and ZMQ policies; provision/rotate credentials outside Git.
Verify services, device permissions, cgroups and target restart/shutdown.
Retain hosted CI for the final revision, revision-bound MoveIt shutdown evidence,
and GPU simulation runtime observations alongside strict runner results.

**Done:** unauthorized motion attempts fail in the deployed topology; target
service/recovery trials and hosted CI pass; simulation qualification has reviewed
scan/depth, mux, obstacle, RViz and native heartbeat-loss observations. A green
local test suite alone does not close this epic.

**Owner/dependency:** deployment/network administrator; E1 and provisioned
hosts/credentials/GPU. Tracks [#9](https://github.com/robotmindio/cleanroom/issues/9),
[#10](https://github.com/robotmindio/cleanroom/issues/10) and
[#11](https://github.com/robotmindio/cleanroom/issues/11).

### E8 — Make recovery and endurance measurable (P1)

**Outcome:** a pilot has a declared recovery-time and operating-duration target
and evidence that it meets them.

**Work:** measure host outages, feedback gaps, wrist reconnects and compute
pressure at their source boundaries. The driver retries an unreachable host with
doubling waits from 2 to 60 seconds and starts again from 2 seconds after a
restart; declare the recovery target and test outage recovery on the robot
without changing arming semantics. Exercise repeated
jobs, map growth, log storage and thermal behavior on the deployed stack.

**Done:** the agreed pilot endurance run completes without unexplained task
loss, duplicate dispatch or resource exhaustion; outage recovery meets the
declared target; failure and restart evidence identifies the deployed revision.

**Owner/dependency:** runtime maintainer and robot integrator; E2/E7 and target
hardware. Tracks [#4](https://github.com/robotmindio/cleanroom/issues/4), plus
physical feedback/camera work in [#7](https://github.com/robotmindio/cleanroom/issues/7).

### E9 — Recognize objects and ground their locations (P1)

**Outcome:** distinguish the requested object from other visible objects and
report where the observation places it, with uncertainty and evidence.

**Current gap:** this repository transports images/depth and builds geometric
obstacle clouds; it has no tracked object-recognition node, semantic detection
message or model configuration. A MoveIt collision cloud does not identify a
cup. The adjacent camera chart's defaults configure no detector; that NVR's
potential detection support is not a deployed robot perception pipeline.

**Smallest delivery:** select a small declared set of site objects and attributes,
an available compute host and a representative evaluation set. Use one detector
or recognizer and one observation path; choose the model from measured accuracy
and latency instead of adding several model backends. Publish timestamped
observations containing label/attributes, image region, confidence, camera/frame
identity and evidence reference. Add depth-based position, uncertainty and TF
into a versioned map only after intrinsics, registration and time alignment pass.
Missing depth permits an image observation, never a fabricated metric pose.
Distinguish class recognition (“a cup”) from instance identity (“this blue cup”).

**Done:** a held-out site set covers absent targets, similar objects, occlusion,
lighting and multiple matches; declared false-positive, recall and latency
targets pass. Physical position error passes a predeclared threshold. Unknown,
ambiguous and unlocalized observations remain explicit and cannot become
grasp/navigation targets by assumption.

**Owner/dependency:** perception owner; E4 calibration for metric grounding.
Image-only evaluation can start immediately; no detector/model is installed by
this report.

### E10 — Maintain a semantic world state (P1)

**Outcome:** answer “where was the blue cup last seen?” and resolve named places
without treating an old sighting as a current fact.

**Smallest delivery:** retain objects, named places and observations with stable
IDs, map/site version, last-seen time, pose/frame, uncertainty and provenance.
Start with only the relations the find-object task needs, such as observed-at
and operator-confirmed room membership. Separate the persistent last-known
location from current visibility; mark an observation stale, moved, contradicted
or unknown. Keep manually named places separate from automatically inferred ones.
Reuse existing platform storage where it supports these queries; keep camera
rates out of durable knowledge storage and retain bounded evidence references.

**Done:** same-class objects keep distinct identities where evidence permits;
moving an object updates its location; conflicting sightings remain explainable;
map replacement never reuses an old pose silently. Queries disclose observation
age and coordinate frame. Retention and access rules cover captured household
images before persistent collection.

**Owner/dependency:** perception/platform owner; E9 observations and E4 map
identity. Geometric SLAM maps remain the navigation source; semantic facts are
linked to them rather than substituted for collision data.

### E11 — Turn user intent into durable robot goals (P1)

**Outcome:** an objective survives reconnects and can state exactly what physical
evidence will count as success, failure or a need for clarification.

**Existing infrastructure:** adjacent Fiber core already persists tenant-owned
goals and subgoals in `src/fiber_core/goals/repository.py`. Its optional
`goal_layer.py` delegates plan meaning and agent context to a trusted plugin;
the checked-in company plugin supplies such a layer. The cleanroom task journal
persists action execution state. Neither inspected contract supplies robot
object/location resolution or sensor-proven objective completion.

**Smallest delivery:** extend the established Fiber goal layer with a robot goal
containing the requested outcome, resolved target IDs or unresolved description,
site/robot scope, success evidence, constraints, time/search budget and parent
goal. Link the goal to its plan revision and each existing managed task ID.
Handle priority, cancellation and conflicting objectives through one owner while
retaining the robot's one-active-task admission rule. Resolve “the blue cup” and
“the kitchen” through E10; ask for clarification when several targets fit or no
approved place exists. The model may propose targets, but must not invent their
coordinates or turn incomplete observations into achieved goals.

**Done:** goals survive restarts, retries do not duplicate tasks, cancellation
propagates to owned work and waits for confirmed termination, and ambiguous
references require resolution. Goal completion requires the declared evidence;
an accepted command or a completed Fiber workflow cannot satisfy it alone.
The implementation proposal includes scoped automatic completion by a trusted
verifier for robot goals; it does not assume existing operator-managed goal
policy must remain unchanged for every goal kind.

**Owner/dependency:** Fiber goal/plugin owner and robot product owner; E2
execution linkage and E10 semantic references. Reuse Fiber persistence and
policy; do not add a competing goal scheduler to ROS.

### E12 — Compose bounded robot skills into plans (P1)

**Outcome:** achieve a resolved goal using available actions, with explicit
preconditions, failure reasons and bounded recovery.

**Current gap:** Nav2 and MoveIt solve geometric motion problems. The task
gateway advertises navigate, explore, search, reach, gripper and skill; reach,
gripper and skill are enabled (`allow_reach`, `allow_gripper`, `allow_skills`)
ahead of the arm trials, so arm motion is unqualified. Navigate accepts generic targets (a pose, an
anchored pose, a map point with a standoff, an object-map entry), every
capability publishes the schema its validation enforces, and a refusal states
`retryable`, `next_condition` and the `field` at fault. The object map gives
last-observed, unqualified landmark estimates. There is no inspected robot
task planner that chooses observe, search, approach, inspect and verify steps
against a semantic goal.

**Smallest delivery:** attach input types, prerequisites, expected effects,
failure outcomes and completion evidence to the existing capability contract.
Implement one fixed find-object workflow: observe, resolve candidate, search
if required, approach an approved observation pose and verify. Persist step/task
links in Fiber. Check current observations and capability readiness before each
step; bound retries and total search effort. Replan when the object moves or a
route fails; surface uncertainty or ask the user when the budget expires.
Keep physical trajectory generation and motion guards in ROS. An agent selects
admitted skills rather than producing unguarded motor commands.

**Done:** the worked workflow handles missing perception, an unavailable skill,
stale targets, blocked routes, duplicate requests and process restart. Failed
preconditions prevent that step from dispatching; each completed step has
observable evidence. A generalized planner or learned skill library is not
required for the first find-object delivery.

**Owner/dependency:** Fiber workflow owner and ROS capability maintainer;
E9–E11 and E2. E5 later adds qualified grasp/place skills with their own contracts.

### E13 — Search and inspect for a target (P1)

**Outcome:** find a requested object within a declared region/budget, or report
what was actually searched and why the target remains unresolved.

**Current gap:** existing exploration visits geometric observation targets and
reports mapped area/reachability. It has no semantic target, object-found stop
condition or accounting for where a particular object could be seen.

**Smallest delivery:** let Fiber use E10 last-known locations and E9 detections
to choose approved observation poses. Reuse navigate/explore with the same
motion limits; add only the target-search coordination the current actions lack.
Track inspected views, visibility/occlusion and remaining search budget. A
candidate triggers owned-task cancellation with confirmed termination before
any replacement approach. Keep the robot outside the object's collision volume;
an object's centre is not a valid base destination or grasp pose. Exhausting
geometric frontiers cannot prove the object is absent behind occlusions.

**Done:** physical attended trials cover visible, relocated, occluded and absent
targets, similar distractors and bounded search exhaustion. Results distinguish
confirmed sighting, ambiguous candidate and “not found within searched area.”
No unbounded roaming or unnoticed budget renewal occurs after recovery.

**Owner/dependency:** perception/task owner; E4 qualified navigation, E9–E12,
and E1 physical evidence for any affected behavior.

### E14 — Verify outcomes and evaluate the whole task (P1)

**Outcome:** the robot can substantiate “I found it” and eventually “I placed it,”
including detecting when execution succeeded but the requested outcome did not.

**Smallest delivery:** define success predicates using fresh observations of the
target and requested state. Persist observation/task/goal evidence links and
check them after each relevant action. Keep the verifier separate from an
agent's unsupported claim of success. A trajectory result can prove the arm
finished moving; manipulation success needs evidence of the object state.
Build a small reproducible site scenario set and recorded-frame replay for
recognition failures. Record goal completion, false-success rate, clarification
rate, time, search effort and failure/recovery causes; choose release thresholds
before trials and keep physical measurements separate from offline results.

**Done:** negative cases include stale images, wrong same-class object,
ambiguous detections, dropped perception and a completed action with an unmet
goal. Every achieved goal has inspectable fresh evidence; unverifiable outcomes
remain unresolved or failed. Manipulation adds missed grasp, drop and placement
error when E5 is implemented.

**Owner/dependency:** robot product/perception owner; E9–E13 and E1 evidence
discipline. When inference fails and no other fresh evidence can verify the
outcome, the goal remains unresolved; unsupported agent narration cannot close it.

## Minimal goal-to-action contract

These are proposed responsibilities for implementation, not new working APIs:

| Layer | Owns | Required link/evidence |
| --- | --- | --- |
| Perception | Timestamped image/object observations and measured pose uncertainty | Observation ID, source camera/frame, capture time, model/calibration identity |
| Semantic world state | Object/place identity and last-known facts | Observation references, site/map version, freshness and contradictions |
| Fiber goal layer | Desired outcome, constraints, policy and clarification | Goal ID, resolved target, success predicate and budget |
| Fiber workflow | Bounded steps, recovery and durable coordination | Goal/plan revision to managed task IDs; evidence for each step |
| ROS task gateway | Admission, ownership and persisted execution outcome | Existing task ID/state/result and confirmed termination |
| Nav2/MoveIt and guards | Physical paths, trajectories and local limits | Native results, live safety permissions and accepted physical scope |
| Outcome verifier | Whether the requested state is actually observed | Fresh target evidence linked to the goal, including unresolved outcomes |

For “find the blue cup,” completion means a sufficiently certain fresh sighting
of the resolved target and an evidence-backed location; image-only completion
must say metric location is unavailable. Finding two matching cups prompts
clarification. A later “bring it to me” request adds a confirmed recipient/place,
qualified grasp/carry/place skills and delivery verification. It is a different
completion condition and cannot be satisfied by the find-object result.

## Execution sequence and completion metrics

The delivery target is one attended LeKiwi at one measured site, with one
managed motion task at a time. The milestones are a recoverable operator task,
bounded navigation and find, and one independently verified pick-and-place.
Role names below identify responsible teams. Reviewers can record assignments
and dates once engineering and robot access are scheduled.

| Phase | Accountable role | Depends on | Release decision |
| --- | --- | --- | --- |
| 0. Establish the supported stack | Release owner | Current source and CI | One reproducible device/compute profile and one managed simulation profile |
| 1. Close the operator task lifecycle | Fiber robot owner | 0 | An operator can recover the same task and its outcome after a disconnect |
| 2A. Make base motion and mapping dependable | Cleanroom navigation owner | 0 | A guarded route and mapping recovery work through managed tasks |
| 2B. Make the robot's observations trustworthy | Perception owner | 0 | The verifier can explain what each observation proves |
| 3. Deliver native find end to end | Fiber robot owner | 1, 2A, 2B | Direct finds and plan steps obey the same target, budget, and evidence contract |
| 4. Deliver one pick-and-place | Manipulation owner | 3 for composed delivery | One object reaches one approved destination with independent placement evidence |
| 5. Retire superseded paths and extend supported tasks | Robot product owner | Completed replacement behavior for each retirement | Every production capability has an owner, a supported caller, and an acceptance scenario |

After phase 0, lifecycle, navigation, and observation work can proceed in
parallel. Recorded data and managed simulation cover software gates while the
robot is unavailable. Site commissioning and moving promotion require the
applicable gates in [DEFERRED.md](../DEFERRED.md).

Start with a versioned operator scenario that submits a managed task through
Fiber, loses the submit reply, reconnects with the same request ID, and cancels
the owned task. Store the goal-to-task trace with the test result. Use that
scenario to establish the current behavior before extracting gateway code or
retiring an existing caller.

### Phase 0 — Establish the supported stack (E1, E7, E8)

- Record the supported device/compute and Gazebo launches, current profiles,
  service owners, and consumers of each task command surface. Use a single
  `robot_tasks` entry point for product motion. Inventory direct action calls,
  developer utilities, optional transports, and alternate profiles so each has
  a supported owner, a lab purpose, or a retirement condition.
- Reuse the release and qualification tooling. Bind the software revision,
  device and compute artifacts, compatible Fiber contract, model and camera
  fingerprints, site map/calibration, and applicable evidence to the release
  record. Expose those identifiers in the operator's task trace.
- Establish the regression baseline on the actual Fiber connector and managed
  Gazebo stack. Use the existing simulated action peers to cover failure paths
  deterministically. Confirm the native-search changes in
  [Cleanroom #196](https://github.com/robotmindio/cleanroom/pull/196) and
  [Fiber #8426](https://github.com/robotmindio/robotmind/pull/8426) before
  treating the new wire fields as part of the supported release.

**Exit:** clean-start and recovery runs identify the exact release, runtime
profile, service readiness, and capability contract. CI tests the same supported
entry point and distinguishes software evidence from physical acceptance.

### Phase 1 — Close the operator task lifecycle (E2, E11, E14)

- In Fiber, converge find, compiled plans, dashboard, and MCP on the existing
  governed dispatch, retry, cancellation, and evidence path. Keep intent,
  clarification, policy, and final goal verification in Fiber. Cleanroom owns
  task admission, resource reservations, execution state, and confirmed stop.
- In [`task_gateway.py`](../lekiwi_rmf/task_gateway.py), isolate capability
  descriptors, target resolution, and execution transitions where they can be
  exercised independently. Keep the process, journal, scheduler, and task
  contract shared. Pin task ID, generation, request intent, and original budgets
  across retries. Preserve uncertain execution until it is reconciled.
- Make the operator trace show readiness, admission, pause reasons, cancel
  requested, stop confirmed, and goal verified as distinct stages. Link the
  goal and plan revision to native tasks and evidence, and carry the same
  correlation through reconnect and recovery diagnostics.

**Exit:** one scenario suite covers duplicate requests, lost submit replies,
busy resources, reconnect, gateway and action-server restart, policy denial,
cancel before/after dispatch, and a native success with an unmet user goal.
Assertions catch duplicate physical dispatch, early resource release, and
false completion.

### Phase 2A — Make base motion and mapping dependable (E1, E3, E4, E8)

- Exercise the recorded supported profile from cold start through readiness,
  guarded exploration, localization, a named destination, and recovery. Reuse
  the same navigation and motion-ownership primitives for explore and search.
  Trace stale inputs and workspace scheduling at their source. Keep current
  speed, collision, stow, freshness, torque-hold, and independent stop rules.
- Add managed simulation scenarios for a blocked initial map footprint, recovery
  by observation, blocked routes, map revision and localization loss, withheld
  motion permission, and interrupted navigation. Measure time to readiness,
  stop confirmation, and recovery. Verify the running MoveIt and RViz defaults
  when changing that configuration.
- Prepare versioned commissioning for the site bundle, coordinate alignment,
  camera and odometry calibration, and map archive/reopen. The attended site
  gate uses the current prediction configuration and reviewed stopping evidence.
  Record configuration, payload, surface, and limits with every physical claim.

**Exit:** the managed stack recovers when new observations make the route safe
and gives a typed failure when recovery is exhausted. The software gate uses
simulation and controlled faults. Physical promotion follows E1, E3, and E4 as
applicable to the intended scope.

### Phase 2B — Make observations and world state trustworthy (E4, E9, E10, E14)

- Choose one supported primary recognizer operating point and one explicit
  fallback. Share the existing capture-time evidence rules across detector,
  search, object memory, and Fiber verifier. Consolidate the duplicated
  open-vocabulary query-label parsing in
  [`search_evidence.py`](../lekiwi_rmf/search_evidence.py#L70) and
  [`object_map.py`](../lekiwi_rmf/object_map.py#L74), with strict validation of
  query, camera, model/profile revision, timestamps, and calibration.
- Keep local geometric landmarks and captures in Cleanroom, durable identity
  and history in Knowledge, and the Fiber world view as a rebuildable
  projection. Carry observation ID, capture time, map/site/revision,
  uncertainty, and the evidence's authority through each boundary. Only use
  qualified geometry to drive to a landmark.
- Use labeled replay fixtures for distractors, two same-class instances, a
  moved object, stale input, and fallback vocabulary. Test loop closure, map
  replacement, cursor replay, evidence expiry, and a restore from backup.
  Record held-out scene groups and agree precision, recall, latency, stale
  rejection, and metric error criteria before site trials.

**Exit:** the same frame yields consistent eligibility decisions. Unaligned,
stale, or ambiguous facts produce a scoped answer or clarification. The
verifier can explain the evidence and its freshness, including image-only
observations when metric calibration is unavailable.

### Phase 3 — Deliver native find end to end (E11–E14)

- Derive native search parameters from the same verified intent in the find
  workflow and Fiber plan compiler. Pass the candidate threshold, label, and
  remaining time/travel limits to the same managed `search` capability. Cleanroom
  owns viewpoints, the detector query lease, and coverage. Fiber checks the
  requested candidate after the native stop is confirmed.
- Keep scoped misses, unobservable space, incapable recognizers, and ambiguous
  candidates distinct. Require capture-time depth evidence for negative
  coverage claims in changing scenes. Test early same-label distractors,
  target outside the initial view, occlusion, blocked routes, model loss,
  revision changes, cancel, and exhausted budgets from both Fiber callers.
- Run the complete operator journey first in CI and managed simulation, then
  as a stationary target canary. Promote moving find after the applicable
  attended navigation, perception, and search gates are recorded.

**Exit:** an eligible target is verified with fresh evidence, a bounded miss
reports its observed scope, and an unresolved stop or unverifiable hit stays
unresolved. Retries and replans preserve the original limits.

### Phase 4 — Deliver one complete manipulation workflow (E5, E12, E14)

- Select one object, payload, workspace, and destination under the intended
  hardware envelope. Build the minimum reachable approach, grasp, carry, and
  placement skill chain through existing MoveIt and guarded trajectories.
  Connect it to the existing skill admission and Fiber planning contracts.
  Start with empirical grasp and placement evidence before adding acquisition
  routes. Keep training and evaluation in the existing offline workflow.
- Add independent checks for contact, retention, and final placement. Cover a
  missed grasp, a drop, occupied destination, pose uncertainty, sensor loss,
  cancellation, and restart. Only promote a skill entry after its evidence,
  limits, and regression suite have been reviewed. Unsupported bring requests
  produce a typed capability gap.
- Verify the separate arm workspace and payload gates before supervised
  execution. Before any torque cut or service restart that removes torque,
  confirm a supported rest from fresh joints as described in
  [repository guidance](../AGENTS.md).

**Exit:** the approved object is repeatedly picked up, transported, and placed
at the approved destination. A fresh independent observation confirms placement
and the original goal records the evidence. Error cases stop or recover within
the admitted envelope and never claim delivery without evidence.

### Phase 5 — Retire superseded paths and extend supported tasks (E3, E6, E7, E8)

- Remove duplicate adapters, policies, launch routes, stale examples, and
  unsupported product-facing planner routes as soon as each replacement has
  a passing scenario and its supported consumers have moved. Keep RMF/fleet,
  charging, extra recognizers, and experimental acquisition opt-in with owners
  and their own release gates.
- For a schema cutover, hold admission, reconcile unsettled tasks, preserve
  receipts and evidence, and convert retained data with versioned offline
  migrations. Verify backup and restore and reopen on the single current
  contract. Use zero runtime backward-compatibility shims.
- Promote each later object, destination, or skill through the same
  capability, evidence, and operator tests. Generate interface references and
  supported defaults from their owners. Keep operator runbooks tied to the
  supported release, recovery, and retirement conditions.

**Exit:** the supported task matrix matches the shipped capability manifest and
docs. Each capability has an owner, a supported caller, a recovery path, and a
repeatable verification scenario. Fleet, unattended operation, and charging
have separate acceptance under their own hardware and site envelopes.

For each release, record replay/simulation results, discovered capabilities,
task success and false-success counts, duplicate dispatches, stop-confirmation
time, navigation error, search coverage and effort, recognition and grounding
error, outage recovery time, and sustained runtime. Record manipulation
outcomes once the skill is in scope. Agree physical thresholds before the trials
and link the reviewed measurements to the pinned release. Keep
[DEFERRED.md](../DEFERRED.md) as the external acceptance checklist.

Installation keeps one tracked upstream workaround: ROS and colcon setup files
read unset variables, so scripts turn `set -u` off while sourcing them (#14,
fixed upstream in ament/ament_package#170, ros/ros_environment#44,
colcon/colcon-core#749, colcon/colcon-bash#38 and colcon/colcon-zsh#33).
Retrying `rosdep update`, the separate LeRobot interpreter (numpy 2 versus
Jazzy's 1.26) and per-shell setup variants are deliberate design, not debt.

## Assessment limits

Reviewed entry points, tracked profiles, managed task persistence/admission,
exploration limits, release and CI definitions, acceptance validation and existing
acceptance/deferred records. This is a product readiness review, not a full
line-by-line security audit. The adjacent Fiber goal repository/plugin contract,
rosbridge connector/routes and camera chart defaults were inspected as source;
their deployed configuration and any other perception services were not audited.
Absence findings about recognition/planning concern this ROS repository and
these inspected integration paths, not every RobotMind service. No live motion, hardware modification, external
Fiber policy update or deployment was performed. Shared-memory recall was
unavailable because its refresh credential was missing; repository sources were
used instead. Branch validation results and the review link are recorded in the
delivery message; local tests do not close the physical or hosted-CI gates above.
