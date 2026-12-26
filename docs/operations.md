# Operations: budgets, health, data and compatibility

How the robot measures its latency budgets, reports health, isolates learned
code, classifies and backs up its local data, and keeps its versioned contracts
compatible with RobotMind. Cluster-side counterparts (perception-provider and
Knowledge dashboards and alerts, Knowledge retention classes and restore
reconciliation, Fiber's `robot_world_v1` migration) live in the robotmind
repository.

## Latency budgets

Every operation that turns sensor data into action records one sample per
stage per answer and publishes `lekiwi/budget/<operation>` on `/diagnostics`
once a second ([`latency_budget.py`](../lekiwi_rmf/latency_budget.py)). The
stage vocabulary is closed: `sensor_age`, `queue`, `inference`, `network`,
`planning` and `execution`. Operations are the keys of
[`config/latency_budgets.yaml`](../config/latency_budgets.yaml), so status names
and keys are bounded; task, goal and entity IDs stay in the journal and logs.

| Operation | Node | Stages | Age gate for control |
| --- | --- | --- | --- |
| `perception` | `object_detector` | sensor age at receipt, queue (robot wait plus the provider's decode and queue), inference (the provider's reported model time, or the local call), network (round trip the provider did not account for) | `max_source_age_sec` |
| `skill_control` | `skill_runner` | oldest input of the observation, policy chunk, chunk execution | `max_observation_age_sec` |
| `navigation` | `robot_explorer` | `ComputePathToPose`, `NavigateToPose` | the explorer's service and navigation timeouts |
| `task` | `robot_tasks` | admission to dispatch, dispatch to journaled terminal state | each capability's own limits |

Each status carries `<stage>_p50_sec`, `_p95_sec`, `_p99_sec`, `_count` and
`_budget_p95_sec` over the last 512 samples, plus `max_age_sec`, `fresh`,
`late`, `late_in_window` and `invalid` (negative or non-finite samples, which
never lower a percentile). It is WARN when a stage's p95 exceeds its budget or
an answer in the window missed the age gate.

An answer older than its operation's age gate never feeds control:

- The detector does not publish a detection that finished after
  `max_source_age_sec`; it is counted as late. Captures that were fresh remain
  in the observation store as history.
- The skill runner discards a chunk whose observation aged past
  `max_observation_age_sec` while the policy computed it, observes again, and
  reports `late_chunks` in the result. Three late chunks in a row, or a run in
  which every chunk was late, fail the run instead of idling the arm.

The tracked budgets derive from the existing limits and the measured GPU
provider p95; the stages of each gated operation sum to no more than its gate.
Replace them with measured p95 plus margin once the deployed diagnostics have
recorded normal load and controlled saturation (both cameras at the maximum
rate with the provider loaded). A budget never widens an age gate.

## Liveness, readiness and capabilities

- Liveness is the process: the systemd services and the nodes' diagnostics.
- Readiness is the minimal dependency set for an operation:
  [`stack_readiness.py`](../lekiwi_rmf/stack_readiness.py) for navigation and
  exploration, the detector's per-camera `lekiwi/perception/<camera>` status
  for recognition.
- Capabilities are `/robot/capabilities`: each capability's availability,
  parameters and defaults, the observation services, the perception query, the
  object map and spatial memory. `available` means enabled and discovered, not
  physically permitted. An available observation or object service is not ready
  for 3D pose: each observation states its own `grounding` (`image_only`
  without a validated calibration) and each object-map entry its `method` and
  `qualified`.

## Supported path for attended tasks

Use the split device/compute profile for the attended robot and the repository's
managed Gazebo profile for software verification. The device owns motor and
sensor services. The compute stack owns the task journal, mapping, Nav2,
MoveIt, perception, and the local safety supervisor. Fiber owns goal admission,
the operator view, and outcome verification. The supported operator routes
submit motion to the same `/robot/tasks/v2/submit` service.

| Surface | Operator or maintainer use |
| --- | --- |
| Fiber dashboard, MCP, and deployed connector | Managed tasks, cancellation receipts, and evidence-backed results |
| `scripts/sim-up.sh` and managed ROS tests | Reproduce the task lifecycle with the native executors and local guards |
| Direct arm jog, episode recording, and standalone calibration tools | Commissioning and acquisition under the owning procedure and safety profile |
| Wired launch, optional MQTT TaskApi bridge, and RMF navigation | Separately configured integrations with their own deployment and acceptance |

Use the source and installed-artifact manifest from the
[split deployment procedure](real-robot.md#coordinated-split-deployment)
with the role, build evidence, compatible task schema, and applicable site
acceptance when recording a release. Keep discovered service readiness,
permission to move, and physical qualification visible as separate observations.

## Learned code and model loading

Recognizers load only files pinned by size and SHA-256 in
`config/recognition_models.yaml`, with `local_files_only` and
`use_safetensors`; remote providers must echo their pinned operating-point
hash. Skill checkpoints pass `skills.verify_artifact` before loading: only
regular safetensors and JSON files, no links or subdirectories, not
world-writable, no JSON key that names code to import (`class`, `auto_map`,
`_target_`, `trust_remote_code`, `custom_pipeline`; LeRobot would import and
instantiate a processor step's `class`), and the checkpoint matching the
registered `artifact_sha256`, a digest over every file the runner loads
(weights, configuration, processors and normalization tensors). The policy
loads with the Hugging Face hub offline and without torchvision's backbone
download.

## Data classes, backup and restore

[`config/data_retention.yaml`](../config/data_retention.yaml) defines the
robot-local classes; retention references the parameter that enforces it.

| Class | Where | Retention and expiry | Mode |
| --- | --- | --- | --- |
| Transient buffer | RAM queues; unpinned captures in the observation store | `retention_sec` (7 days), 100,000 records or 2 GiB; expired evidence answers `evidence_expired` | 0600 |
| Pinned evidence | Observation store pins | Pin expires `retention_sec` after pinning; at most half the quota | 0600 |
| Training samples | `~/.ros/lekiwi/episodes` | Never automatic; removed by the operator after the cluster export is acknowledged | 0700 |
| Model artifacts | `~/.ros/lekiwi/models`, `~/.ros/lekiwi/skills` | Kept while tracked configuration references them | 0775 |
| Object map | The spatial memory store (`config/spatial_memory.yaml`, `objects_*`) | Never by age: at most `objects_max_objects` (2,000) entries and `objects_max_history` (20,000) events; only an entry proven `absent_at_last_place` is removed, after `objects_absent_retention_sec` (30 days) or to make room | 0600 |

`scripts/robot-data.py audit` reports anything more permissive than its class.
The object map is working memory inside the spatial memory store, which
`config/data_retention.yaml` lists as a backed-up store and not as a class.
Backups snapshot the task journal, observation records and evidence, spatial
memory and arm calibration together. Each database owner holds an exclusive
process lock while running. Backup and restore acquire all three database locks
before copying, so the spatial observation cursor cannot advance past the saved
observation sequence. Model and skill manifests contain sizes and digests for
reinstalling the pinned artifacts. Snapshot the separate RTAB-Map database with
`scripts/rtabmap-db-maintenance.py --backup SOURCE DESTINATION`.

1. Secure the arm and stop the compute stack according to the
   [deployment runbook](real-robot.md#coordinated-split-deployment). Stop manual ROS
   launchers and end calibration before working on their files.
2. Run `scripts/robot-data.py backup <backup>` for the active ROS domain.
   `scripts/robot-data.py restore <backup>` checks the hashes and validates
   every staged store before activation. Offline migration preserves the journal
   task IDs, pending cancellation intent, receipts and resource reservations.
3. Restore keeps the original files beside their replacements as
   `<name>.pre-restore-<UTC>`. On a replacement failure it restores all original
   members. If the process is killed or the machine loses power, the durable
   transaction record keeps the database owners fenced. Run
   `scripts/robot-data.py recover` with the stack still stopped. Recovery either
   restores the original generation or completes an already committed activation.
4. `scripts/robot-data.py verify` checks the three database layouts, integrity,
   spatial observation cursor and canonical observation documents against their
   evidence. Restore rebuilds indexes on staged copies. The verification reports
   `visual_evidence=verified` with at least one record when every image digest
   matches. Missing or damaged images remain unavailable as evidence.

Deployment prepares an older format before selecting the release and logs the
opening backup path with the previous release SHA. Keep the backup with that
sealed release until its rollback window closes. A rollback across a data
format change restores the opening backup with
`scripts/robot-data.py restore <opening-backup> --release <previous-release-sha> --sealed-release <compute-release>`
while both stacks are stopped. Use the matching sealed source and install on
both machines for the next start. The rollback command requires settled tasks
and checks the opening copies with the sealed release's owning readers before
replacing the stores.

The split deployment activation record binds the opening and selected releases
on both hosts to the ROS domain and data backup. When the opening launch
published its mapping inputs, the record includes its approved map manifest
digest or RTAB-Map database path. An opening graph snapshot, when present,
shares the same stopped-stack backup directory. Use
`scripts/rtabmap-db-maintenance.py --verify <opening-backup>/rtabmap` to check its
digest and SQLite integrity. Graph recovery is a separate offline step. See
[real-robot deployment and rollback](real-robot.md#coordinated-split-deployment).

An in-place format migration preserves the observation epoch when the retained
head and capture identities match. An older or detached snapshot starts a new
epoch and updates the restored spatial cursor with it. External consumers restart
from cursor zero for the new epoch, so sequence numbers can repeat without
skipping captures.

## Disk budget and automatic cleanup

The robot and its compute host each have a fixed disk that everything else on
the machine also writes to. Five things bound it, so a full card is not
something an operator has to notice:

| Bounds | Where | Behaviour |
| --- | --- | --- |
| Journal | `systemd/journald-lekiwi.conf`, installed as `/etc/systemd/journald.conf.d/lekiwi.conf` | 512 MB on disk (64 MB per file), 128 MB in RAM, two weeks of retention, and it gives space back when less than 1 GB is free |
| ROS logs | `systemd/lekiwi-ros-logrotate.conf` and `.timer` | Hourly, 25 MB per log with six archives; removes logs untouched for four days except one a process still holds open |
| logrotate state | `scripts/prune-ros-logs.sh`, from `lekiwi-ros-logrotate.service` | Drops entries whose log is gone and sets entries a clock jump left in the future to now; either one would otherwise make logrotate force a rotation and log an error every five minutes |
| Release workspaces | `scripts/prune-release-builds.py --retain`, from `stage-release.sh` and the daily timer | `current`, `previous`, process-referenced, locked worktrees and the three newest sealed releases; unreferenced dependency overlays go, with a receipt for every removal |
| Everything else | `scripts/disk-hygiene.sh` and `lekiwi-disk-hygiene.timer` | Daily journal vacuum, rotated system logs over 100 MB, snap cache and superseded revisions, apt cache, Trash older than 30 days, retired `.stale-`/`.corrupt-` RTAB-Map databases older than 14 days |

`scripts/disk-hygiene.sh` is a dry run unless `--apply` is given, and it exits
non-zero when less than 1 GiB is free after cleanup, so `systemctl --failed`
shows it. See what the next run would remove:

```bash
sudo scripts/disk-hygiene.sh --user "$USER" --workspace "$HOME/lekiwi_ws"
```

It keeps the data classes above, qualification evidence, Trash newer than 30
days, and bounds `/var/log/syslog*` at 100 MiB per file including the active one
(a chatty desktop app took it to 1.6 GB in an hour). A
build that fills the disk between two runs is still the operator's problem: the
timer runs once a day, and `stage-release.sh` refuses to start under 1 GB
(device) or 4 GB (compute) free.

## Versioned contracts and compatibility

| Contract | Producer | Consumers | Compatibility |
| --- | --- | --- | --- |
| Task journal (`user_version` 5) | `robot_tasks` | itself; restored backups | The gateway opens schema 5. Offline restore prepares older stores and preserves cancellation intent and uncertain delivery |
| `/robot/tasks/v2/*`, `/robot/capabilities` | `robot_tasks` | Fiber robot connector | Schema 2 task requests and original task IDs for status and cancellation |
| Observation store (`user_version` 1), documents and `/robot/observations/*` (`schema` 1) | `object_observations` | Fiber sighting importer, search evidence | IDs are content digests; a reused ID with other content is refused |
| `robotmind.spacetime/1` | `spatial_memory` | Knowledge spacetime memory, search | Shared conventions in [spatial memory](spatial-memory.md) |
| `lekiwi.object_map/1` (`/robot/objects/query`; tables of spatial database version 4) | `spatial_memory` | `robot_tasks` object targets; allow-listed for Fiber | `robot_tasks` refuses an answer under another schema; versioned offline restore prepares older spatial databases |
| `/robot/perception/profile` (`schema` 1) | `object_detector` | search, Fiber | Every frame records the model and query revision it ran under |
| Perception provider `/v1/infer` (`schema` 1) | RobotMind perception-provider | `object_recognition` | A response outside the pinned operating point is refused; `timings_ms` is optional |
| Skill registry | `config/robot_skills.yaml` | `skill_runner`, `robot_tasks` | Exact field set; a malformed entry rejects the registry |
| Backup manifest (`lekiwi.robot_data_backup/1`) | `scripts/robot-data.py` | its restore | Unknown schemas and stores are refused |

`robot_world_v1` is Fiber's bounded site catalog; this repository neither
produces nor reads it. Its migration into Knowledge sightings and the
retirement condition of its compatibility window are in robotmind's
`fiber-core/docs/ROBOT-GOALS.md` and `retirement-gates.md`.

The task journal's v0–v4 migrations belong to `scripts/robot-data.py restore`
while retained backups contain those versions. `scripts/robot-data.py verify`
reports the installed schema and qualifies it for gateway startup. Retire an
offline migration after the oldest supported backup passes without it.

Spatial schema upgrades add the metric-evidence provenance columns on the
staged copy. Existing landmark history and map identities are retained.
Landmarks require a fresh metric measurement with active recognizer provenance
before the task gateway can use them as motion targets.

The offline observation migration marks a retained closed proposal when its
capture and inference IDs establish that operating point. Verification requires
the current vocabulary and canonical query fields for all restored records.
Capture IDs, pins and JPEGs are retained. A backup whose provenance cannot be
established is rejected before activation, with its offending sequence reported.
Qualify the supported opening backup and rollback writer before reopening
observation ingestion and Fiber's archival sync.
