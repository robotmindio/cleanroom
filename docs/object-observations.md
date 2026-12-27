# Object perception and evidence

Perception publishes bounded candidates for every native class of the selected
checkpoint, plus immutable image evidence. Goal-specific class filtering (for
example Fiber's cup request) belongs to the consumer. Perception cannot
authorize motion or complete a goal. Fiber's existing verifier owns goal
completion. Image recognition, color classification, metric grounding and moving
search have separate qualification gates.

## Install and describe the operating point

```bash
scripts/install-object-model.py
scripts/object-perception.sh --describe
scripts/object-perception.sh
```

The installer follows the local model selected in `config/object_perception.yaml`,
which is the fallback when the primary is a remote provider.
Artifacts are pinned by upstream revision, file size and SHA-256 in
`config/recognition_models.yaml`. Startup verifies every file and never downloads
weights. RT-DETR and Grounding DINO use a separate CPU environment under
`~/.ros/lekiwi/perception-venv`; the installer creates it with tracked package
requirements and a compatible CPU Torch/Torchvision pair. ROS and motor-driver
Python installations are not modified. Models remain outside Git.

An earlier local **development** benchmark used RT-DETRv2-R18 at 384×384 and a
0.50 score threshold. It detected the three retained patterned-mug frames at
0.693–0.706, where YOLOX missed them. Warm processing was approximately 0.89 s;
the first measured frame took 6.76 s. This one scene establishes a reproducible
improvement, not site qualification. Production start is enabled for observation
only in `config/object_perception_deployment.yaml`. Native search availability
is configured separately in `config/exploration.yaml`; reach stays off.

`model_sha256` identifies pinned artifacts, backend, input size, preprocessing
revision, label output (`native`, or `query` for open-vocabulary recognizers) and
actual runtime package versions. Proposal thresholds have their own
`profile.revision`. Model or runtime changes require a newly admitted model
identity; threshold changes require an admitted proposal profile. The
`--describe` output supplies the exact model and camera identities to put in a
reviewed Fiber profile. Old weight-only profiles must not be reused.

The fixed comparison choices are `yolox`, `rtdetr_v2_r18` and
`grounding_dino_tiny`. Install an alternative with `--name NAME`. The latter is
an offline open-vocabulary diagnostic that localizes the active query (below);
its labels are the matched query phrases and its scores are not
interchangeable with closed-vocabulary detector scores. YOLOX labels come from
its 80 COCO classes and RT-DETR labels from the checkpoint's `id2label`.
Closed-vocabulary detections are suppressed per class, so overlapping objects of
different classes both survive; Grounding DINO prompt phrases share one
suppression group because synonymous phrases propose the same object. A frame
keeps its 20 highest-scoring detections; lower-scored objects in a more
cluttered frame are absent from that observation.

Perception parameters are fixed at startup because they form the admitted
operating point. A runtime `ros2 param set` on them is rejected with a reason
instead of succeeding without effect; change the tracked configuration and
restart. No
model cascade or language-model completion authority is introduced. The
vendored YOLOX implementation lives directly in the Python package; its
upstream license/provenance remain in `thirdparty/opencv_yolox/`.

## Local CPU mode

Use the installed RT-DETR checkpoint as the primary detector when the requested
native class (for example `cup`) needs fresh evidence without a remote inference
round trip:

```bash
scripts/object-perception.sh --describe --mode local
scripts/object-perception.sh perception_mode:=local cameras:=front
```

Both nodes load `config/object_perception_local.yaml`. The descriptor selects the
same model, runtime and standard RT-DETR profile as the launcher. The script uses
its own repository launch file and Python package so a source checkout cannot
silently launch another installed version. The default `remote` mode retains the
open-vocabulary detector and local fallback.

Local mode has a closed vocabulary. It does not implement an open query such as
`green spiky ball` or a learned `durian seed` concept. Keep those requests on the
remote operating point and qualify their views separately. Image inference is
local; a deployed Fiber verifier still has its own transport latency.

`config/fiber_perception_local_profile.json` is a disabled, cup-only image profile
for this mode. It retains the 0.5 minimum score, 2 s evidence age, 2 s confirmation
window, and no moving search. Read the actual descriptor before admitting its
runtime identity. Production perception runs the remote operating point; the
local mode stays a canary.

A 2026-10-30 qualification harness completed three cup goals against live camera
observations, real immutable pins and both JPEG hashes. The oldest evidence at
verification was 1.325, 1.570 and 1.352 s. This used isolated SQLite persistence
and local workflow scheduling: it validates the local robot integration, not a
deployed Fiber/Temporal goal or independent category recognition. Metric distance
and grasp acceptance remain separate.

## Remote GPU provider and local fallback

`config/object_perception.yaml` selects `grounding_dino_tiny_gpu`: the same pinned
Grounding DINO weights as `grounding_dino_tiny`, served by
RobotMind's `perception-provider` on the cluster GTX 1070. The endpoint lives in
`config/perception_providers.yaml` (Tailscale address, 3 s timeout, because the
provider is reached over a DERP relay with no direct path) and is not
part of any identity. The recognizer sends the frame's evidence artifact (the
quality-80 JPEG that is also stored, byte for byte) plus the frame's query
phrases and proposal profile, and accepts a response only when it echoes the pinned
`provider_model_sha256` (the provider's hash of its weight files, Torch/CUDA and
transformers build, and GPU), the exact effective prompt and thresholds, the
profile parameters, and the SHA-256 and size of the image it was sent.
Suppression is the provider's: it applies the profile it echoed and reports the
suppressed phrases as `alternatives`. The robot validates the returned boxes,
scores, alternatives and detection count and does not suppress again. Measured
on the cluster, GPU and CPU results for one image agreed to 1e-4 in score and
0.01 px.

`fallback_model_name` (`rtdetr_v2_r18`) serves frames while the provider is
unreachable, busy, not ready, too slow, or answering outside its pinned identity.
After a failure, frames skip the primary for 1 s; each further failure doubles
that wait up to 10 s and a served frame resets it, so a transient fault is
retried promptly and a long outage costs one timeout per 10 s. Up to two
requests may already be in flight when a failure arrives. Fallback frames go to `/robot/perception/<camera>/fallback/...`, and
the collector records them under the fallback's own `model_sha256`, so every
observation names the recognizer that produced it. `--describe` prints both
identities. A Fiber profile that admits both accepts either source; one that
admits only the GPU identity ignores fallback observations. Diagnostics report
`served_by`, `fallback_published` and the primary failure reason, and warn while
the fallback is serving. A local CPU Grounding DINO is not a useful fallback:
at 15–19 s per frame it cannot meet the 2 s freshness limit.

A provider rebuild that changes Torch, CUDA, transformers or the GPU changes its
hash. Until `provider_model_sha256` and the Fiber profile are updated together,
the fallback serves every frame.

## Open-vocabulary query

The detector owns the active query and exposes its operations through
`/robot/perception/set_query` (`lekiwi_rmf/srv/SetPerceptionQuery`). Every
call names its operation. Commissioning `SET` replaces the unreserved query. An
expected revision fences concurrent commissioning changes. Empty labels and
concepts select the tracked default. `part_of` ties parts to their whole and
`concept_revisions` selects learned concepts. Robot workflows use `ACQUIRE`
with an exact lease ID, query and bounded absolute deadline, then `RELEASE`
with that ID. The detector preserves commissioning parts and concepts, holds
the managed Search override until its task releases it, and exposes the lower
lease or commissioning query when that override ends. Detector restart loads
the tracked default. Workflows reacquire their query from the current detector.
The native capability manifest advertises the query service's availability,
label normalization, allowed separators and size limits under
`observations.query`. Fiber Plan uses those constraints to check proposed
queries. The detector validates and applies the lease for both Find and Plan.

- Labels are NFKC-normalized, lower-cased and whitespace-collapsed, then
  de-duplicated in order. A label may contain only letters, digits, spaces,
  hyphens and apostrophes; `.` is Grounding DINO's phrase separator.
- At most 16 labels of at most 48 characters, and a prompt (`a. b.`) of at most
  254 characters, so Grounding DINO's 256-token text limit never truncates it.
- A [search](active-search.md#the-label-and-the-perception-query) task reserves
  the effective query until its confirmed stop. The detector can release an
  underlying workflow lease while keeping that Search query active.
- Empty labels restore the tracked `default_query` list in
  `config/object_perception_deployment.yaml`, which is also the startup query of
  every open-vocabulary recognizer. It is deployment configuration: extend the
  list to extend the vocabulary. It is not part of `model_sha256`; changing it
  changes the recorded query revision only, and does not qualify recognition of
  the added labels. Name each kind of object once: cup/mug synonyms lowered
  confidence and produced fused labels in the native robot-camera trial.

- `expected_revision` fences commissioning changes to the revision the
  operator read. The response reports the effective revision, labels and any
  successful lease ID. Closed-vocabulary primaries reject setting or acquiring
  an open query.

The query's revision is the SHA-256 of its canonical labels (plus parts and
concepts when present). Each inference snapshots the query and the proposal
profile before it runs, and every frame is published with a capture-stamped
`lekiwi_rmf/msg/PerceptionOperatingPoint` on
`/robot/perception/<camera>[/fallback]/operating_point`: model SHA-256, profile
document, query document, the SHA-256 of the input artifact, per-detection
evidence, the provider run reference and, for fallback frames, why the primary
was unavailable. The collector synchronizes it exactly with the image and
detections and accepts it only if the profile proves its revision and the query
is canonical. A query or profile change during inference therefore never
relabels the frame that was already running. The observation records
`vocabulary: open` and `query` (revision, labels, prompt), and its `id` is
`sha256(capture_id:model_sha256:profile_revision:query_revision)`. The same
capture under another query or profile is a distinct inference. Fallback frames
are recorded as `vocabulary: closed` without a query, with
`sha256(capture_id:model_sha256:profile_revision)` and a `degraded` reason: they
never claim to answer a query they cannot express. `/robot/perception/profile`
republishes on every change, with the primary's `labels` equal to the labels and
concept names in force, and `/robot/capabilities` advertises the services under
`observations.query` and `observations.proposal_profile`.

A label may declare the whole it is a part of (`part_of`, parallel to `labels`).
A part detection is tied to the smallest detection of that whole containing at
least 80% of it (`part_of: {index, label, containment}`); without one it stays
unassigned (`part_status: no_referent`). States such as on, hot or held are not
visual labels and are not produced here.

## Proposal profiles

Thresholds, suppression, resolution and the per-frame budget form a **proposal
profile**, separate from the model identity (`lekiwi_rmf/perception_profiles.py`).
`model_sha256` pins weights, runtime and input normalization only. Each backend
specifies its parameters with type, range, unit, cost (`postprocess`,
`inference` or `retention`) and meaning; a parameter a backend cannot honour is
refused with its reason rather than ignored, and a profile must be complete.
`config/perception_profiles.yaml` holds the tracked profiles; every recognizer
starts on `default`. The tracked `standard` profiles keep the previous operating
point: 0.50 score or box threshold, 0.25 text threshold, NMS IoU 0.50 (per label
for closed catalogues, across the prompt for open queries, keeping suppressed
phrases as `alternatives`), at most 20 detections, Grounding DINO shortest edge
800, and a provider proposal floor of 0.30 for replay.

`/robot/perception/apply_profile` (`lekiwi_rmf/srv/ApplyPerceptionProfile`)
switches one recognizer (`role` primary or fallback). It requires the
`expected_revision` in force and exactly one source: a tracked `profile_name`,
`revert_to_revision` from this detector's history (the exact earlier revision),
or `parameters_json` with the `evidence_id` of a calibration study that selected
exactly those parameters for this recognizer. Before the swap the detector runs
the candidate once on a synthetic capture on the same recognizer; a remote
provider must echo the candidate's parameters. A failed probe leaves the
previous profile active and publishes nothing. The response reads back the
profile in force, the profile topic republishes, and `profile_applied` is
logged only after the swap. Search coverage credits only frames whose profile
revision is the one its session admitted (`ignored_other_profile` otherwise).
Runtime ROS parameter changes remain rejected; a persistent default is a
tracked change to `config/perception_profiles.yaml`.

## Capture artifacts and replay

Every recognizer consumes the frame's stored evidence: the detector encodes the
capture once as JPEG quality 80 (`capture_artifact`), sends those bytes to a
remote provider and decodes them for local models; the collector encodes the
same pixels to the same bytes and records `evidence.model_input` when they match
the frame's input digest. A stored observation, or the same bytes stored
byte-exact in Knowledge, is therefore a replayable capture.
`scripts/replay-perception.py RECORD ARTIFACT --model-name NAME` re-runs it under
the record's own operating point (and reports `reproduced`) or under another
`--profile`, `--profile-json` or `--labels`, which produces a new inference ID on
the same `capture_id`. It writes a report and never touches the robot or the
store. The remote provider additionally keeps bounded proposals and images for
its own `replay` and `evaluate` operations by `provider_run.run_id`.

## Abstention

Each observation records `input_quality` (mean luma, Laplacian sharpness and
`dark`, `overexposed` or `blurred` flags against the capturing camera's
`input_quality` limits in `config/object_cameras.yaml`) and typed `abstentions`, each with the
next information that would answer it: `no_candidate` (another viewpoint or a
memory query), `low_quality_input` (light, glare or a steadier view),
`geometry_unavailable` with the depth reason (`no_depth_calibration`,
`depth_out_of_sync`, `calibration_mismatch`, `too_few_valid_depth_samples`,
`incoherent_depth`, ...; a depth observation) and `provider_unavailable` on
fallback frames. `ambiguous_identity` is Knowledge association's outcome, not a
per-frame result. An abstention is never resolved by lowering a threshold: an
untracked profile needs a selected study.

## Calibration studies and learned concepts

`scripts/calibrate-perception-profile.py MANIFEST --model-name NAME --candidates
CANDIDATES.json --output REPORT` freezes the corpus hash, splits, the query an
open-vocabulary recognizer answers (the manifest's label vocabulary), objective
(macro F1 over labels), regression rule (no label F1 or recall, and no condition
with at least five scenes, may drop by more than 0.02) and a seeded paired
bootstrap over scene groups. It searches the candidates on development, then
evaluates the current profile and the best candidate once on held-out. It
selects only when the lower 95% bound of the held-out macro-F1 gain is above
zero and nothing regresses. The content-addressed record, with per-label and
per-condition results for every candidate, goes to
`~/.ros/lekiwi/perception/studies/<evidence_id>.json`; apply a selection with
`parameters_json` and that `evidence_id`, and revert with the recorded
`revert.revision`.

`scripts/learn-perception-concept.py MANIFEST` teaches a new category from
byte-exact views, such as Knowledge appearance-gallery region observations and
their source artifacts, without retraining the detector. Taught positives and
negatives become exemplar embeddings from the provider's encoder. Held-out
positives and negatives calibrate the match profile, a minimum similarity to
the exemplars and a minimum margin over the nearest taught negative, so that
the most held-out positives and no held-out negative are admitted. The margin
stays 0 unless it recovers positives that a similarity threshold alone would
lose, and the robot refuses a provider match that falls below a fitted margin.
Views that cannot be separated are refused, because that
concept needs a reviewed dataset and a trained detector instead. The concept
(name, prompts, encoder identity, exemplars, match) is stored by revision under
`~/.ros/lekiwi/perception/concepts/`. Name it in `set_query` as
`concept_revisions`: the provider proposes regions for its prompts and keeps
only those that match its exemplars, labelled with the concept name and its
similarity evidence. Only the remote recognizer can match concepts.

## Camera binding and coverage

`config/object_cameras.yaml` binds each camera ID to its source topic, optical
frame, mount, CameraInfo, registered depth and optional measured calibration.
`config/object_perception_deployment.yaml` selects the camera IDs to serve. It
selects all three mounted cameras (`front`, `wrist`, `astra_color`); front and
wrist are image-only. Astra's registered depth
belongs to Astra. Changing an image topic cannot silently inherit Astra identity
or depth. Calibration paths must be relative tracked files. Aliased image
sources, duplicate optical frames and calibration identity mismatches fail at
startup; runtime captures with the wrong frame are rejected.

`camera_sha256` fingerprints the binding and calibration content. Changing a
binding requires a new matching Fiber profile even if its camera ID is unchanged.
Each camera's `input_quality` limits live beside its binding but outside that
fingerprint: they decide abstention reasons, not which physical source a frame
came from. They are engineering defaults until
[threshold calibration](threshold-calibration.md) records a fit for that camera.

One recognizer fairly schedules the newest pending capture of each selected
camera that is publishing. One collector owns the database and global services.
A selected camera that stops publishing degrades only its own coverage: the
others keep being served, and `/robot/observations/status` reports each stream's
readiness separately (its overall success still requires every selected stream
ready, so a caller that needs one camera reads that stream's entry). Camera
coverage and the aggregate processing budget are unqualified until measured;
the two-Hz setting is a total inference start limit, not two Hz
per camera. Do not increase front resolution without measuring optical quality,
transport, processing latency and the camera's corresponding calibration, and
not beyond the evidence pixel budget (see ROS contracts).

## Freshness and stationary evidence

Sensor-compatible KEEP_LAST depth one, separate ROS callback groups and a
four-thread executor keep receipt and profile verification running beside inference.
Remote recognition allows at most two requests in flight, each on its own reusable
HTTP connection, so waiting for one response does not delay sending the next capture.
Local models remain exclusive. At most one pending frame per camera is retained;
a full pipeline leaves that newest frame in its slot instead of queuing work.
The front sensor bridge exports at most five frames per second to reduce time spent
waiting for the next capture; inference still starts at most twice per second.
Newer frames replace pending ones. Both start and completion check
capture freshness, with the existing two-second limit. Clock changes clear
pending captures and invalidate in-flight results. The collector rechecks age
after image encoding and geometry work.

Query/profile snapshots and remote timing measurements belong to each request,
including when responses finish out of order. Uncertain POSTs are not retried.
Overlapping requests do not establish deployed goal acceptance; final verifier
age, hash, owned pin, cancellation and deadline checks still apply.

`/diagnostics` exposes per-camera received/published/rejected/overwritten counts,
source/output age, inference duration and rolling p95, pending frames and the
operating-point identities. Query/status expose each camera's ingestion age and
readiness. ROS launch supervises process shutdown; under severe CPU/memory pressure an
in-flight Torch operation may require its existing termination escalation.
A stale or overloaded pipeline reports unavailability rather than
pretending that an empty historical result is current.

Each collected observation has a `stationary` flag derived from read-only
`/wheel/odometry` feedback at capture time. The preceding window must cover at
least 0.25 s without gaps over 0.15 s, ending within 0.10 s of capture. Speed must
remain within 0.01 m/s and 0.03 rad/s, displacement within 5 mm and yaw change
within 0.02 rad. Arm-mounted cameras additionally require complete joint feedback
stable within 0.01 rad. Missing, malformed or stale feedback makes the flag false.
This does not change torque, arming or any motion state.

Moving observations remain useful search candidates. They cannot complete a
goal: the verifier requires two stationary, fresh, distinct captures of the same
unambiguous candidate within the admitted confirmation window (at most two
seconds), with matching camera/frame/dimensions, consistent boxes and compatible
metric positions when requested. It re-reads authoritative records and pinned
JPEG hashes before its existing atomic completion transaction. Repeated frames
do not make systematic recognition errors independent.

## ROS contracts

| Interface | Contract |
| --- | --- |
| `/robot/perception/<camera>/detections` | `vision_msgs/Detection2DArray`, original capture header, source-pixel boxes, native label as `class_id`, at most 20 by score. Persistent track IDs stay empty. |
| `/robot/perception/<camera>/source_image` | Canonical BGR image, exact same capture header and no overlays. |
| `/robot/perception/<camera>/operating_point` | `lekiwi_rmf/msg/PerceptionOperatingPoint`, exact same capture header: model SHA-256, profile, query, input artifact digest and per-detection evidence of that frame. |
| `/robot/perception/<camera>/fallback/{detections,source_image,operating_point}` | The same contracts for frames the configured fallback recognizer served; recorded under its own `model_sha256`. |
| `/robot/observations/events` | Schema, immutable observation ID and sequence; a wake-up hint, not authority. |
| `/robot/observations/query` | Bounded cursor/ID metadata query with optional label, time, camera and place filters; `streams`, aggregate `stream_ready`, epoch, eviction and cursor-gap state. |
| `/robot/observations/evidence` | ID-only JPEG lookup with SHA-256; no filesystem path accepted. |
| `/robot/observations/pin` | Idempotent goal-owned evidence reservation within existing quotas. |
| `/robot/observations/status` | Requires all configured camera streams to be fresh and healthy. |

The collector uses ROS `message_filters.TimeSynchronizer` to pair, by exact
stamp, each `source_image` and `detections` with the
`lekiwi_rmf/msg/PerceptionOperatingPoint` on `/robot/perception/<camera>[/fallback]/operating_point`,
and stores a frame only when that operating point names the recognizer identity
the collector computed from the same tracked `model_name`. It therefore collects
this repository's `object_detector`; a detector that publishes only the standard
`vision_msgs` topics produces no observations.

Queries accept `{"after_sequence":0,"limit":20}`. Subsequent cursors include the
returned `epoch`; a new database requires restarting from its head. ID queries
use `{"observation_ids":["<64 lowercase hex characters>"],"limit":20}`. Inputs
are capped at 4 KiB, metadata at 64 KiB, and evidence at 384 KiB before base64.
A frame is admitted only within the pixel budget that cap guarantees at JPEG
quality 80 whatever the frame shows (436,906 pixels: 640×480 and 768×544 fit,
800×600 does not); a larger frame is rejected on receipt with that reason,
before inference. A higher-resolution camera needs a larger evidence cap, which
the store, the evidence service and Fiber's verifier share.
`latest_sequence` is a live-consumer admission head; `next_sequence` paginates
history and does not prove freshness. `evicted_sequence` is the highest
sequence ever evicted: every unpinned record up to it is gone.

Use `{"latest":true,"camera_id":"front","limit":20}` to read the native
camera tail without a cursor. The metadata bound keeps the newest records and
the response lists them in sequence order. A cursor from another generation
returns `error=epoch_changed`. The stream fields distinguish fresh ingestion
(`ready`) from a fresh frame that passed the input-quality assessment
(`evidence_ready`).

A cursor query may add recall filters, all optional and combined: `labels`
(1–20, matched case- and spacing-insensitively against any detection),
`since_unix_sec` and `until_unix_sec` (capture stamp), `camera_id`, and `near`
`{"x", "y", "radius_m", "revision"}`, which matches captures whose capture-time
`map_pose` was solved in that revision with the camera within `radius_m` of the
point. Coordinates of different revisions are not comparable, so a capture of
another revision or without a map pose never matches `near`; the
[object map](object-map.md) answers "what is here" across revisions. A filtered
query examines at most 2,000 stored records and `next_sequence` resumes after
the last one examined, so a page can be empty while `next_sequence` is still
below `latest_sequence`. Filters cannot be combined with `observation_ids`.

`capture_id` hashes camera/frame/stamp. The observation `id` is
`sha256(capture_id:model_sha256:profile_revision[:query_revision])`, the query
revision being present for open-vocabulary frames, so one capture recognized
under two operating points yields two coexisting observations. Same-content replay is idempotent; different
content for the same observation ID fails explicitly. Metadata and JPEG are
one private SQLite transaction. A process lock prevents competing writers.
Journals are separated by ROS domain and simulated-time mode. Retention is
bounded by seven days, 100,000 records and the configured storage quota. Pins
preserve admitted evidence until their bounded expiry; quota pressure cannot
silently evict pinned evidence. Expired or corrupt evidence cannot verify a goal.

## Independent evaluation

Use `ros2 bag record --topics` for permitted camera input and read-only odometry
and joint feedback. Replay only on an **isolated ROS domain**, using
`ros2 bag play --clock` and `scripts/object-perception.sh use_sim_time:=true`.
Do not record command topics or replay a bag into the live robot graph.
Simulated-time records cannot satisfy real-robot goals.

Prepare a private manifest; images stay outside Git:

```json
[
  {"scene_id":"view-001","scene_group":"arrangement-session-001",
   "split":"development","image":"frames/mug.jpg",
   "objects":[{"label":"cup","bbox":[42,89,185,144],"blue":false},
              {"label":"bowl","bbox":[300,120,90,60]}]},
  {"scene_id":"view-002","scene_group":"arrangement-session-002",
   "split":"heldout","image":"frames/negative.jpg","objects":[]}
]
```

Labels are the detector's native labels. The manifest's vocabulary is every
label it uses, so label every visible instance of every vocabulary class in
every scene: absence is scored as a true negative. An open-vocabulary
recognizer is queried for exactly that vocabulary (at most 16 canonical
lower-case labels), and the report records the `query` it answered; the
deployment's default query plays no part in evaluation. Predictions of classes
outside the vocabulary are reported as `unscored_predictions`, not false
positives. `blue` is optional per object. Keep adjacent frames, crops and alternate cameras from
the same arrangement/session in the same scene group and split. The loader
validates both splits, rejects group leakage, repeated bytes and identical
decoded pixels, and checks that images did not change after preflight. Group
names cannot themselves establish physical independence; review provenance.

```bash
source scripts/setup.bash
scripts/evaluate-object-recognition.py /path/to/scenes.json \
  --model-name rtdetr_v2_r18 --output /path/to/report.json
```

`--split development`, `--profile NAME`, `--profile-json` and `--blue-fraction`
support operating-point selection before held-out evaluation. `--camera NAME`
names the tracked camera that captured the corpus: its input-quality limits
flag the frames and the report carries the camera for per-camera threshold
calibration; without it frames are measured but not flagged. The calibration study script automates the selection protocol. Freeze the selected values before opening
the held-out results. Reusing a held-out set to tune a model invalidates it.
Non-OpenCV models automatically run in the installed perception environment.
Scenes may carry `conditions` tags; the report counts them and lists the hard
conditions (`dark`, `overhead`, `occlusion`, `transparent`, `reflective`, `blur`,
`similar_instances`) the corpus does not cover yet. These are accuracy results
on real models; the unit tests use controlled backend outputs and prove only
that every label, profile and concept crosses the system intact.

Schema 3 reports, per vocabulary label, **class detection** and **false
unique-target successes**; for labels with `blue` annotations it adds
**blue-attribute errors on matched objects** and a **`blue <label>` goal**, with
per-image boxes, hashes, timings and scene-group confidence bounds. Missing the
cream mug counts as a cup false negative even though it is not a blue cup. A
single detected blue cup in a truly ambiguous scene counts as a false verified
outcome, not a successful unique-object request.

`screening_passed` requires at least 80 held-out groups and, per goal, 20
positive, 20 negative and 10 ambiguous groups, sufficient matched blue and
nonblue examples when blue is annotated, measured
precision ≥98%, recall ≥90%, zero observed false unique successes and p95
processing ≤1.5 s. `passed` additionally requires the lower 95% scene-group Wilson
bounds to meet the precision/recall targets for every class and blue-goal
metric. Correlated frames or objects do not add independent confidence trials.
Eighty scenes are an initial screen, not proof of 98% operational precision.
Development-only or insufficient datasets produce a report and exit nonzero.
[Threshold calibration](threshold-calibration.md) fits the search and
input-quality thresholds from these reports.

## Color, geometry and completion scope

`blue_fraction` is a fixed HSV measurement of the interior 20–80% of a detected
box, kept because Fiber's current cup/blue request requires it. It is an
attribute of the observation only; geometry does not use it. It is not calibrated probability and deliberately excludes much of a rim.
A cream mug with a blue rim is a cup positive, not automatically a blue-cup
positive. The API supports `color: null` for an unrestricted cup request only
when the frozen profile explicitly enables `allow_any_color`. The UI exposes
this distinction; omitted color retains the existing blue-cup request.

Metric mode requires a reviewed schema-1 calibration marked `validated` and
`depth_registered`, matching camera/frame, measured intrinsics, distortion,
raster correspondence and dimensions. Uncertainty limits remain 0.10 m camera,
0.20 m map and 0.02 s clock; depth/CameraInfo must match capture within 50 ms.
The collector retains each depth/CameraInfo stream by stamp over the configured
inference-age window, whatever the stream's rate, up to 1,024 messages; a
capture older than what is held abstains as out of sync. Depth must be actual registered 16-bit surface
depth within the calibration's measured `depth_range_m: [min, max]` (Astra:
0.55–3.0 m). A floor projection cannot substitute for the object's surface.

Geometry samples the interior 20–80% of the box for any object, independent of
color, and keeps a robust depth cluster; dispersed samples or insufficient
consensus remain image-only. Calibrations with `sampling: blue` are rejected. It estimates a visible surface, not object center or grasp readiness.
Front/wrist have no registered-depth binding and cannot silently return metric
positions. Map results additionally require capture-time TF and compatible
approved map identity/epoch. Never copy synthetic test calibration onto hardware.

Every observation also records `map_pose`, the capture-time camera pose with
the site, map, revision and localization session it was solved in, or
`map_pose_unavailable_reason`. [Spatial memory](spatial-memory.md) anchors and
reprojects it after SLAM revises the map.

## Release order and remaining physical gates

Build and deploy the compatible ROS producer first, install the selected model
runtime, then deploy Fiber's matching verifier and reviewed profile. The profile
must freeze `camera_sha256`, the full `model_sha256`, color permissions,
confirmation window and policy revision. Old records without stationary/binding
proof remain history and cannot complete a new goal.

The software and retained-mug regression do not replace independent held-out
qualification, measured geometry, the stationary physical canary matrix or
moving-search acceptance. Keep promotion disabled until the applicable stage
passes. Outcomes distinguish verified, ambiguous, unverifiable and not found
within inspected views; a detector miss never proves global absence. Existing
Nav2 safeguards, evidence authority, scoped approvals and deployment re-arm
behavior remain in force.

## Compound evidence preparation

`/robot/observations/prepare` (`PrepareObservationEvidence`) selects and reserves
the newest two distinct eligible captures in one serialized store operation.
The requested camera must be fresh and its tracked camera binding must match.
The capture must record an admitted recognizer and proposal revision, an
unflagged input-quality assessment, and an operating point that can answer the
requested label. A usable capture that reports zero detections still counts as
an observed view. Missing or stale requested cameras, insufficient eligible
captures, and unusable pairs create no reservation. An unrelated camera can be
offline while the requested camera prepares evidence.

The response has schema 2. It contains the native records, the owned pin receipt,
and each JPEG's `mime_type`, recomputed SHA-256 and actual byte count.
The robot verifies the stored bytes against their metadata before pinning.
Fiber accepts receipts from its configured robot authority and checks the goal,
evidence window, live pins and final freshness.
`/robot/observations/evidence` retrieves the original JPEG for explicit inspection
or reidentification.

The request contains `request_id` (goal prefix, at most 63 ASCII alphanumeric,
underscore or hyphen characters), `camera_id`, `camera_sha256`, `label`
(the normalized requested label), `recognizers` (up to 17 distinct
`[model_sha256, profile_revision]` pairs), `after` (capture Unix seconds) and
`max_age_sec` (positive, at most 5 seconds). Each pair's receipt appends the
SHA-256 of its sorted JSON ID array to the goal prefix. Retention and the
existing half-quota limit bound its lifetime and disk use.

Deploy schema 2 together with the matching Fiber release after closing the old
Find admissions. The Fiber integration migration removes the retired format
field from saved connector configurations. The tracked allow-list remains in
[the robot's Fiber integration configuration](../config/fiber_perception_integration.json).


## Evidence used for decisions

Preparation requires a camera binding, a recognizer operating point and an
explicit confirmation window. Only usable stationary captures with distinct
exposures can form a pair. The producer selects the pair and reports the exact
retained IDs and size. A regional Search binds its coordinates to the approved
map identity and epoch. Image detections, inspected space and qualified metric
positions remain distinct evidence.

Physical skill qualification queries each pinned before and after phase by the
original capture IDs and its frozen predicate. The collector checks physical
clock, camera, query provenance, quality, image region and optional metric
volume. Promotion re-reads the same receipts and recomputes the pass threshold.
A missing, expired or disputed receipt blocks promotion.
