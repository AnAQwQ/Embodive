# Embodive operator architecture

Embodive treats a robot-facing model as an operator of a local control surface. The remote model proposes intent. The local runtime owns identity, freshness, safety, timing, execution, and recovery.

## Purpose

The framework is designed for a high-bandwidth human-like remote control loop. It should accept rich observations and prior knowledge while keeping the actuation path bounded and auditable. A Skydive-compatible backend is one replaceable suggestion source, not the authority over the robot.

## Data path

1. Observation gateway receives timestamped RGB-D, proprioception, gripper, calibration and health data.
2. Snapshot builder creates a complete or explicitly partial snapshot. Each snapshot has an epoch, sequence, capture time and digest.
3. Anonymous tracker maintains track identities within the local session. It emits an identity hypothesis set when correspondence is uncertain.
4. Intent adapter sends a bounded observation packet to a cloud or local model. The response is an untrusted skill proposal with typed arguments, expiry and preconditions.
5. Local authority checks epoch, snapshot digest, calibration, target hypotheses, geometry, force and time limits. Ambiguity produces HOLD.
6. Action chunk executor runs short interruptible chunks. Local servo, collision, force and stop guards remain active.
7. Verifier scores the observed result. Failures enter an append-only ledger and can change only the explicitly supported local recovery decision.

## State and permissions

Cold start is RESET, NO_SNAPSHOT, SNAPSHOT_PENDING, TRACK_WARMUP, READY, PROPOSED, PERMITTED, EXECUTING and VERIFY. Any stale observation, epoch change, sensor fault, conflicting identity or failed precondition revokes the permit and returns to recovery.

A permit binds the session epoch, observation sequence, observation digest, calibration reference, target track or hypothesis digest, action expiry and local safety facts. A model cannot create a permit by returning a string or a trajectory.

## Failure learning boundary

Failures are evidence, not automatic online self-modification. The ledger records stage, action digest, evidence digest, known facts and outcome. Promotion into a reusable prior is an offline operation that needs frozen data, independent layouts and a regression check. This prevents one collision or one bad association from changing future robot behavior silently.

## Evaluation gates

Use a frozen development set and an independent holdout. Compare a local baseline, a richer observation interface, identity gating, and recovery. Report full-task success, unsafe actions, safe stops, paired rescue and harm, p50/p95/p99 latency, frame age, drops, queue tail, compute and call cost. Do not report recognition accuracy as task success.

## Backends

The backend contract is an adapter boundary. A backend may be Skydive, another hosted model, a local VLA, or a deterministic replay. The local protocol must handle capability negotiation, bounded in-flight requests, latest-wins observation queues, cancellation, deadlines, duplicate responses and epoch revocation. The repository does not claim an official public Skydive API.

## Current implementation

The minimal local types are in embodive/operator.py. They provide auditable packets, complete baseline snapshots, hypothesis-aware belief state, typed action chunks and an append-only failure ledger. They are deliberately independent of network credentials and robot hardware.

## R32 semantic lease and local replanning

The R32 contract separates cloud semantics from local motion. A provider response
is bound to its request nonce and frame. The local runtime turns it into a
semantic lease that remains valid only within the same scene epoch and camera
calibration, with a monotonic observation sequence and unchanged target
hypothesis. Each fresh RGB-D frame then produces a new bounded local plan.

The provider view contains task text, anonymous track IDs, estimated geometry,
confidence, visibility and frame metadata. It excludes simulator poses,
contacts, internal object IDs and scoring truth. `HOLD` is the default when a
frame is stale, a target is lost, calibration changes, or a lease expires.

The official Genie Sim render path is the intended source for R32-B. Its RGB,
depth and calibration must come from one render bundle before the observation
adapter emits a `SensorFrame`. The current server evidence is a contract audit,
so it does not claim a visual closed-loop success rate yet.

## Backend mailbox and trace

`embodive/backend_mailbox.py` is the provider-neutral asynchronous boundary.
Each scene epoch permits one active request and one latest pending request. A
new observation supersedes the pending request and asks the active backend to
cancel on a best-effort basis. Until cancellation or a terminal answer is
observed, the active slot remains occupied, so a slow backend cannot create
hidden concurrency. A response is accepted only for the locally bound
`call_id`, request id and deadline. Old, duplicate, malformed or cross-epoch
responses are recorded and discarded.

Before dispatch, `ObservationAuthority` checks frame freshness, target presence
and target quality. A weak candidate never becomes a cloud request. After a
response, `LeaseAuthority` repeats the target and hypothesis checks before it
creates a short semantic lease. This double gate keeps a fast provider from
turning a stale or robot-part detection into motion authority.

The provider returns a registered skill, an opaque local track and typed
preconditions. It cannot provide joints, torques, raw scripts, permits,
calibration, epoch, truth or scoring fields. `MemoryTrace` records immutable
monotonic-clock events without storing the provider view or credentials. The
same trace schema is intended for a replay backend, a hosted backend and a
local model, which makes queue wait, provider latency, frame age, cancellation
and handoff auditable before any physical execution claim. The
`derive_trace_metrics` helper leaves missing dispatch or terminal times as
`None`, so an unanswered provider call cannot be reported as a zero-latency
success.


## Camera and kinematics gate

Camera choice is task-owned. A wrist RGB-D packet can be a valid render while
still failing to contain the target. The local detector must report visibility
and confidence, and `HOLD` is required when it selects a robot part or when the
target is outside the useful view. A wrist target also needs a joint-state-
dependent camera-to-base transform. Static calibration proves the sensor
contract only. Before a G1 joint chunk is executable, the local runtime must
resolve a fresh calibration for the current seven-joint state, solve IK, check
residual and collision constraints, and bound the chunk. The provider never
receives simulator poses or the resulting joint command.
