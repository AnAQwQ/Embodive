<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="brand/Embodive-dark.svg">
    <img src="brand/Embodive-bod.svg" alt="Embodive" width="400">
  </picture>
</h1>

<p align="center">
  <a href="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml"><img src="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml/badge.svg?branch=main" alt="Repository checks"></a>
  <a href="docs/PROTOCOL.md#g1-physics"><img src="brand/linux.svg" alt="Linux · Simulation"></a>
  <a href="docs/PROTOCOL.md#portable-evidence"><img src="brand/windows.svg" alt="Windows · Replay"></a>
  <a href="requirements-verify.txt"><img src="brand/python.svg" alt="Python 3.11+"></a>
  <a href="docs/PROTOCOL.md"><img src="brand/isaac.svg" alt="Isaac Sim 6.2"></a>
</p>

<p align="center">
  <strong>A local control framework for Skydive-compatible robot operators.</strong><br>
  A fast model proposes intent. Embodive keeps identity, timing, geometry, actuation and recovery local.
</p>

<p align="center">
  <a href="#demos">Demos</a> ·
  <a href="#how-it-works">Architecture</a> ·
  <a href="#results-and-scope">Results</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="README.zh-CN.md">简体中文</a>
</p>

## Framework overview

Embodive is the robot-side stage between a visual agent and a physical controller.
Skydive, a hosted VLA, a local model or a replay backend can act as the
replaceable semantic provider. The provider may select a registered skill and
an anonymous local target. It cannot write joints, torques, permits, calibration,
epochs, simulator truth or emergency-stop policy.

```text
RGB-D + proprioception ──► local perception and identity history
                                  │
Task text ──► Skydive or another backend ──► bounded semantic proposal
                                  │                    (no actuation authority)
                                  └──► local lease, geometry guards and deadlines
                                                       │
                                           short interruptible action chunk
                                                       │
                                     contact, placement and recovery audit
```

The current backend boundary is implemented in
[`embodive/backend_mailbox.py`](embodive/backend_mailbox.py). Each scene epoch
allows one active request and one latest pending request. Old, duplicate,
expired or cross-epoch answers are recorded and discarded. The local planner
can replan from each fresh observation while preserving the same target
hypothesis. `ReplayBackend` provides deterministic delay, drop, duplicate and
cancellation faults without contacting a hosted service.

This repository does not claim an official public Skydive API. Archived
Skydive-compatible recordings use the non-official Freefall client, while all
robot commands remain local. No credentials, model weights or licensed Isaac
assets are included.

## Demos

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="AgiBot G1 sorting four objects in Isaac Sim"></a>
  <br><sub>AgiBot G1-OmniPicker · Isaac Sim 6.2 · PhysX 240 Hz · <a href="media/g1_sort.mp4">full scene</a> · <a href="media/g1_head.mp4">head and wrist views</a></sub>
</p>

| G1 sorting | Offset comparison | X5 tabletop task |
| :--- | :--- | :--- |
| [![G1 head, wrist and scene views](media/g1_head.jpg)](media/g1_head.mp4) | [![Fixed and corrected grasp placement](media/g1_offset.jpg)](media/g1_offset.mp4) | [![X5 head camera and gripper feedback](media/x5_pickup.jpg)](media/x5_pickup.mp4) |
| [Four-object bin sorting](media/g1_head.mp4) · 57 s | [16 mm grasp offset](media/g1_offset.mp4) · 18 s | [Power-bank pickup](media/x5_pickup.mp4) · 14 s |

The archived G1 clips reconstruct recorded simulator poses. They are historical
media and do not establish an online Skydive API or hardware-transfer result.

## How it works

For a four-object sorting instruction, a semantic provider returns a compact
partition such as `13|2|4`. Embodive then performs the safety-critical work.

| Stage | Local responsibility |
| :--- | :--- |
| Interpretation | The provider names a registered skill and anonymous target tracks. |
| Identity | The tracker maintains opaque IDs and rejects ambiguous associations. |
| Authorization | A local lease binds epoch, calibration, target hypothesis, confidence and expiry. |
| Planning | A fresh RGB-D frame produces a bounded local plan. |
| Execution | The controller enforces limits, contact guards, interruption and HOLD. |
| Verification | The simulator or robot-side auditor scores lift, placement, contact and recovery. |

See the [operator architecture](docs/OPERATOR_ARCHITECTURE.md),
[framework architecture](docs/ARCHITECTURE.md) and
[experiment registry](experiments/README.md).

## Results and scope

The control plane now has two local gates. `ObservationAuthority` blocks weak or stale candidates before a provider request, and `LeaseAuthority` repeats the checks before a short semantic lease. IK and action limits remain a separate third boundary.

The R32 contract and mailbox audits are CPU protocol evidence. The current
server record contains 87 tests, ten official layout digests split 6/4 by layout
hash, zero provider truth leaks in the contract audit and 10/10 stale and wrong-
epoch HOLD decisions. The local mailbox audit passes 102 offered frames while
keeping one active and one latest pending request, rejecting late and duplicate
answers and producing a monotonic trace with separate queue and provider timing.
The semantic-loop audit then produced four fresh-frame local replans and held
on stale, wrong-epoch and late-old responses.

An official G1-OmniPicker Isaac Sim 6.2 GPU smoke also passed the existing
scripted grasp check with `max_lift_mm=143.833`,
`minimum_held_lift_mm=142.710` and `elapsed_s=46.237`. That run is open-loop,
uses no Skydive call and sends no physical robot command.

The corrected official wrist-camera capture reaches the provider allowlist and
the replay semantic bridge. The bridge produces two current-frame local plans
and HOLD decisions for stale or changed hypotheses while sending no robot
command. This is sensor-model evidence with a replay backend. It is not a
visual task success rate, Skydive measurement or hardware result.
Read [`research/R32.md`](research/R32.md) for the dated evidence boundary.
The isolated provider audit adds a stdlib-only process boundary. Its input
contains no simulator path or truth field, and a `sim_pose` injection is
rejected before local execution. The media-channel audit binds one RGB-D bundle
to request, audience and frame, then rejects expiry and replay. These audits
verify authority and transport contracts only, with `physical_robot_commands=0`.
The pixel-provider audit then consumed the same RGB-D bytes inside an
isolated stdlib worker, verified both byte digests, and returned a semantic
proposal that reached local replanning. It remains a sensor-model contract
result, with no Skydive call, task-success claim or physical robot command.
The local G1 IK adapter is now a guarded seam after the lease. It requires
calibration, current seven-joint state and task-owned approach context before
calling an injected solver, then bounds the resulting joint chunk. Its tests
show target perturbations change the chunk and missing calibration yields HOLD.
It also exposes a local state-bound calibration resolver so a wrist-camera
transform can be recomputed from the current seven-joint state before IK.
The official wrist-camera capture is still awaiting dynamic camera-to-base
kinematics, so this is an adapter contract result rather than an executable G1
policy.
A second official capture rendered after the scripted approach phase. Its RGB-D
packet was valid, but the wrist view still contained the robot body and gripper
without a usable task target. The detector selected a 14-pixel gripper patch,
so this is a negative target-perception finding and is deliberately excluded
from task success or IK claims.
The same gate is exercised in the isolated pixel-provider audit. The approach
packet is consumed and authenticated, but local execution ends in `HOLD` before
replanning because its measured component area is only 14 pixels; media replay and simulator-truth
injection remain rejected.
The target-quality gate now rejects weak image candidates before IK. On the
approach capture, all ten official solver hypotheses held at confidence `0.62`,
with no joint chunk or robot command.
A plan-only run with the official `UsdIKFKSolver` is now a hard gate. The
archived 11-pixel heuristic track returned `HOLD/target_component_too_small` for all ten
orientation hypotheses, so no joint chunk or robot command was accepted. The
paired task loop stays blocked until perception and wrist-camera kinematics are
fixed.

The camera smoke now probes both official depth annotators and records which finite metric stream was selected.

A fresh official head-camera attempt was also rejected at the sensor boundary: RGB was present, but the depth buffer was entirely invalid (`depth_finite_fraction=0.0`). The run is archived under `results/isaac/embodive_r32_head_capture_20261220_0815/` and made no provider or robot call.

## Timing

Archived four-object G1 runs took a median of 33.544 s from stored decision
launch through simulator exit. That timing includes Kit startup, planning,
physics, verification and export. It is not a current cloud latency guarantee.
The mailbox trace separates queue wait, provider time, frame age, cancellation
and local handoff so future online runs can report p50, p95 and p99 without
merging these phases.

## Quick start

Replay the archived decision path with Python 3.11 or newer. This does not
require a login, GPU, robot or Isaac Sim installation.

```sh
python -m pip install Pillow
python -m embodive replay
```

To run the archived verification suite, use an isolated environment.

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
```

The repository does not ship licensed simulation assets, model weights or
account credentials. See [the protocol](docs/PROTOCOL.md) for the official G1
asset path and the separate Linux simulation environment.

## Repository map

- [`embodive/`](embodive/) — local contracts, mailbox, authorization and control
- [`experiments/g1/`](experiments/g1/) — AgiBot G1 task adapters and scoring
- [`experiments/x5/`](experiments/x5/) — RoboDojo-style tabletop fixtures
- [`experiments/cloud/`](experiments/cloud/) — provider-facing archived adapters
- [`experiments/README.md`](experiments/README.md) — experiment registry
- [`tests/`](tests/) — protocol and evidence checks
- [`research/`](research/) — dated research notes and evidence boundaries

Start with [`embodive/backend_mailbox.py`](embodive/backend_mailbox.py) for the
replaceable-provider boundary and [`embodive/operator.py`](embodive/operator.py)
for the original operator contract.

## License

This repository currently has no explicit license file. Treat the code and
archived media as research material until a license is added by the project
owner.
