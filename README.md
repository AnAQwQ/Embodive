<p align="center">
  <img src="brand/banner.png" width="100%" alt="Embodive — From language to dual-arm manipulation. Concept illustration of a robot sorting blocks.">
</p>

<p align="center">
  <strong>OpenAI Skydive groups blocks by instruction. Embodive sorts them in Isaac Sim.</strong><br>
  An independent framework for visual reasoning and dual-arm manipulation with the AgiBot G1.
</p>

<p align="center">
  <a href="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml"><img src="https://github.com/AnAQwQ/Embodive/actions/workflows/verify.yml/badge.svg?branch=main" alt="Repository checks"></a>
  <a href="docs/PROTOCOL.md"><img src="brand/isaac.svg" alt="Isaac Sim 6.2 and 5.1"></a>
  <a href="#quickstart"><img src="brand/python.svg" alt="Python 3.11+"></a>
  &nbsp; <strong>English</strong> · <a href="README.zh-CN.md">简体中文</a>
</p>

<p align="center">
  <a href="#same-scene-different-instructions">Overview</a> &nbsp;·&nbsp;
  <a href="#method">Method</a> &nbsp;·&nbsp;
  <a href="#demos">Demos</a> &nbsp;·&nbsp;
  <a href="#experiments">Experiments</a> &nbsp;·&nbsp;
  <a href="#quickstart">Quickstart</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">Reproduction</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="AgiBot G1 sorting four blocks into three bins, seen from the side and above"></a>
  <br><sub>G1-OmniPicker &nbsp; · &nbsp; Isaac Sim 6.2 &nbsp; · &nbsp; 240 Hz PhysX &nbsp; · &nbsp; <a href="media/g1_sort.mp4">2×&nbsp;overview</a> &nbsp; · &nbsp; <a href="media/g1_head.mp4">1× head and wrist replay</a></sub>
</p>

<table>
  <tr>
    <td width="300" align="center" valign="top"><img src="brand/icons/vision.svg" width="42" alt=""><br><strong>Visual reasoning</strong><br>One frame, two sorting rules</td>
    <td width="300" align="center" valign="top"><img src="brand/icons/manipulation.svg" width="42" alt=""><br><strong>Dual-arm control</strong><br>Plan and check contact</td>
    <td width="300" align="center" valign="top"><img src="brand/icons/recovery.svg" width="42" alt=""><br><strong>Grasp recovery</strong><br>Replan after a miss</td>
  </tr>
</table>

## Same scene, different instructions

**Which block goes with yellow?** We sent Skydive the same [unnumbered image](media/g1_input.jpg) twice. Rule A paired yellow with teal. Rule B paired it with purple. In each run, orange went right and the remaining block went left.

[![One external RGB image and two final views. The center bin holds teal and yellow in A, purple and yellow in B.](media/figures/instruction-comparison.png)](media/cloud_g1.mp4)

**Figure 1.** Skydive changed its first reply from `13|2|4` to `23|1|4`. Embodive ran each assignment in a fresh simulation. **All four blocks landed correctly in each run**, and both arms returned home.

[Watch both runs at 3×](media/cloud_g1.mp4) · [Reply A](evidence/live_g1_color_a/summary.json) · [Outcome A](evidence/exec_g1_color_a/summary.json) · [Reply B](evidence/live_g1_color_b/summary.json) · [Outcome B](evidence/exec_g1_color_b/summary.json)

## Method

![Observation, one Skydive request, local dual-arm planning and physics verification. An optional retry uses a fresh local view.](media/figures/system-overview.svg)

**Figure 2.** Skydive returns a grouping. Embodive generates every joint command locally.

1. **Read the reply.** Number the blocks from left to right. The three groups correspond to **center, left and right**. In `13|2|4`, blocks 1 and 3 share the center bin.
2. **Plan the grasps.** Check that every block appears exactly once. Map visual positions to object IDs (`24|3|1` for A), then solve for both arms using the calibrated scene.
3. **Execute and score.** Check both fingers for contact before moving the block to its bin. The simulator scores lift, contact above the bin, stable placement and the return of both arms.

[Agent interface](embodive/agent_api.py) · [Motion planner](experiments/g1/g1_bins.py) · [Recovery controller](experiments/g1/g1_recover.py) · [Physics checks](experiments/g1/g1_bins_sim.py)

## Demos

<table>
  <tr>
    <td width="33.33%" valign="top">
      <a href="media/g1_head.mp4"><img src="media/figures/g1_head.jpg" width="100%" alt="G1 carrying the purple block"><br><strong>G1 · Four picks</strong></a><br>
      Follow the active wrist at 1× speed.
    </td>
    <td width="33.33%" valign="top">
      <a href="media/g1_offset.mp4"><img src="media/figures/g1_offset.jpg" width="100%" alt="The yellow block stacked on teal versus resting on the bin floor"><br><strong>G1 · A 16 mm shift</strong></a><br>
      Watch where the yellow block lands.
    </td>
    <td width="33.33%" valign="top">
      <a href="media/x5_pickup.mp4"><img src="media/figures/x5_pickup.jpg" width="100%" alt="X5 tabletop with a power bank"><br><strong>X5 · Power bank</strong></a><br>
      Four snapshots and 25 Hz arm feedback.
    </td>
  </tr>
</table>

The G1 videos reconstruct recorded poses. The decisions in Figure 1 used an external view. The X5 clip shows a separate development trial.

## Experiments

### Both plans lifted every block. Where did they land?

In [scene 00](media/g1_offset.mp4), the fixed grasp left yellow stacked on teal. With a single RGB correction, yellow rested on the bin floor. Only the second placement passed.

![Fixed grasps completed scenes 01 and 04. Single-frame correction completed all eight. Both methods lifted all 32 blocks.](media/figures/grasp-correction.svg)

**Figure 3.** In eight paired layouts, both methods lifted **32/32 blocks**. Correcting the grasp position raised the number of complete tasks from **2/8 to 8/8**. [Per-scene records](evidence/offset_eval01/results.json)

### Can a fresh view rescue a missed grasp?

![After a miss the arm returns home. A fresh view leads to a successful right-arm retry and a rejected left-arm path.](media/figures/recovery.svg)

**Figure 4.** Repeating the original motion completed **0/2 tasks**. One local replan completed **1/2** without another cloud request. The right arm lifted orange **121 mm**. On the left, no tested path met the joint constraints.

[Right arm · recovery](evidence/recovery_eval1/retry1.mp4) · [Left arm · rejected path](evidence/recovery_eval1/retry0.mp4) · [Paired trials](docs/RECOVERY.md)

### Native G1 head camera

In a separate test, Skydive received the same [native RTX frame](evidence/g1_head01/run03/head.png) with two rules. **Both first replies were correct**. Across two fresh physics scenes, **8/8 blocks** landed correctly. [Camera setup and evidence](experiments/head_camera/)

<details>
<summary><strong>Timing · Skydive replies, local execution and simulation time</strong></summary>

| Clock | What it measures | Result |
| :--- | :--- | :--- |
| Skydive · Figure 1 | First RGB write to complete reply, including transport | A **2.340 s** · B **3.596 s** |
| Local host · four repeats | Saved decision through planning, simulation, scoring, replay export and exit | Median **33.544 s** · range 31.666–42.994 s |
| Simulation · each repeat | 13,758 steps at 240 Hz, with poses logged at 30 Hz | **57.325 s** |

All 16 placements passed and both arms returned home each time. We collected the two replies before execution. These clocks do not measure continuous camera-to-completion latency.

[Timing protocol](docs/TIMING.md) · [Four saved runs](evidence/g1_timed01/results.json)

</details>

<details>
<summary><strong>ARX X5 · RoboDojo General Pickup</strong></summary>

X5 uses a different robot and a lift threshold. These trials do not measure G1 sorting performance.

| Configuration | Lifts passed | Conditions |
| :--- | ---: | :--- |
| [Local CPU detector](evidence/x5_reference01/results.json) | **4/6** | Head camera, six trials |
| [Concurrent GPU inference](evidence/validation_a/results.json) | **0/3** | Three different layouts |

A separate [development retest](evidence/revision_a/results.json) passed 1/2. The [protocol audit](docs/MATCHING.md) explains why these results cannot be paired with the published Skydive-RUA scores.

</details>

## Embodive control plane

The visual model proposes intent. Embodive keeps the remote-control authority local. `ObservationAuthority` checks freshness, target quality and view validity before a provider request. `LeaseAuthority` repeats the checks after a response, then issues only a short semantic lease. The G1 adapter resolves state-bound camera kinematics, solves local IK and bounds an interruptible joint chunk. A provider never returns joints, torques or simulator truth.

The current R32 record contains **96 test cases in the archived server mirror**. It includes request-bound RGB-D media, an isolated stdlib pixel provider, replay and truth-injection rejection, dynamic calibration seams, a history-free current-frame backend, and a target-quality gate. The current checkout passes **240/240 local tests**. The older server mirror's system Python lacked SciPy and OpenCV, so I created an isolated `.verifyenv` with the locked verification dependencies and reran its complete suite at **118/118**. That receipt is kept separate from the current checkout. An official wrist capture after a scripted approach still failed to show a task target, and the official head camera produced invalid depth. Those are retained as negative sensor evidence. The ten-hypothesis G1 plan gate therefore held before producing any joint chunk.

The latest Isaac check made the head-camera boundary reproducible. Two independent clean cold starts reached the official G1 render product, but their RGB buffers were near-uniform and both returned an all-invalid depth stream. Embodive stopped at the local sensor gate with **0 provider calls** and **0 robot commands**. See the [R32-I3 machine-readable pair](results/r32_head_camera_repro.json). This is a renderer and safety-boundary result, not a task-success or Skydive performance claim.

We then kept the investigation vertical on the official `Top_Camera`. It produced contentful RGB and finite depth, but the official calibration helper found a `pinhole` versus `fisheyePolynomial` metadata mismatch and stopped before IK. The [R32-I4 receipt](results/r32_top_camera_calibration_diag.json) records this as the next engineering gate.

That gate is now closed at the sensor layer. An explicit local bridge preserved the fisheye model, checked the same-render pose, and created a valid `SensorFrame` from the official Top_Camera. The [R32-I5 receipt](results/r32_top_camera_bridge.json) records **0 provider calls** and **0 robot commands**. The frame still lacks a verified task target, so IK remains blocked.

The same path was then checked at `1280×800`. The [R32-I6 receipt](results/r32_top_camera_native_resolution.json) shows that higher resolution does not reveal a verified target. This keeps the next change focused on task-scene/observation alignment rather than adding more camera cases.

### Latest framework artifact

[![R32 observation gate demo](media/figures/r32_gate_demo.jpg)](media/r32_gate_demo.mp4)

[Watch the 12-second R32 safety-boundary demo](media/r32_gate_demo.mp4) · [machine-readable summary](results/r32_gate_demo.json) · [progress snapshot](results/r32_progress_snapshot.json)

This clip uses the official Isaac RGB-D frame from the approach capture. The local
candidate was only **14 pixels** at confidence **0.62**, so the observation gate
held it before provider dispatch. The trace records **0 provider calls, 0 joint
chunks and 0 physical robot commands**. It is a framework safety demonstration,
not a Skydive performance or task-success result.

As a separate physics regression, the official G1 fixture completed **5/5
open-loop GPU runs** across the nominal object, two width/mass settings, a
2 mm offset, a −3 mm offset and one repeat. Minimum held lift ranged from
**142.501 to 142.827 mm**. [Regression data](results/r32_physics_sweep_summary.json)

This regression checks the simulator and scripted grasp envelope. It does not
measure visual policy, Skydive, cloud latency or a physical robot.

The latest camera boundary is separated into two receipts. The [current-input
mailbox audit](evidence/r32_current_input_backend_audit/result.json) discards a
late answer from an older frame and holds an unconfirmed target. The [fisheye
projection audit](evidence/r32_fisheye_projection_audit/result.json) verifies
the official polynomial layer against the installed NVIDIA forward helper, but
keeps task geometry on HOLD because continuous-pixel and legacy lens metadata
residuals are unresolved. Neither receipt is a Skydive quality result.

The corrected same-scene [unit-bound manifest](evidence/r32_unitfix_manifest.json)
binds the official Top_Camera render, raw float32 depth, the recorded
`meters_per_scene_unit=1.0`, source hashes and zero provider or robot commands.
That receipt is specific to this same-render unit record and does not establish a
general Isaac AOV conversion rule. Its diagnostic ray probe remains on HOLD with
a 52.2 mm scorer-only base-point discrepancy.

The archived server mirror's isolated dependency [verification receipt](evidence/server_full_suite_verify_2026-12-20.json)
records **118/118** unit tests on xy. It is separate from the current checkout's
240/240 local suite.

A fixed four-marker [same-frame pilot](evidence/r32_quad_calibration_v2/manifest.json)
now screens the residual shape at 640 x 480. Four anonymous red components were
matched offline to scorer-only marker positions, with 5.36 px RMS pixel residual
and 28.9 mm RMS base residual. One extra red component was rejected by a frozen
12 px assignment gate. This is a same-render diagnostic using the installed
NVIDIA helper, not independent calibration, task geometry verification or a
Skydive result. Geometry remains `HOLD`.

See the [operator architecture](docs/OPERATOR_ARCHITECTURE.md), [framework architecture](docs/ARCHITECTURE.md), [R32 research note](research/R32.md) and [experiment registry](experiments/README.md).

## Quickstart

Replay the recorded decisions from the repository root with Python 3.11+. No account, GPU or simulator is required.

```sh
python -m pip install Pillow
python -m embodive replay
```

Look for `g1_color_a` → `24|3|1` and `g1_color_b` → `34|2|1` under `recorded_handoffs`. To try sorting by hand, run `python -m embodive serve --port 18775` and open [the local demo](http://127.0.0.1:18775/).

<details>
<summary><strong>Verify the archive or run new physics trials</strong></summary>

For the archived records, use a separate Python 3.13 environment with the [pinned dependencies](requirements-verify.txt).

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
```

These commands check saved records. For new physics runs, follow the [Linux simulator setup](docs/PROTOCOL.md#g1-physics). Licensed simulator assets, model weights and credentials are excluded.

</details>

## Limitations

All trials ran in simulation. The G1 task uses four blocks on a calibrated table. The two rules share one layout and reuse known motion patterns, so they cannot establish performance on unfamiliar scenes. No physical robot received commands.

## Repository guide

[**Framework**](embodive/) · [**G1**](experiments/g1/) · [**RoboDojo**](experiments/x5/) · [**Skydive**](experiments/cloud/) · [**Tests**](tests/) · [**Tools**](tools/)

[Experiment map](experiments/README.md) · [Recorded data](evidence/) · [Experiment log in Chinese](docs/EXPERIMENTS.zh-CN.md) · [Contributing](docs/CONTRIBUTING.md) · `python -m embodive --help`

### Acknowledgements

The archived Skydive sessions used [Freefall](https://github.com/colonelpanic8/freefall), an unofficial client. See the [integration notes](docs/PROTOCOL.md#model-and-action-boundaries) for details. The [cover illustration](brand/social-preview.png) is AI-generated concept art.
