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
  <a href="docs/PROTOCOL.md"><img src="brand/isaac.svg" alt="Isaac Sim 6.2 and 5.1"></a>
</p>

<p align="center">
  <strong>English</strong> &nbsp; <a href="README.zh-CN.md"><kbd> 简体中文 </kbd></a>
</p>

<p align="center">
  <strong>Embodive is an independent robot control framework for OpenAI Skydive.</strong><br>
  Skydive reads the scene. Embodive plans, executes and verifies each grasp in simulation.
</p>

<p align="center">
  <a href="#demos">Demos</a> &nbsp;·&nbsp;
  <a href="#timing">Timing</a> &nbsp;·&nbsp;
  <a href="#quickstart">Quickstart</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">Reproduction</a> &nbsp;·&nbsp;
  <a href="docs/RECOVERY.md">Grasp recovery</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="AgiBot G1 sorting blocks, shown from the side and above"></a>
  <br><sub>AgiBot G1-OmniPicker &nbsp; / &nbsp; Isaac Sim 6.2 &nbsp; / &nbsp; 240 Hz PhysX &nbsp; / &nbsp; <a href="media/g1_sort.mp4">2× overview</a> &nbsp; · &nbsp; <a href="media/g1_head.mp4">1× head &amp; wrist replay</a></sub>
</p>

## Demos

| [![G1 head, wrist and external views](media/g1_head.jpg)](media/g1_head.mp4) | [![Fixed and corrected placement](media/g1_offset.jpg)](media/g1_offset.mp4) | [![X5 head image and gripper feedback](media/x5_pickup.jpg)](media/x5_pickup.mp4) |
| :--- | :--- | :--- |
| [**G1 · Four picks**](media/g1_head.mp4) · 57 s<br>Follow the active wrist and both grippers at 1× simulation speed. | [**G1 · A 16 mm shift**](media/g1_offset.mp4) · 18 s<br>Both grasps lift yellow. One leaves it stacked on teal. | [**X5 · Power bank**](media/x5_pickup.mp4) · 14 s<br>Four head snapshots and 25 Hz arm feedback from a development trial. |

These G1 videos reconstruct recorded poses. The original decisions used an [external image](media/g1_input.jpg). See the separate [native RTX head-camera trial](experiments/head_camera/). [Compare two instructions](media/cloud_g1.mp4) · [Watch a missed grasp recover](evidence/recovery_eval1/retry1.mp4)

## How it works

Give Skydive one unnumbered image and a rule such as *put teal and yellow together, purple on the left and orange on the right*. Its entire reply for that scene was `13|2|4`.

| Stage | What happens |
| :--- | :--- |
| **Decide** | Skydive groups the blocks by their positions from left to right. Each group maps to a bin in the order **center, left, right**. |
| **Plan** | Embodive checks that every block appears once, maps positions to object IDs and solves for both arms in the calibrated scene. |
| **Act** | The local controller checks for contact on both fingers before carrying a block. The recovery controller can return home, read a new RGB frame and replan once. |
| **Verify** | The simulator scores lift, contact over the bin, stable placement after release and the return of both arms. |

[Agent interface](embodive/agent_api.py) · [Motion planning](experiments/g1/g1_bins.py) · [Grasp recovery](experiments/g1/g1_recover.py) · [Physical scoring](experiments/g1/g1_bins_sim.py)

The recorded Skydive sessions used [Freefall](https://github.com/colonelpanic8/freefall), an unofficial client. Embodive generated all joint commands locally. [Camera setup](docs/PROTOCOL.md#camera-path)

## Timing

**33.544 s median on the host** for a four-block G1 task, from launching the planner with a saved decision through simulator exit. Four repeats finished in 31.666–42.994 s. All 16 blocks landed correctly and both arms returned home each time.

| Clock | Measured interval | Result |
| :--- | :--- | :--- |
| Skydive · two original requests | First RGB write to first complete reply, including transport | **2.340 s** for A · **3.596 s** for B |
| Local execution · four fresh runs | Planning and IK, Kit startup, physics, scoring, replay export and exit | **33.544 s** median |
| Simulation · each run | 13,758 steps at **240 Hz**, drive targets sampled during motion | **57.325 s** simulated · **30 Hz** pose recording |

The two replies were collected before execution. We have no continuous camera-to-completion measurement. [Per-run timings, X5 and reproduction](docs/TIMING.md) · [Raw G1 repeats](evidence/g1_timed01/results.json)

## Quickstart

From the repository root, replay the recorded decisions with Python 3.11 or later. No account, GPU or simulator is required.

```sh
python -m pip install Pillow
python -m embodive replay
```

The first example maps `13|2|4` to the physical block IDs `24|3|1`. For the interactive sorting demo, run `python -m embodive serve --port 18775` and open [localhost:18775](http://127.0.0.1:18775/).

<details>
<summary><strong>Verify the archived runs</strong></summary>

Use a separate Python 3.13 environment for the pinned dependencies.

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
```

These checks read the archived records. To run new physics trials, follow the [Linux setup](docs/PROTOCOL.md#g1-physics). Simulator assets, model weights and credentials are excluded.

</details>

## Repository guide

[**Framework**](embodive/) · [**G1**](experiments/g1/) · [**RoboDojo**](experiments/x5/) · [**Skydive**](experiments/cloud/) · [**Tests**](tests/) · [**Tools**](tools/)

Start with the [agent interface](embodive/agent_api.py). See the [experiment map](experiments/README.md) for the scripts and recorded evidence, or the [contributing guide](docs/CONTRIBUTING.md) for project conventions. Run `python -m embodive --help` for all commands.

## Experiments

**Same image, different instructions.** Switch yellow’s partner from teal to purple and the first reply changes from `13|2|4` to `23|1|4`. In two fresh G1 simulations, all eight blocks reached their assigned bins. [Compare the runs](media/cloud_g1.mp4) · [First reply A](evidence/live_g1_color_a/summary.json) · [First reply B](evidence/live_g1_color_b/summary.json)

**What if the grasp is out of date?** On two new layouts, repeating the original motion completed **0/2** tasks. Replanning from a fresh view completed **1/2**. The right arm recovered the orange block and lifted it 121 mm. On the left, the planner rejected the new path. [Watch the recovery](evidence/recovery_eval1/retry1.mp4) · [Inspect both trials](docs/RECOVERY.md)

| Test | Outcome | Scope |
| :--- | :--- | :--- |
| [G1 native head RGB](experiments/head_camera/) | **2/2** first replies correct · **8/8** placed | One [RTX frame](evidence/g1_head01/run03/head.png), two instructions, separate physics resets. |
| [G1 position correction](evidence/offset_eval01/results.json) | **2/8 → 8/8** complete | Fixed grasps vs. single-frame correction. Both picked 32/32 blocks. The difference was final placement. |
| [RoboDojo General Pickup](evidence/x5_reference01/results.json) | **4/6** lifted | ARX X5, head camera and a local detector on CPU. |
| [X5 with concurrent GPU inference](evidence/validation_a/results.json) | **0/3** lifted | Three different layouts. The separate [development retest](evidence/revision_a/results.json) passed 1/2. |

The G1 experiments use a custom table with four colored blocks. The X5 benchmark uses a different robot and task. The [RoboDojo archive audit](docs/MATCHING.md) explains why the published X5 scores cannot be paired with Skydive-RUA.

[Full protocol](docs/PROTOCOL.md) · [Experiment log in Chinese](docs/EXPERIMENTS.zh-CN.md) · [Recorded data](evidence/)
