<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="brand/Embodive-dark.svg">
    <img src="brand/Embodive-bod.svg" alt="Embodive" width="400">
  </picture>
</h1>

<p align="center">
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
  <a href="media/cloud_g1.mp4">Watch the demo</a> &nbsp;·&nbsp;
  <a href="#quickstart">Quickstart</a> &nbsp;·&nbsp;
  <a href="docs/PROTOCOL.md">Reproduction</a> &nbsp;·&nbsp;
  <a href="docs/RECOVERY.md">Grasp recovery</a>
</p>

<p align="center">
  <a href="media/g1_sort.mp4"><img src="media/g1-preview.gif" width="100%" alt="AgiBot G1 sorting blocks, shown from the side and above"></a>
  <br><sub>AgiBot G1-OmniPicker &nbsp; / &nbsp; Isaac Sim 6.2 &nbsp; / &nbsp; 240 Hz PhysX &nbsp; / &nbsp; 2× simulation replay</sub>
</p>

## How it works

Give Skydive one unnumbered image and a rule such as *put teal and yellow together, purple on the left and orange on the right*. Its entire reply for that scene was `13|2|4`.

| Stage | What happens |
| :--- | :--- |
| **Decide** | Skydive groups the blocks by their positions from left to right. Each group maps to a bin in the order **center, left, right**. |
| **Plan** | Embodive checks that every block appears once, maps positions to object IDs and solves for both arms in the calibrated scene. |
| **Act** | The local controller checks for contact on both fingers before carrying a block. The recovery controller can return home, read a new RGB frame and replan once. |
| **Verify** | The simulator scores lift, contact over the bin, stable placement after release and the return of both arms. |

[Agent interface](agent_api.py) · [Motion planning](g1_bins.py) · [Grasp recovery](g1_recover.py) · [Physical scoring](g1_bins_sim.py)

The recorded Skydive sessions used [Freefall](https://github.com/colonelpanic8/freefall), an unofficial client. The robot runs in simulation. Both sorting requests used the [same external view](media/g1_input.jpg), rendered from the first recorded simulator state. The controller generates joint commands locally. [Camera and timing details](docs/PROTOCOL.md#camera-path)

## Quickstart

From the repository root, replay the recorded decisions with Python 3.11 or later. No account, GPU or simulator is required.

```sh
python -m pip install Pillow
python -B agent_api.py
```

The first example maps `13|2|4` to the physical block IDs `24|3|1`. For the interactive sorting demo, run `python -B server.py --port 18775` and open [localhost:18775](http://127.0.0.1:18775/).

<details>
<summary><strong>Verify the archived runs</strong></summary>

Use a separate Python 3.13 environment for the pinned dependencies.

```sh
python -m pip install -r requirements-verify.txt
python -B -m unittest discover -q
python -B verify.py
python -B verify_recovery.py
```

These checks read the archived records. To run new physics trials, follow the [Linux setup](docs/PROTOCOL.md#g1-physics). Simulator assets, model weights and credentials are excluded.

</details>

## Experiments

**Same image, different instructions.** Switch yellow’s partner from teal to purple and the first reply changes from `13|2|4` to `23|1|4`. In two fresh G1 simulations, all eight blocks reached their assigned bins. [Compare the runs](media/cloud_g1.mp4) · [First reply A](evidence/live_g1_color_a/summary.json) · [First reply B](evidence/live_g1_color_b/summary.json)

**What if the grasp is out of date?** On two new layouts, repeating the original motion completed **0/2** tasks. Replanning from a fresh view completed **1/2**. The right arm recovered the orange block and lifted it 121 mm. On the left, the planner rejected the new path. [Watch the recovery](evidence/recovery_eval1/retry1.mp4) · [Inspect both trials](docs/RECOVERY.md)

| Test | Outcome | Scope |
| :--- | :--- | :--- |
| [G1 position correction](evidence/offset_eval01/results.json) | **2/8 → 8/8** complete | Fixed grasps vs. single-frame correction. Both picked 32/32 blocks. The difference was final placement. |
| [RoboDojo General Pickup](evidence/x5_reference01/results.json) | **4/6** lifted | ARX X5, head camera and a local detector on CPU. |
| [X5 with concurrent GPU inference](evidence/validation_a/results.json) | **0/3** lifted | Three different layouts. The separate [development retest](evidence/revision_a/results.json) passed 1/2. |

The G1 experiments use a custom table with four colored blocks. The X5 benchmark uses a different robot and task. Only the two sorting instructions above involved new Skydive decisions for G1.

[Full protocol](docs/PROTOCOL.md) · [Experiment log in Chinese](docs/EXPERIMENTS.zh-CN.md) · [Recorded data](evidence/)
