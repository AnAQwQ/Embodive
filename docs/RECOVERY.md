# Recovering a missed grasp

[Home](../README.md) · [简体中文](../README.zh-CN.md) · [Frozen protocol](../evidence/recovery_eval1/protocol.json) · [Results](../evidence/recovery_eval1/results.json)

**Can a fresh camera view rescue a stale grasp?** In two paired scenes, repeating the original trajectory moved 6 of 8 blocks. Replanning from a fresh RGB view moved 7 of 8. Both controllers had the same limit of two attempts per block.

| Scene | Blind retry | RGB retry | What happened |
| :--- | :--- | :--- | :--- |
| [Teal · left arm](../evidence/recovery_eval1/0_rgb_2.jpg) | [3/4](../evidence/recovery_eval1/0_repeat.json) | [3/4](../evidence/recovery_eval1/0_rgb.json) | The estimated center was within 0.348 mm. None of the tested trajectories met the IK constraints, so the controller declined a second motion. |
| [Orange · right arm](../evidence/recovery_eval1/1_rgb_1.jpg) | [3/4](../evidence/recovery_eval1/1_repeat.json) | [4/4](../evidence/recovery_eval1/1_rgb.json) | The estimate was within 0.298 mm. The arm lifted the block 121.0 mm and released it in its designated bin. |
| **All four sorted and both arms home** | **0/2** | **1/2** | Two layouts cannot establish a general success rate. |

[Watch the orange block recovery](../evidence/recovery_eval1/retry1.mp4) · [Watch the rejected teal retry](../evidence/recovery_eval1/retry0.mp4)

### What changed

The original G1 controller would return home and skip a missed block. The [new controller](../experiments/g1/g1_recover.py) checks whether both fingers contacted the selected block in at least half of the last 0.20 seconds of the grasp check. That signal comes from target-specific simulated contact reports. If the grasp fails, the hand opens and returns home. A retry requires a clear robot, a sufficiently open gripper and a home error of at most 15 mm.

Both arms operate in calibrated side bands. The controller reuses the earlier Skydive decision and the original color identities. There are no additional cloud calls. The scene starts with one block displaced from the old plan. The blocks are free bodies throughout execution. No object is moved by script after the physics scene starts.

- **Repeat** sends the same grasp commands once more.
- **RGB** renders a new external view from a copy of the current measured scene. A separate [locator](../experiments/g1/g1_relocate.py) gets the unnumbered image and target color ID. It estimates the center of an upright block on the calibrated top plane. A new pose must keep the original arm assignment and stay within 128 mm of the old grasp.
- **Planning** tries the original solver first. If fixed orientation fails, the [alternate planner](../experiments/g1/pitch_route.py) can adjust wrist pitch while carrying the block at its original height. In the successful case pitch changed from 78° to 84°. The simulator paused for 2.91 s of wall time for the new observation and plan, including 1.18 s for IK. The predicted trajectory is checked at 240 Hz. These checks do not certify collision-free motion on hardware.

The two conditions start from identical measured positions and issue identical first-attempt commands within each pair. The left target started at an offset of (−82, −9) mm, the right at (+94, +11) mm. The order was repeat then RGB on the left, reversed on the right. Timings include launch and shutdown.

| Wall time per episode | Repeat | RGB |
| :--- | ---: | ---: |
| Left | 42.21 s | 31.82 s |
| Right | 32.85 s | 38.90 s |

### Development failures

The development scene moved purple by (+95, +7) mm. In [the first run](../evidence/recovery_dev1/0_rgb.json), the fixed-orientation solver found no path. The [second run](../evidence/recovery_dev2/0_rgb.json) estimated the position within 0.491 mm and found a trajectory, but the retry did not lift the block. Both ended at 3/4. These two attempts are excluded from the paired results.

### Reproduce

Run `python -m tools.verify_recovery` from the repository root after installing the [verification dependencies](../requirements-verify.txt). It checks the saved records and reruns the image locator. Raw 240 Hz trajectories and USD recordings remain on the simulation host. The [first development commit](https://github.com/AnAQwQ/Embodive/commit/7fee20b) records the earlier implementation.

For a new run, prepare the [G1 fixture](PROTOCOL.md#g1-physics), the rendering dependencies and both original decisions. In the [prepared lab workspace](PROTOCOL.md#lab-workspace), use a new tag beginning with `recovery_`.

```sh
mkdir -p results
cp -R evidence/live_g1_color_a evidence/live_g1_color_b results/
python3 -B recovery_suite.py recovery_replay eval
cd ../Embodive
../G1-GenieSim/.probe/bin/python -m tools.media.recovery_movie ../Embodive-Sim/results/recovery_replay 1 1 results/orange.mp4
```

The paired videos use measured robot transforms at 30 Hz and object poses from the physics logs. Each side starts at its own first command for the target. Playback is 2× with the shorter side held at its last measured pose. Planning pauses do not advance simulation time.
