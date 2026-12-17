# Experiments

[Framework](../embodive/) · [Results](../README.md#experiments) · [Reproduction guide](../docs/PROTOCOL.md) · [中文实验手册](../docs/EXPERIMENTS.zh-CN.md)

| Question | Start here | Evidence |
| :--- | :--- | :--- |
| How does a reply become a sorting plan? | [First reply](cloud/real_batch.py) → [handoff](cloud/cloud_campaign.py) → [G1 planning](g1/g1_bins.py) | [A](../evidence/live_g1_color_a/) · [B](../evidence/live_g1_color_b/) |
| What did the native G1 camera see? | [RTX capture, cloud answers and resets](head_camera/) | [RGB frame](../evidence/g1_head01/run03/head.png) · [Runs](../evidence/g1_head01/) |
| Did the robot actually carry each block? | [Contact and placement checks](g1/g1_bins_sim.py) | [Open-gripper control](../evidence/bins_audit.json) |
| Can a new grasp rescue a miss? | [Recovery](g1/g1_recover.py) · [RGB localization](g1/g1_relocate.py) | [Paired trials](../docs/RECOVERY.md) |
| How long does a local run take? | [G1 timer](g1/g1_timed.py) | [Four repeats](../docs/TIMING.md) |
| How does X5 perform in RoboDojo? | [Policy](x5/x5_policy.py) · [Environment](x5/x5_env.py) · [Suite](x5/x5_suite.py) | [Six layouts](../evidence/x5_reference01/results.json) |
| Can we compare X5 to Skydive-RUA? | [Archive checker](../tools/check_robodojo.py) | [Protocol differences](../docs/MATCHING.md) |
| What happens when requests are slow? | [Action queue](scheduling/trace_chunks.py) · [Scripted cup test](scheduling/isaac_chunks.py) | [Injected delays](../evidence/cup.json) |

## Running the scripts

For offline playback and verification, work in the source checkout. The [three camera views](../tools/media/g1_views.py) and other media tools use recorded data.

```sh
python -m embodive replay
python -m embodive timing
python -m embodive verify
```

Some scripts have exact byte hashes in the original protocols. They also import sibling files and locate simulator assets relative to the working directory. For fresh simulation trials, [prepare a separate workspace](../docs/PROTOCOL.md#lab-workspace). Its layout reproduces those paths without moving the source files. The [fixture helpers](fixture/) still require a separate Isaac Sim installation and robot assets.
