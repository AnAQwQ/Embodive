# How long does a task take?

[Embodive](../README.md) · [简体中文](TIMING.zh-CN.md) · [Watch the G1 run at 1×](../media/g1_head.mp4)

A saved four-block assignment took **33.544 s** to run locally, measured as the median of four fresh G1 simulations. A single clock covered planning through process exit. The earlier Skydive experiment timed the replies separately. No run timed the entire path from live camera capture to final placement.

## Native head-camera trial

The [two native head-frame trials](../experiments/head_camera/) used a separate capture and fresh resets. Cloud replies took **3.702 s** and **1.484 s** from the first RGB write. Local planning through simulator exit took **40.417 s** and **33.791 s**, including planning of 4.541 s and 3.027 s. Each execution advanced 14,120 steps at 240 Hz, or 58.833 simulated seconds. These separate intervals are excluded from the four-run median below.

## Four fresh G1 runs

We replayed the two assignments in A, B, B, A order on a shared Linux server with an Intel Xeon Gold 6530. Each run started a new planner and a new Isaac Sim 6.2 process, requesting PhysX TGS on CPU. We kept the first run and did not flush system caches. No cloud session or hardware command was involved.

| Run | Planning process | Simulation process | **Local total** | Kit startup¹ | Executor¹ | Placed |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 · A | 4.326 s | 38.669 s | **42.994 s** | 9.347 s | 28.503 s | 4/4 |
| 2 · B | 4.226 s | 30.995 s | **35.220 s** | 3.490 s | 26.652 s | 4/4 |
| 3 · B | 2.822 s | 29.046 s | **31.868 s** | 0.770 s | 27.500 s | 4/4 |
| 4 · A | 2.722 s | 28.944 s | **31.666 s** | 0.790 s | 27.366 s | 4/4 |

¹ Kit startup and executor time are **inside** the simulation process. The executor timer includes scene setup, motion, trace logging and scoring. The process also covers launcher overhead, replay export and shutdown. Planning includes process startup, validating the stored assignment, inverse kinematics and writing the plan. Total time excludes later log analysis and MP4 encoding. Values are rounded independently.

All four runs returned both arms home. Each step log matched its original A or B SHA-256 digest. This tests repeatability on two known motion patterns. The samples cannot estimate tail latency or generalization to unfamiliar layouts. [Run data and phase counts](../evidence/g1_timed01/results.json) · [Timer](../experiments/g1/g1_timed.py)

## The two original Skydive replies

Both prompts used the [same external rendering](../media/g1_input.jpg). We collected both replies through Freefall before starting separate physics runs.

| Rule | First RGB write → reply | Client launch → reply | Original Kit start | Original executor |
| :--- | ---: | ---: | ---: | ---: |
| [A · teal with yellow](../evidence/live_g1_color_a/summary.json) | 2.340 s | 5.003 s | 10.891 s | [29.057 s](../evidence/exec_g1_color_a/summary.json) |
| [B · purple with yellow](../evidence/live_g1_color_b/summary.json) | 3.596 s | 5.531 s | 2.231 s | [27.978 s](../evidence/exec_g1_color_b/summary.json) |

The first interval starts after the local media writer flushes RGB and ends at the first complete text event. This includes media transport and network time. Client launch includes that interval. Login, pure model inference, camera-to-first-motion latency and sustained cloud frequency were not measured. Each instruction consumed one reply.

## Reading the replay

The controller applies scripted drive targets on each **240 Hz** physics step (4.167 ms of simulated time). It checks contact on both fingers over a 48-step window before transport. At least 24 steps must report bilateral contact. The 13,758 steps cover **57.325 simulated seconds** including one second of settling at each end.

| End of phase in [rule A](../media/g1_head.mp4) | Lift | Release | Return and settle |
| :--- | ---: | ---: | ---: |
| Left · purple | 6.492 s | 9.375 s | 13.350 s |
| Left · teal | 18.842 s | 23.338 s | 28.663 s |
| Right · orange | 34.154 s | 37.754 s | 42.329 s |
| Right · yellow | 47.821 s | 51.600 s | 56.325 s |

These are cumulative simulation timestamps. [G1 views](../tools/media/g1_views.py) reconstruct head and active-wrist perspectives using the robot's USD camera transforms and projection matrices. The recording samples poses at **30 Hz**, starting at step 1 and taking every eighth step. At 30 fps, 1,720 frames last 57.333 s. The video uses offline shading. It was never fed back to the agent. The [16 mm comparison](../media/g1_offset.mp4) isolates the last transfer of the first offset pair, followed by a three-second hold.

## RoboDojo General Pickup

ARX X5 uses **25 Hz** commands, each held for ten **250 Hz** physics steps. Simulation pauses for planning. Medians are in wall seconds. Each row uses a different set of layouts and detector lifecycle.

| Local detector | Inference | To first command loop | Motion | Full case | Lifted |
| :--- | ---: | ---: | ---: | ---: | ---: |
| [CPU · 0–5](../evidence/x5_reference01/results.json) | 5.276 | 63.217 | 12.834 | 201.498 | 4/6 |
| [Resident GPU · 12–14](../evidence/validation_a/results.json) | 0.425 | 1.936 | 13.619 | 78.198 | 0/3 |

The first-action interval starts after saving the observation and includes perception and planning. It ends at the command loop, before physical motion. Layout 14 issued no action, so the GPU first-action and motion medians cover two runs. All three count towards case time and success. Each full case includes startup, reset, execution, shutdown and audit. GPU [shared startup](../evidence/validation_a/startup.json) took an additional 88.763 s once. The two rows cannot establish a paired speedup.

The [power bank video](../media/x5_pickup.mp4) shows a separate development run on layout 7. Four archived head snapshots accompany 110 control steps over 4.40 simulated seconds. The 14-second edit holds frames for readability. The original textures are incomplete in the first two images.

Skydive returned [one image point](../evidence/live_x5_d7/summary.json) in **1.249 s** from the first RGB write. The [successful replay](../evidence/x5_anchor2/x5_d7/summary.json) reused the point after a reset. Its local evaluation took **26.457 s** from saved observation through scoring, including 0.818 s to enter the command loop and 25.636 s executing motion. Kit launch (53.699 s) and reset (39.803 s) preceded that interval.

## Reproduce

From the repository root, read the archives with Python 3.11+ using only the standard library.

```sh
python -m embodive timing
python -m embodive timing --json
python -m unittest -q tests.test_timing_report
```

For a new local run, prepare the [Linux G1 fixture](PROTOCOL.md#g1-physics) and use a fresh tag. The two G1 video commands read the original full measurement archive under `results/` on the simulation host. Use `--results /path/to/archive` for other locations. The four new timing runs do not recreate that archive. The X5 edit only needs the packaged frames, Pillow and FFmpeg.

```sh
python -m embodive prepare-lab ../Embodive-Sim
python3 -B ../Embodive-Sim/g1_timed.py --run timing_repeat
../G1-GenieSim/.probe/bin/python -m tools.media.g1_views head --output results/clips
../G1-GenieSim/.probe/bin/python -m tools.media.g1_views offset --output results/clips
python -m tools.media.pickup_movie
```
