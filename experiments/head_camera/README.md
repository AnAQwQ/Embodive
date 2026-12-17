# Native G1 head camera

[简体中文](../../docs/EXPERIMENTS.zh-CN.md#原生头部相机) · [Full RGB frame](../../evidence/g1_head01/run03/head.png) · [Camera parameters](../../evidence/g1_head01/run03/camera_params.json) · [Timing](../../docs/TIMING.md#native-head-camera-trial)

[![Native head view of four blocks and three bins](../../evidence/g1_head01/run03/preview.jpg)](../../evidence/g1_head01/run03/head.png)

Skydive received one image twice, each time with a different sorting rule. Both first replies were correct. Embodive used each reply to choose destinations and moved all four blocks in a fresh physics scene. The arms returned home in both runs.

| Pair in the center bin | First reply | RGB to reply | Local run | Stable placements |
| :--- | :--- | ---: | ---: | ---: |
| Teal and yellow | [`13\|2\|4`](../../evidence/g1_head01/native_live/g1_color_a/summary.json) | 3.702 s | 40.417 s | [4/4](../../evidence/g1_head01/native_physics/g1_color_a/physics.json) |
| Purple and yellow | [`23\|1\|4`](../../evidence/g1_head01/native_live/g1_color_b/summary.json) | 1.484 s | 33.791 s | [4/4](../../evidence/g1_head01/native_physics/g1_color_b/physics.json) |

The two clocks measure separate processes. The first starts at the initial RGB write and includes transport. The second starts before planning and ends after simulator exit. The two trials share one layout and one frame. They give no estimate of generalization or continuous camera-to-action latency.

## What ran

1. **Capture.** [Isaac Sim 5.1](native_probe.py) read the AgiBot G1-OmniPicker camera at `/G1/head_link2/Head_Camera` using RTX RaytracedLighting. The available 6.2 application lacked a URDF export extension for this capture path. To uncover the outer blocks, we changed the initial left and right shoulder targets by +0.285 and −0.285 radians in the temporary scene. The head pose and camera were unchanged. The [first read](../../evidence/g1_head01/run03/summary.json) was empty. The next two returned RGB-D with simulation paused at step 242. We saved the last one. In all seven [depth patches](../../evidence/g1_head01/run03/visibility.json), over 95% of the pixels were within 9 mm of the expected surface.
2. **Decision.** The [handoff](handoff.py) resized 1280×800 RGB to 1152×720 and added black borders of 64 pixels on both sides. Each request used the same pixels and its own instruction via the unofficial Freefall client. The model saw no IDs, depth, coordinates or answers. It numbered the four small blocks left to right. The three groups map to center, left and right. Embodive translated the visual order to physical IDs `2,3,4,1`. The planner used known object positions.
3. **Execution.** The [runner](execute_native.py) rebuilt the nominal layout and shoulder targets in Isaac Sim 6.2 for each answer. No simulator state passed between the two processes. A 242-step settle, a 240-step return to home and a 120-step pause preceded the grasp sequence. The return had no block contacts and stayed within 1 mm of the nominal block positions. Each run took 14,120 steps at 240 Hz, or 58.833 simulated seconds. The controller used contact feedback during motion. It received no further images or cloud calls. Inspect each block in [A](../../evidence/g1_head01/native_physics/g1_color_a/episode/summary.json) and [B](../../evidence/g1_head01/native_physics/g1_color_b/episode/summary.json).

## Check the archived runs

From the repository root with the [verification packages](../../requirements-verify.txt) installed, run these offline checks.

```sh
python -B -m unittest tests.test_head_camera -v
python -B -m embodive verify
```

The [portable verifier](../../tools/verify_native.py) recreates the display pixels and checks the archived instructions, replies, request hashes, plans and per-block outcomes. It checks the saved visibility report. The original depth array, full physics trace and USD replay stay on the simulation host. The portable checks cannot recompute depth, authenticate the remote service or replay the dynamics on their own.

## Replay the plans in Isaac Sim 6.2

Follow the [G1 setup](../../docs/PROTOCOL.md#g1-physics). Start at the source root with the prepared G1-GenieSim installation next to the checkout. Use a fresh export each time. These commands use the recorded plans without logging in or running the planner again.

```sh
export G1_FIXTURE="$(realpath ../G1-GenieSim)"
python -m embodive prepare-lab ../Embodive-Sim
for task in g1_color_a g1_color_b; do
  python3 -B "../Embodive-Sim/head_camera/$task/g1_bins.py" episode --from-plan --root "$G1_FIXTURE" || exit 1
done
```

Inspect each new `results/episode/summary.json` for per-item contact, placement and home checks. The export rebuilds the planner and executor with the archived digests. The [collection script](execute_native.py) also expects the original lab plan, which includes environment-specific paths. The exported replay uses the archived request and final plan directly.

## Capture another frame in Isaac Sim 5.1

Use the export above and set `ISAAC_PYTHON` to a GPU-enabled Isaac Sim 5.1 Python executable with Replicator and Pillow. The [compact fixture](fixture/plan.json) contains the initial fields read by the scene builder. Its digest differs from that of the original full plan. Each fresh capture binds its own plan, pixels, depth and timing data.

```sh
export G1_BRIDGE="$(realpath ../Embodive-Sim)"
export G1_BINS_DEST="$PWD/experiments/head_camera/fixture"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 PXR_WORK_THREAD_LIMIT=6
probe="$PWD/experiments/head_camera"
out="$G1_BRIDGE/new_capture"
mkdir "$out" && (
  cd "$out" && "$ISAAC_PYTHON" -B -u "$probe/native_probe.py" >kit.log 2>&1
) &&
"$ISAAC_PYTHON" -B "$probe/verify_head.py" "$out" "$G1_BINS_DEST/plan.json"
```

The [depth check](verify_head.py) uses known geometry for diagnostics only. The recorded projection and authored lens parameters differ, so measured calibration accuracy remains unknown. The [cloud handoff](handoff.py) accepts only the reviewed original image and defaults to offline preparation.
