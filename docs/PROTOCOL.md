# Running Embodive

[Timing and replay guide](TIMING.md) · [逐局计时与视频说明](TIMING.zh-CN.md)

Use CPython 3.11 or later for full local checks. The tested CPython 3.13 packages are pinned in requirements-verify.txt. The portable verifier uses the SHA-256 file digest helper added in Python 3.11. Run physics separately on a workstation with the required simulators and licensed assets. All interfaces in this repository target simulation.

## Portable evidence

```sh
python -B -m unittest discover -q
python -m embodive verify
python -m embodive timing
python -m embodive serve --port 18775
```

Open the local demo at http://127.0.0.1:18775. Use [the recorded experiments](index.html) for video playback. The browser does not start a cloud session. A manual round accepts one pick or a complete grouping. The controller rejects stale revisions and duplicate IDs, checks a short action prefix and observes again before continuing. The abstract table has deterministic attachment physics. Only the G1 and RoboDojo adapters use native physics.

The evidence verifier checks the input digest and response mapping, recorded terminal state, consistency of object transport and arm controls, and each plan link. It cannot authenticate a remote service from a trace or independently resimulate dynamics. Reproducing the historical image resize can be sensitive to Pillow and JPEG decoder versions.

The full 240 Hz JSONL rows and USD replays remain in the simulation workspace. The portable summaries replace the local model prefix with the relative model path. SHA-256 values in the audit and physics files refer to the original server files before that path edit. Evidence names preserve historical run identifiers. The working implementation at collection time used a different directory name. The two live assignments intentionally reuse the two earlier motion patterns. Their trajectory hashes match the corresponding control runs exactly. They count as two decisions on one image, with no added motion diversity. The current sandbox_check.py and sort_live.py were cleaned after collection. Their hashes differ from campaign_00.json. Git history and the recorded manifests distinguish collection from analysis.

## Agent interface

The importable `AgentPort` adapts the two archived decision types for simulation. Run `python -m embodive replay` to inspect the capability manifest and replay the three first answers. No account, network, simulator or GPU is needed. This is a new offline compatibility test. The original runs used the transport and parsers in real_batch.py and channel.py.

1. The simulator owns the request ID and epoch. Start a request with a trusted instruction and a calibrated simulation image. The 25 second budget starts in `begin`, before media delivery. Never send the complete experimental manifest, answer key or trusted scene metadata. Only the instruction and verified display RGB belong in the model input.
2. The media layer is responsible for verifying the sent frame digest and for capturing the first complete text. Keep each request ID tied to its original transport session. An answer with a foreign ID cannot consume another request. A matching request is consumed even when its answer is malformed, late or based on the wrong pixels. If there is no reply, call `reset` before beginning again.
3. For G1, the order and identities of four blocks are fixed. The physical destination indices are 0 for the center, 1 for the left and 2 for the right. This differs from the browser demo's left-to-right manual bin order. An image of the correct size alone cannot prove fixture identity. For X5, the two coordinates are converted independently into the original image resolution. They do not specify depth, jaw angle or joint targets.
4. The port does not queue commands. The simulator must serialize its reset, state validation and immediate use of an intent. A reset invalidates pending requests and cannot revoke a value already handed out. Reject changes in calibration, scene identity or execution epoch. Cross-reset transfer is only supported by the separate recorded-image diagnostic below.

## Model and action boundaries

1. The only remote input is a synthetic RGB image and constrained task text. Linux experiments use the unofficial [Freefall client](https://github.com/colonelpanic8/freefall) at commit `8a666efcc3a1844f5a2edfe9b27e40c6671b64e3`. No official public API compatibility is assumed.
2. The runner checks the two binary hashes in `sandbox_check.py`, starts with a volatile HOME and applies a Landlock filesystem allowlist. It needs Linux x86-64 and Landlock ABI 3 or later. Use a dedicated account and an otherwise empty `experiment/bin` containing only the matching freefall and freefall-rtc binaries. The adapter substitutes generated RGB, disables the microphone and runs in sandbox mode. Landlock does not filter networking. Raw login and signaling data do not belong in Git.
3. The first complete incoming text after session creation consumes the request, even if it cannot be decoded. Missing frame evidence, a wrong frame digest or an out-of-window timestamp prevents motion. A syntactically valid but wrong grouping still counts. The adapter accepts no shell, joint path or arbitrary external input path.
4. A validated grouping becomes four physical pickup goals. The G1 block controller uses known geometry, guarded finite motions and a bilateral contact check. A failed check prevents the affected transfer, except in the deliberate open-gripper control. The pose stream is used by the evaluator. The visual offset variant adds a single initial correction from an external camera. This is a task-level policy with scripted motor control.
5. Camera-only diagnostics and the physics scorer are separate. Scoring a transported object requires sustained bilateral lift, bilateral contact for at least 60% of the over-bin phase, a final over-bin height above 25 mm, release and a stable footprint. The dispatch guard checks bilateral contact for at least half the previous 0.20 seconds. These tests do not require uninterrupted contact along the entire path. Validation uses the original task decision as well as the specific motion request.

## Lab workspace

Run portable commands in the repository root. For the Linux simulator and original client scripts, create a separate directory once per experiment series.

```sh
python -m embodive prepare-lab ../Embodive-Sim
cd ../Embodive-Sim
```

This creates a new folder outside the checkout. It restores the collection-time script layout for sibling imports, verifies the copies and includes the archived inputs. It never overwrites an existing directory. Install the separate G1-GenieSim and Embodive-Lab environments next to Embodive-Sim. No credentials, models or proprietary assets are copied. Use Embodive-Sim for the remaining simulation commands unless another working directory is specified. Run `python -m embodive verify` and `python -m embodive timing` in the source checkout.

### Isolated interactive mode

```sh
python3 -B run_cloud.py
# Only after interactive login has been authorized, in a private terminal
python3 -B run_cloud.py --live g1_color_a g1_color_b
```

The first command runs a local integrity check only. The second starts a new session, uses subscription quota and requires confirmation at the provider. Use a private Linux terminal with local loopback OAuth callback access. For remote work, forward the callback port through authenticated SSH. Never forward it onto a public interface. Detach the terminal multiplexer after login if needed. Each batch permits at most twelve unique requests in thirty minutes. A failed login or malformed answer stops the batch. The interactive entry point writes decisions and does not automatically move any simulated arm.

The recorded session used a detached worker with the same decision handoff in `real_batch.py` and the coordinator in `cloud_campaign.py`. It received both responses under one login, with a private working directory per observation. Disconnecting SSH did not require a new login. This worker is separate from the foreground interactive utility. Never store the URL or authorization response in run logs. Abrupt host or process failure can leave temporary directories until reboot. Check only the private scratch directories belonging to that session after abnormal termination.

### G1 physics

The simulation scripts expect a sibling `G1-GenieSim` fixture containing the lab's Isaac Sim 6.2 launcher, stage, IK helpers, replay recorder, installed environments and licensed AgiBot G1-OmniPicker asset. The authored helper scripts are included in [experiments/fixture](../experiments/fixture/). Place them in an isolated sibling G1-GenieSim workspace with the official genie_sim source and GenieSimAssets tree, the .probe Python environment for IK and .kit Python environment for Isaac Sim. The exported launcher runs from the fixture working directory and relies on the operator's own license setup. It has an updated portable hash for the scheduling test. For the cup batch only, generate batch_paths.json by running batch_cups.py with the IK environment. The original paths and hashes are documented in [the frozen input manifest](../evidence/bins_frozen.json). This repository is not a standalone Isaac installer. The table, baskets and free blocks are custom fixtures. The test is separate from any official GenieSim benchmark.

The following commands are for a fresh workspace. Keep a separate results directory per experimental series, with the selected archived input copied into the expected results location. Source evidence is read-only. Reusing a run tag intentionally fails.

```sh
python3 -B g1_bins.py replay --source evidence/sort_20261217_014402
python3 -B g1_bins.py swap --source evidence/sort_20261217_014402 --decision '34|2|1'
python3 -B g1_bins.py open --source evidence/sort_20261217_014402 --open-control
../G1-GenieSim/.probe/bin/python -B g1_movie.py results/replay results/media_replay --height 720 --speed 2
```

For the original named control series, use `g1_bins_suite.py` followed by `g1_bins_audit.py` with the historical source under `results/sort_20261217_014402`. Read the internal scorer and per-object summaries. A successful Kit shutdown can mask an unsuccessful task status. The audit also checks that the open-gripper arm command stream is byte-equivalent and the two counterfactual IDs changed destinations.

### Camera path

The G1 runner starts a [minimal Isaac Sim app](../experiments/fixture/run_isaac.py) and advances PhysX at 240 Hz. The original two inputs for Skydive use a [separate offscreen renderer](../experiments/g1/g1_movie.py) with a calibrated, nearly overhead camera. The later head and wrist replays reconstruct those perspectives offline. The [native camera trial](../experiments/head_camera/) captured an RTX still on a separate Isaac Sim 5.1 stage.

| Use | Image source | Consumer |
| --- | --- | --- |
| [Native G1 head RGB](../evidence/g1_head01/run03/head.png) | Final valid read from the authored head camera, paused at step 242. | Two new Skydive replies. Each ran in a fresh 6.2 physics stage. |
| Original G1 sorting decisions | One external view rendered from the first logged physics step, before settling. The same pixels and two instructions. | Skydive via Freefall, once per instruction. The answers were collected before the two physics resets. |
| [G1 retry](RECOVERY.md) | After a miss and return home, the runner copies the current scene and measured transforms into a disposable USD stage. It renders a new, unnumbered external view while physics is paused. | Local RGB locator and IK, with no new Skydive call. |
| [G1 head and wrist replay](../media/g1_head.mp4) | The asset's head and active-wrist camera projection and view matrices evaluated on the recorded USD stage. The offline renderer uses 30 Hz poses and the corresponding object transforms in the 240 Hz log. | Human review only. No live camera buffer was recorded. |
| [G1 offset comparison](../media/g1_offset.mp4) | Synchronized external views of the last transfer in offset pair 00. Fixed and corrected plans used separate physics runs. | Human review only. |

The inspected G1-OmniPicker robot asset contains eight USD camera prims. The asset paths include `/G01/head_link2/Head_Camera`, `/G01/head_link2/Top_Camera`, `/G01/gripper_l_base_link/Left_Camera` and `/G01/gripper_r_base_link/Right_Camera`. Resolve the paths on the composed stage before use, since the runner references the robot under `/G1`. Finding the prims does not verify that their render products have produced usable pixels.

The frozen view isolates the effect of the instruction. It cannot measure camera-to-action latency or performance under head motion and occlusion. The native replay supplies [camera metadata](../evidence/g1_head01/run03/camera_params.json) and [capture timestamps](../evidence/g1_head01/run03/summary.json). Its view and arm posture also changed, so these runs do not isolate the effect of the renderer. See [Isaac Sim camera sensors](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/sensors/isaacsim_sensors_camera.html).

### RoboDojo

Use the [general pickup benchmark](https://robodojo-benchmark.com/doc/sim-tasks/general-pickup/) with dual ARX X5 arms. This task has a different embodiment and scoring rule from the G1 fixture. Keep its environment separate from Isaac Sim 6.2.

- RoboDojo source revision `1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e` and [task assets](https://huggingface.co/datasets/RoboDojo-Benchmark/RoboDojo) revision `7289160159f99f9a65d3dc56921b053e14676326`. Only the task-specific subset is needed.
- Isaac Sim 5.1 with matching Isaac Lab. The workstation's pinned Kit experience required URDF importer 2.4.31 while its installed compatible extension was 2.4.30. The lab copy of the experience was adjusted to that installed version. The single-environment path reads the native RGB annotator output directly and adds a batch dimension to avoid a stalled tiled-copy kernel. It keeps the scene, trajectories, substeps and native reward functions.
- The policy reads only the head RGB image, joint state, instruction and calibration. Wrist images are recorded for diagnostics. The optional detector uses [Grounding DINO Tiny](https://huggingface.co/IDEA-Research/grounding-dino-tiny) at revision `a2bb814dd30d776dcf7e30523b00659f4f141c71`. The loader requires a local, digest-checked safetensors file, Python 3.11 and compatible PyTorch/Transformers.
- Development layouts are 6–11, validation 12–14 and the first six nominally held for the common reference. Diagnose failed resets separately. Do not use object coordinates or native reward traces to pick a grasp. A 25 Hz command lasts ten 250 Hz substeps. The action budget is 200 commands and simulation pauses for planning. Use a fresh process for independent resets. A transfer from a previously recorded observation is a development test.

```sh
# From the RoboDojo checkout in the lab's 5.1 environment
python -B /path/to/Embodive-Sim/x5_run.py 7
python -B /path/to/Embodive-Sim/x5_eval.py x5_demo 7 --mode dino --capture-end
```

Set X5_POLICY_PY to the absolute path of the simulator Python interpreter and place the checked detector in the sibling Embodive-Lab/gdino directory. Each reset uses the layout ID as its simulation seed. Check results.json for aborted and unstarted attempts even if Kit exits normally.

The cross-reset gate requires the original task and calibration, at most 0.02 per joint in radians or normalized gripper units, and identical pixels or a global mean absolute RGB difference of at most 3 on the 0–255 scale plus at most 5 around the target. When pixels differ, a 64×64 phase correlation check must reach at least 0.5 confidence and estimate no more than 3 pixels of displacement. The original target point is never shifted. Camera extrinsics and intrinsics are checked even for identical pixels.

### Camera startup and frozen X5 protocol

On development layout 7, a single raw head frame supported three separate replays of the same point. The working version estimated thin-object thickness from 45 percent of apparent width, clamped to 25–43 mm when the edge height cue was unavailable. This simultaneously changed projection height, tool height and approach angle. The initial image had incomplete materials. The X5 prompt, source hash and camera calibration define the actual view. The campaign wrapper inherited generic G1 camera metadata, which does not describe X5. There is no new cloud call during any of the replays.

The offline suite uses a different observation path. After 200 settling steps, perform ten render requests before the first capture. Follow with two groups of eleven render requests plus one observation request each. Use only the last image for detection. Check the initial physical clock, substep, command count, both arms and both measured finger positions before and after startup and after each capture. Fail closed on drift. The fixed number of refreshes does not guarantee complete texture loading.

Run `python -B /path/to/Embodive-Sim/x5_suite.py x5_reference01` from the RoboDojo checkout in its Linux simulator environment. Use a new tag in a new workspace. Freeze the six layout files, model, scripts and configuration before starting. In order 0 through 5, use one process per layout with a 520 s whole-process limit and a 200-command upper bound. Each layout has one observation and at most one planned trajectory. Keep the highest-scoring detection after score, size and area filtering. The shape screen may select a short-axis candidate. The physical planner separately decides whether to apply the thin-object prior. Invalid observations, missing proposals, unsuccessful motion and engineering aborts all count against the denominator. The terminal task reward determines success. Keep failures even if Kit exits normally.

[Skydive-RUA’s RoboDojo report](https://github.com/Roboparty/skydive-RUA/blob/main/docs/robodojo/README.md) gives 2 of 6 for its Skydive JSON configuration under a 1,500-step budget, with the simulator running during inference. Our frozen six use a local CPU detector, paused planning and scripted IK. The [archive audit](MATCHING.md) checks 24 published episodes and 675 valid responses. All six Skydive-JSON episodes exceed the local 200-step limit. No comparison of model quality or relative speed follows from these different protocols.

### Optional offline perception checks

The illustrative cloud point was collected on a saved head frame, before three independent physics resets. Full joint feedback is archived for the successful transfer. For the first two failures the portable records contain plans, summaries and selected snapshots. Released scripts include changes made after those development runs. The verifier identifies differences from their collection hashes. Native reward is read directly. The adapter maps a success to 100 points and otherwise calls the original task score function.

For the two-frame query comparison use `python -B prompt_probe.py --source evidence`. This requires the checked local detector, with the directory structure above. The windows were manually drawn on two development images before this comparison. A box center inside a reference window does not establish a viable grasp. The roller reference spans its handle and the space between parts.

For resident playback, run each backend separately from a fresh process. Use the original RoboDojo copy of the URDF. A new run tag writes to results without overwriting archived evidence.

```sh
python -B resident.py resident_cpu_replay cpu --source evidence
python -B resident.py resident_gpu_replay cuda --source evidence
```

The runner checks hashes of the model files, six images, URDF and original plan files. It binds observation and calibration hashes at replay time, since the simulator summaries do not carry those two digests. The first pass is recorded separately. Three additional six-frame sweeps measure repeated inference with loaded weights. Single-image wall time includes preprocessing and prediction, excluding RGB hashing, planning and simulator time. Sweep times include RGB hashing. The process setup measurement includes imports and evidence loading after the script starts. Identical predictions for a given frame share one offline IK calculation. No native reward is recomputed. Timing on a shared host is descriptive and subject to contention and filesystem caching. Numerical equivalence on recorded images cannot establish a speedup or success rate under concurrent simulation.

### Resident detector with active simulation

Use two independent Python 3.11 environments. The simulator retained Isaac Sim 5.1 and PyTorch 2.7.0+cu126. That PyTorch build could not launch a test kernel on this RTX 5090. The detector process uses PyTorch 2.7.0+cu128 and torchvision 0.22.0+cu128 with Transformers 4.57.6, NumPy 1.26.0, Pillow 11.3.0, SciPy 1.15.3 and opencv-python-headless 4.11.0.86. The demonstration uses an NVIDIA GPU with compatible drivers, local checkpoint files and the original frozen reference run. The GPU smoke test verified CUDA capability 12.0 before benchmarking. The software and model files remain on the simulation host.

The validation driver expects sibling directories Embodive-Sim and Embodive-Lab. In the latter it uses RoboDojo, gdino, .sim51 and .vision128. Copy the reference manifest into results/x5_reference01 and the complete layout 0 inputs and summary into results/x5_reference01_0/x5_d0, keeping the same evidence subpaths. Use an isolated copy of the workspace and the agreed license setup. From the RoboDojo root, launch a new series as follows.

```sh
export PATH="$PWD/../.sim51/bin:$PATH"
export ROBODOJO_ROOT="$PWD" PXR_WORK_THREAD_LIMIT=3 HF_HUB_OFFLINE=1
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=4 NUMEXPR_NUM_THREADS=4 PYTHONNOUSERSITE=1
unset EMB_WATCHED
chmod u+x ../../Embodive-Sim/gpu_launch.py
../.vision128/bin/python -B -u ../../Embodive-Sim/gpu_validation.py validation_replay
```

Use a fresh tag matching validation_ followed by lowercase ASCII letters or digits. A single FP32 detector warms on the previously used layout 0 without executing a motion. Layouts 12, 13 and 14 then run once each in separate simulator processes in that order. The X5 evaluator and planning policy are unchanged. A local launcher recognizes one invocation format. Files inside each private case directory bind one random episode value, frame, instruction, calibration, prediction and acknowledgement. The detector runs in the parent process. There is no network listener. An independent 520 second process-group watchdog bounds each Kit invocation. A separate 2,000 second limit applies to the overall GPU worker. A stalled simulator may still need to reach its own deadline after a parent timeout.

Perception time starts after the image, task and calibration have been saved. The first-action metric stops at the entrance to the action loop. It includes prediction, handoff and planning and excludes Kit launch, reset, camera warmup and the one-time model setup. It is not a sensor measurement of first motion. The receipt round-trip is part of perception and contains the synchronized detection time. Count entry within 20 seconds only with a nonempty execution. Count native reward successes separately. The simulator stays paused during planning. Different layouts preclude a paired speed claim against the first six CPU trials.

### Post-hoc X5 controller changes

Keep these two trials separate from the first three. The initial failure images suggested two checks. A long narrow candidate with a low-confidence height estimate can trigger a 16 mm grasp height and 9 mm projection plane. An unsupported large box in the gripper region can trigger the next candidate only when it is central, small and nearly tied in confidence. Each correction must pass the planner and geometry checks. The rules and camera regions are specific to this setup. See [the frozen screening inputs](../evidence/revision_a/protocol.json) and [selection](../evidence/revision_a/eligible.json).

Use the same isolated environments as above and start from the RoboDojo directory. Use a clean workspace with no results directory. The following commands copy only the archival inputs needed for screening and check them against the preserved hashes. The detector and benchmark assets should match the reference manifest. No login or robot hardware is involved.

```sh
set -eu
export ROBODOJO_ROOT="$PWD" PXR_WORK_THREAD_LIMIT=3 HF_HUB_OFFLINE=1
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=4 NUMEXPR_NUM_THREADS=4 PYTHONNOUSERSITE=1
unset EMB_WATCHED
root="../../Embodive-Sim"
mkdir -m 700 "$root/results"
for name in x5_reference01 validation_a x5_validation_a_12 x5_validation_a_13 x5_validation_a_14
do
  cp -R "$root/evidence/$name" "$root/results/"
done
../.vision128/bin/python -B "$root/refinement.py" screen
cmp "$root/results/revision_a/protocol.json" "$root/evidence/revision_a/protocol.json"
cat "$root/results/revision_a/eligible.json"
```

Inspect all three screen files. The archived run hashed the protocol, selection and three screens before launching both trials. The next commands require byte-identical screening for an exact replay. If the planning environment gives a different screen, label it as a separate experiment and record the differences.

```sh
set -eu
root="../../Embodive-Sim"
for name in protocol eligible screen_12 screen_13 screen_14
do
  cmp "$root/results/revision_a/$name.json" "$root/evidence/revision_a/$name.json"
done
cp "$root/evidence/revision_a/reviewed.json" "$root/results/revision_a/"
timeout 1200 ../.vision128/bin/python -B -u "$root/refinement.py" batch
```

Each selected case gets a new reset, a fresh head image and a cold CUDA detector process. Re-evaluate the trigger on this new image. Disallow motion if the trigger changes, a geometry check fails or the instruction changes. Each process has a 520 second deadline. Record failures and timeouts in place. The unmodified plan on the new image is diagnostic only. Only the eligible revision is executed for native scoring. The new trials cannot establish paired causal effects, generalization or warm-detector timing. The offline command `python -m embodive verify` in Embodive checks the archived evidence without running the simulator.

## Interpreting performance

The [local G1 timing repeats](TIMING.md) used `g1_bins.py --plan-only` and then `--from-plan` on each saved assignment. They bypass the cloud campaign wrapper and its additional pre-motion reset check. Trace digests match the corresponding original runs. The replay manifest retains the collection-time script hashes. `python -m embodive timing --json` includes both the archived cloud observations and these separate local timings.

The scheduling experiment injects a fixed worker delay. The CPU simulation loop may run faster than the simulated clock, which can hide less delay than a real-time replay assumes. The benchmark in [Skydive-RUA](https://github.com/Roboparty/skydive-RUA/blob/main/docs/robodojo/README.md) uses different observation, timing and step conditions. A twofold gain requires matched end-to-end measurements, including failures and resets. The comparison script documents the predeclared paired bootstrap gate. The present fixtures establish integration and limited causal controls.
