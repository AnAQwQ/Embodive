# Experiment registry

The server copy is the execution source for Embodive experiments. Each run
keeps its script, JSON result and research note separate.

| ID | Entry point | Scope | Evidence status |
| --- | --- | --- | --- |
| R27 | `operator_boundary_audit.py` | operator boundary and identity fixtures | passed local/server unit audit |
| R28 | `live_intent_stream_audit.py` | latest-wins mailbox and epoch gates | passed CPU protocol audit |
| R29 | `nonce_adapter_audit.py` | request nonce and stale response binding | passed CPU protocol audit |
| R30 | `live_intent_isaac.py` | official G1 asset smoke run | native grasp passed, open-loop |
| R31 | `live_intent_r31_fair.py` | paired stale-intent fault schedule | protocol safety smoke only |
| R32 | `r32_contract_audit.py` | semantic lease and local replan contract | 10/10 CPU audit passed |
| R32 | `r32_official_manifest_audit.py` | official ten-layout hash split | 10 unique layout digests |
| R32 | `r32_matrix_dryrun.py` | episode-level reporting harness | toy dry-run only |
| R32-M | `r32_backend_mailbox_audit.py` | one-active plus one-latest-pending mailbox, stale-response rejection and trace integrity | CPU-only protocol audit, no provider or robot contacted |
| R32-S | `r32_semantic_loop_audit.py` | redacted frame → semantic proposal → local lease → replanning → HOLD | CPU-only end-to-end protocol audit, no visual or robot claim |
| R32-I | `r32_isaac_camera_smoke.py` | official G1 RGB-D render, calibration and raw capture archive | right-wrist RGB-D valid, head-camera all-invalid capture rejected |
| R32-I2 | `r32_isaac_camera_smoke.py` (`EMBODIVE_CAMERA_PHASE=approach`) | official right-wrist RGB-D after scripted approach phase | render valid, target still outside useful wrist-camera view; no task claim |
| R32-I3 | `r32_isaac_camera_smoke.py` (`Head_Camera`, two cold starts) | renderer startup and official head RGB-D reproducibility | 2/2 clean renderer starts; RGB visible, depth all-invalid; stopped at sensor gate |
| R32-I4 | `r32_isaac_camera_smoke.py` (`Top_Camera`) | focused vertical calibration diagnostic on the only contentful head view | RGB-D render valid enough to inspect; official calibration rejected a pinhole/fisheye metadata mismatch; no IK |
| R32-I5 | `embodive/isaac_calibration_bridge.py` + `r32_isaac_camera_smoke.py` | explicit same-render fisheye calibration bridge on the Top_Camera path | calibration accepted, SensorFrame created; target/IK still intentionally pending |
| R32-I6 | `r32_isaac_camera_smoke.py` (`Top_Camera`, 1280x800) | same-path native-like resolution check | calibration and SensorFrame still pass, but no verified task target appears; no IK |
| R32-I7 | `r32_isaac_camera_smoke.py` (`Top_Camera`, 320x240 and 640x480) | scorer-only visible-target resolution pair with pointcloud probe | target is visible at 34 px and 146 px respectively; fisheye geometry remains HOLD because pointcloud payload is empty |
| R32-U | `embodive/current_input_backend.py` + `tests/test_current_input_backend.py` | history-free current-frame semantic test backend | proposal changes with the current track; local deterministic contract test only |
| R32-U2 | `r32_current_input_backend_audit.py` | current-frame backend through the one-active/one-latest mailbox, supersession and tentative-target hold | passed CPU contract audit; old response discarded, current proposal follows the latest frame; no Skydive or robot command |
| R32-G2 | `r32_fisheye_projection_audit.py` | official Isaac fisheye polynomial LUT and independent NVIDIA forward projection cross-check on the pre-unit-fix receipt | projection-model self-consistency only; superseded for RGB-D geometry by the unit-bound rerun |
| R32-G3 | `r32_isaac_camera_smoke.py` + `r32_target_ray_probe.py` | same Top_Camera scene at 640 x 480 with Replicator float32 metres bound to the calibration bridge | `distance_to_image_plane` recorded with `depth_scale_m=1.0` and scene scale 1.0, base-point probe 52.2 mm from scorer-only center, geometry remains HOLD |
| R32-G4 | `r32_isaac_camera_smoke.py` + `r32_quad_calibration_probe.py` | fixed four-marker same-frame residual screen on the same Top_Camera at 640 x 480 | four components observed, one extra red component rejected by a frozen 12 px assignment gate, 5.36 px RMS pixel and 28.9 mm RMS base residual; same-render diagnostic only, geometry remains HOLD |
| R32-B | `r32_real_rgbd_mailbox_loop.py` | archived RGB-D → anonymous tracker → allowlist view → replay proposal → local replan | sensor-model bridge passed, no Skydive or robot command |
| R32-P | `r32_isolated_provider_audit.py` | stdlib-only provider process → semantic mailbox → local lease/replan, with forbidden-truth injection | isolation and authority audit passed, no Skydive or robot command |
| R32-M | `r32_media_channel_audit.py` | request-bound RGB-D capability grant → atomic bundle fetch → expiry/replay rejection | media-boundary audit passed, no Skydive or robot command |
| R32-V | `r32_pixel_provider_audit.py` | adapter-consumed RGB-D bytes → isolated stdlib pixel provider → mailbox → local replan | pixel audit passed; approach candidate held by target gate, no Skydive or robot command |
| R32-K | `r32_g1_ik_plan_gate.py` + `tests/test_g1_ik_adapter.py` | semantic lease → local calibration → official seven-DoF solver candidate → bounded joint chunk | safety gate held on all ten orientation hypotheses, no executable plan |
| R32-K2 | `JointStateCalibration` in `embodive/g1_ik_adapter.py` + `tests/test_g1_ik_adapter.py` | complete current joint state → local camera-to-base resolver → IK seam | state-bound resolver unit audit passed; no simulator truth or robot command |
| R32-Q | `embodive/target_gate.py` + `tests/test_target_gate.py` | local image-candidate quality gate before lease/IK | weak approach candidate held at confidence 0.62; no solver or robot command |
| R32-A | `embodive/lease_authority.py` + `tests/test_lease_authority.py` | pre-request observation gate plus post-response lease gate | weak candidate blocked before provider lease; nominal short lease and stale/hypothesis holds audited |
| R32-A2 | `r32_preflight_gate_audit.py` | official RGB-D → pre-request observation gate | weak candidate dispatches zero provider calls; nominal candidate is permitted |
| R32-D | `tools/media/r32_gate_movie.py` | official RGB-D candidate → observation gate → HOLD visualization | 12-second reproducible safety-boundary demo; no provider, IK or robot command |
| R32-F | `G1-GenieSim/run_isaac.py --modes grasp --gpu --sweep` | official G1 open-loop physics regression across width, mass and offset variants | 5/5 passed; minimum held lift 142.501–142.827 mm; no provider or robot command |

Isaac runs belong under `G1-GenieSim/results/<run-tag>`. Contract-only JSON
belongs under `g1_v24/next/results`. A result is not a visual closed-loop claim
until its report names the official RGB-D render source, calibration digest,
provider-input redaction scan and independent layout split.
