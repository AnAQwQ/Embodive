# R32 vertical run

This run fixes the evidence boundary for the G1 remote-control path. The experiment used the official G1 scene and the native `Top_Camera` render product on xy. No historical action decision was replayed. The original receipt used a calibration record with an incorrect hard-coded depth scale and is retained as a superseded diagnostic. The unit-bound rerun is recorded under `evidence/r32_top_target_640_unitfix/` and `evidence/r32_target_ray_probe_unitfix/`. A later four-marker pilot is recorded separately under `evidence/r32_quad_calibration_v2/`.

## Current result

| Layer | Result | Evidence |
| --- | --- | --- |
| Sensor | PASS at the sensor boundary | Unit-bound 640 x 480 RGB-D, finite depth fraction 0.155664, calibration bridge records Replicator `distance_to_image_plane` float32 metres with `depth_scale_m=1.0` and scene scale `1.0` |
| Target perception | HOLD | One current-frame red connected component, 34 px, bbox 5 x 7, depth-valid fraction 1.0, median depth 0.675955 m |
| Geometry | PROJECTION PASS / TASK HOLD | The official Replicator fisheye polynomial can build a digest-bound ray LUT and matches NVIDIA's installed forward helper on 128 integer-pixel samples. The corrected current-frame RGB-D ray is 52.2 mm from the scorer-only cube center, so target geometry remains held |
| IK plan | NOT RUN | A fisheye pinhole fallback is forbidden and no trusted 3D ray LUT was available |
| Skydive | NOT CALLED | xy Freefall had no signed-in state. Login preparation stopped before any provider session or frame upload |
| Robot | 0 commands | No physical or simulated robot action was dispatched by this visual run |

## Four-marker pilot

The same official scene, `Top_Camera`, 640 x 480 resolution and calibration
parameters were rendered again with four fixed 12 mm scorer-only markers at
camera-local offsets `(-.22,-.16)`, `(.22,-.16)`, `(-.22,.16)` and `(.22,.16)`
metres at a 0.70 m axis distance. The RGB-D detector saw four target components
and one unrelated red component. A frozen 12 px offline assignment gate rejected
the extra component. Positive finite depth required `finite and >1e-8`.

The pilot produced 5.36 px RMS and 5.59 px maximum pixel residual, plus 28.9 mm
RMS and 31.6 mm maximum scorer-only base residual. The installed NVIDIA forward
helper was used for offline assignment, so this is same-render residual evidence,
not an independent fisheye calibration. Marker centroids and surface depth still
have point-semantics error. No fitting, provider call, lease, IK call or robot
command occurred. The result remains `task_geometry=HOLD`.

The rendered target is scorer-only. Its USD path and placement are excluded from the provider boundary and the perception input. The 320 x 240 image and target probe are stored in `evidence/r32_top_target_pointcloud/`. A paired 640 x 480 render is stored in `evidence/r32_top_target_640/`. At the higher resolution the connected component grows to 146 px with a 10 x 15 bbox and 0.677887 m median depth, while the geometry gate remains HOLD because continuous-pixel and target-point semantics remain unresolved. This confirms that the first HOLD was not caused only by image resolution.

## Safety changes in this revision

- `vision_projection.py` rejects fisheye projection without a verified ray LUT and never falls back to pinhole.
- `vision_projection.py` now builds a digest-bound LUT from the installed Replicator backward polynomial, enforces a monotonic mapping and valid-ray mask, and records a verification digest. The local positive-Z task mask accepts a 180-degree forward subset even though the metadata advertises 200 degrees.
- `plan_checker.py` binds frame, lease, target and calibration identities and fails closed when independent collision evidence is absent.
- `plan_checker.py` now has a separate `check_kinematic` boundary that reports `KINEMATIC_PASS` with `collision_status=UNKNOWN` only after finite joint, position, per-step delta, velocity, acceleration and stop-predicate checks.
- `current_input_backend.py` provides a history-free local test backend. It selects only from the current provider view, changes its proposal when the current track changes, and is explicitly labelled `local_deterministic`. It is a contract test double, never Skydive evidence.
- `r32_current_input_backend_audit.py` drives that adapter through the production mailbox contract. A late response from the older frame is discarded, the latest confirmed target becomes the proposal, and a tentative target is held. The trace records `backend_kind=local_deterministic`, `history_replay=false`, and zero robot commands.
- `r32_fisheye_projection_audit.py` cross-checks the LUT against the installed NVIDIA `project_fisheye_polynomial` source. The unit-bound rerun records 209,665 valid rays at 640 x 480 and zero error over 128 nearest-integer-pixel pairs. `r32_target_ray_probe.py` then records raw depth `0.666854` in float32 scene units, a base point, and a 52.2 mm scorer-only diagnostic error. These are projection and unit-boundary results, not continuous-pixel accuracy, task geometry, or provider evidence.
- `g1_ik_adapter.py` rejects non-finite, out-of-envelope and negative-residual solver output before any envelope operation. Regression coverage now includes NaN, infinity, range and negative-residual cases.
- The RGB-D smoke records pointcloud availability and target-probe reasons. It does not use simulator truth to create a track or lease.

## Provider call ledger

Every future Skydive attempt is appended to `evidence/r32_skydive_call_log.jsonl` with an attempt id, UTC time, backend, frame digest, response status, latency, and command count. The first entry records only a login preparation failure. It is not a Skydive response.

## Acceptance boundary

This run demonstrates a reproducible sensor boundary, a corrected depth-unit binding, a verified projection-model layer, and a correct fail-closed task-geometry gate. It does not demonstrate target localization, an IK plan, a physical lift, or Skydive task competence. The next valid promotion requires a multi-point same-frame calibration target with continuous-pixel and RGB-D residuals, then a current-input provider proposal through `LeaseAuthority`, an independent kinematic checker, and a separate PhysX task score.

The R32-U2 result is archived at `evidence/r32_current_input_backend_audit/result.json` and is intentionally excluded from the visual and Skydive result claims.
