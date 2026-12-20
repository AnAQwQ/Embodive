# R32 vertical run

This run fixes the evidence boundary for the G1 remote-control path. The experiment used the official G1 scene and the native `Top_Camera` render product on xy. No historical action decision was replayed.

## Current result

| Layer | Result | Evidence |
| --- | --- | --- |
| Sensor | PASS at the sensor boundary | 320 x 240 RGB-D, finite depth fraction 0.155729, calibration bridge accepted `fisheyePolynomial` metadata |
| Target perception | HOLD | One current-frame red connected component, 34 px, bbox 5 x 7, depth-valid fraction 1.0, median depth 0.675955 m |
| Geometry | PROJECTION PASS / TASK HOLD | The official Replicator fisheye polynomial can build a digest-bound ray LUT and matches NVIDIA's installed forward helper on 128 integer-pixel samples. The scorer-only target cross-check still has 7.21 px residual, and nonzero legacy lens P/S metadata is not consumed by that helper |
| IK plan | NOT RUN | A fisheye pinhole fallback is forbidden and no trusted 3D ray LUT was available |
| Skydive | NOT CALLED | xy Freefall had no signed-in state. Login preparation stopped before any provider session or frame upload |
| Robot | 0 commands | No physical or simulated robot action was dispatched by this visual run |

The rendered target is scorer-only. Its USD path and placement are excluded from the provider boundary and the perception input. The 320 x 240 image and target probe are stored in `evidence/r32_top_target_pointcloud/`. A paired 640 x 480 render is stored in `evidence/r32_top_target_640/`. At the higher resolution the connected component grows to 146 px with a 10 x 15 bbox and 0.677887 m median depth, while the geometry gate remains HOLD because the fisheye ray LUT is still absent. This confirms that the first HOLD was not caused only by image resolution.

## Safety changes in this revision

- `vision_projection.py` rejects fisheye projection without a verified ray LUT and never falls back to pinhole.
- `vision_projection.py` now builds a digest-bound LUT from the installed Replicator backward polynomial, enforces a monotonic mapping and valid-ray mask, and records a verification digest. The effective forward optical mask is 180 degrees even though the metadata advertises 200 degrees.
- `plan_checker.py` binds frame, lease, target and calibration identities and fails closed when independent collision evidence is absent.
- `plan_checker.py` now has a separate `check_kinematic` boundary that reports `KINEMATIC_PASS` with `collision_status=UNKNOWN` only after finite joint, position, per-step delta, velocity, acceleration and stop-predicate checks.
- `current_input_backend.py` provides a history-free local test backend. It selects only from the current provider view, changes its proposal when the current track changes, and is explicitly labelled `local_deterministic`. It is a contract test double, never Skydive evidence.
- `r32_current_input_backend_audit.py` drives that adapter through the production mailbox contract. A late response from the older frame is discarded, the latest confirmed target becomes the proposal, and a tentative target is held. The trace records `backend_kind=local_deterministic`, `history_replay=false`, and zero robot commands.
- `r32_fisheye_projection_audit.py` cross-checks the LUT against the installed NVIDIA `project_fisheye_polynomial` source. It records 209,665 valid rays at 640 x 480, zero error over 128 nearest-integer-pixel pairs, the installed helper digest, and a scorer-only target residual of 7.21 px. This is a projection-model result, not continuous-pixel accuracy, task geometry, or provider evidence.
- `g1_ik_adapter.py` rejects non-finite, out-of-envelope and negative-residual solver output before any envelope operation. Regression coverage now includes NaN, infinity, range and negative-residual cases.
- The RGB-D smoke records pointcloud availability and target-probe reasons. It does not use simulator truth to create a track or lease.

## Provider call ledger

Every future Skydive attempt is appended to `evidence/r32_skydive_call_log.jsonl` with an attempt id, UTC time, backend, frame digest, response status, latency, and command count. The first entry records only a login preparation failure. It is not a Skydive response.

## Acceptance boundary

This run demonstrates a reproducible sensor boundary, a verified projection-model layer, and a correct fail-closed task-geometry gate. It does not demonstrate target localization, an IK plan, a physical lift, or Skydive task competence. The next valid promotion requires resolving the legacy lens metadata applicability and continuous-pixel residual against a same-frame target pixel/depth check, then a current-input provider proposal through `LeaseAuthority`, an independent kinematic checker, and a separate PhysX task score.

The R32-U2 result is archived at `evidence/r32_current_input_backend_audit/result.json` and is intentionally excluded from the visual and Skydive result claims.
