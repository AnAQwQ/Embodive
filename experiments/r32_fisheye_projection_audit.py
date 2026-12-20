"""Cross-check the Embodive fisheye inverse against NVIDIA's forward helper.

The result verifies a projection model and its coordinate convention only.  It
does not verify a scene target, camera-to-object geometry, IK, or a task score.
"""
from __future__ import annotations

import hashlib
import json
import ast
import os
import types
from pathlib import Path

import numpy as np

from embodive.vision_projection import build_fisheye_ray_lut, pixel_to_ray


def main() -> dict:
    calibration_path = Path(
        __import__("os").environ.get(
            "EMBODIVE_CALIBRATION_PATH",
            "/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_top_target_640/calibration.json",
        )
    )
    calibration = json.loads(calibration_path.read_text(encoding="utf-8"))["cam"]
    lut = build_fisheye_ray_lut(
        calibration,
        source="isaacsim.replicator.writers.utils.project_fisheye_polynomial",
    )

    # Load only the two projection functions from the installed NVIDIA source.
    # Importing the whole IsaacSim package would start Kit and is unnecessary
    # for this pure numerical audit.
    source_path = Path(
        "/home/xy/Skydive/G1-GenieSim/.kit/lib/python3.12/site-packages/"
        "isaacsim/exts/isaacsim.replicator.writers/isaacsim/replicator/writers/scripts/utils.py"
    )
    source_tree = ast.parse(source_path.read_text(encoding="utf-8"))
    wanted = {
        node.name: node for node in source_tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name in {"project_fisheye_polynomial", "invert_fisheye_polynomial"}
    }
    namespace = {"np": np, "carb": types.SimpleNamespace(log_warn=lambda *_a, **_k: None)}
    exec(compile(ast.Module(body=[wanted["invert_fisheye_polynomial"],
                                 wanted["project_fisheye_polynomial"]], type_ignores=[]),
                 str(source_path), "exec"), namespace)
    project_fisheye_polynomial = namespace["project_fisheye_polynomial"]

    valid = np.argwhere(lut.valid_mask)
    if not len(valid):
        raise RuntimeError("fisheye LUT has no valid pixels")
    indices = np.linspace(0, len(valid) - 1, min(128, len(valid)), dtype=int)
    errors = []
    for row, col in valid[indices]:
        u, v = int(col), int(row)
        ray = np.asarray(pixel_to_ray(u, v, calibration, ray_lut=lut), dtype=float)
        # NVIDIA's camera coordinates use -Z forward and the calibration bridge
        # records the explicit [1,-1,-1] optical conversion.
        render_ray = np.array([ray[0], -ray[1], -ray[2], 1.0], dtype=float)
        projected = project_fisheye_polynomial(
            render_ray,
            {
                "cameraFisheyePolynomial": calibration["fisheye_polynomial"],
                "cameraFisheyeOpticalCentre": calibration["fisheye_optical_centre"],
                "cameraFisheyeNominalWidth": calibration["fisheye_nominal_width"],
                "cameraFisheyeNominalHeight": calibration["fisheye_nominal_height"],
                "renderProductResolution": [calibration["width"], calibration["height"]],
            },
        )
        errors.append(float(np.hypot(projected[0] - u, projected[1] - v)))
    errors_array = np.asarray(errors, dtype=float)
    source_digest = hashlib.sha256(source_path.read_bytes()).hexdigest() if source_path.exists() else None
    lens_p = np.asarray(calibration.get("fisheye_lens_p", []), dtype=float)
    lens_s = np.asarray(calibration.get("fisheye_lens_s", []), dtype=float)
    # Optional scorer-only calibration cross-check.  These files are never
    # passed to the provider view and cannot create a lease or a command.
    result_dir = calibration_path.parent
    scorer_crosscheck = {"available": False, "used_for_provider": False}
    summary_path = result_dir / "summary.json"
    probe_path = result_dir / "target_probe.json"
    if summary_path.exists() and probe_path.exists():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        probe = json.loads(probe_path.read_text(encoding="utf-8"))
        fixture = summary.get("visible_target_fixture")
        selected = probe.get("selected")
        transform = np.asarray(calibration.get("optical_to_frame"), dtype=float)
        if fixture and selected and transform.shape == (4, 4):
            base_point = np.asarray(fixture["center_m"], dtype=float)
            optical = np.linalg.inv(transform) @ np.r_[base_point, 1.0]
            projected = project_fisheye_polynomial(
                np.array([optical[0], -optical[1], -optical[2], 1.0]),
                {
                    "cameraFisheyePolynomial": calibration["fisheye_polynomial"],
                    "cameraFisheyeOpticalCentre": calibration["fisheye_optical_centre"],
                    "cameraFisheyeNominalWidth": calibration["fisheye_nominal_width"],
                    "cameraFisheyeNominalHeight": calibration["fisheye_nominal_height"],
                    "renderProductResolution": [calibration["width"], calibration["height"]],
                },
            )
            observed = np.asarray(selected["centroid_px"], dtype=float)
            scorer_crosscheck = {
                "available": True,
                "used_for_provider": False,
                "projected_pixel": [int(projected[0]), int(projected[1])],
                "observed_centroid_pixel": observed.tolist(),
                "pixel_error": float(np.linalg.norm(np.asarray(projected, dtype=float) - observed)),
                "fixture_optical_m": optical[:3].tolist(),
            }
    result = {
        "audit": "r32_fisheye_projection",
        "claim_boundary": "projection_model_verified / task_geometry_hold",
        "projection_model_verified": bool(float(errors_array.max(initial=0.0)) <= 1.0),
        "task_geometry_verified": False,
        "geometry_status": "HOLD",
        "calibration_snapshot_id": calibration["snapshot_id"],
        "calibration_resolution": [calibration["width"], calibration["height"]],
        "valid_ray_count": int(lut.valid_mask.sum()),
        "valid_ray_fraction": float(lut.valid_mask.mean()),
        "sample_count": int(len(errors)),
        "max_roundtrip_pixel_error": float(errors_array.max(initial=0.0)),
        "p95_roundtrip_pixel_error": float(np.percentile(errors_array, 95)) if len(errors) else None,
        "verification_digest": lut.verification_digest,
        "official_helper_sha256": source_digest,
        "source_parameter_convention": "replicator_backward_observed_radius_to_angle",
        "metadata_fov_deg": float(calibration["fisheye_max_fov"]),
        "local_positive_z_mask_fov_deg": 180.0,
        "lut_sampling_mode": "nearest_integer_pixel",
        "lens_p_nonzero": bool(lens_p.size and np.any(np.abs(lens_p) > 1e-12)),
        "lens_s_nonzero": bool(lens_s.size and np.any(np.abs(lens_s) > 1e-12)),
        "unmodeled_lens_distortion": bool(
            (lens_p.size and np.any(np.abs(lens_p) > 1e-12))
            or (lens_s.size and np.any(np.abs(lens_s) > 1e-12))
        ),
        "scorer_only_crosscheck": scorer_crosscheck,
        "coordinate_convention": "Isaac render [x,y,-z] -> Embodive optical [x,-y,+z]",
        "provider_truth_inputs": False,
        "skydive_called": False,
        "physical_robot_commands": 0,
        "warning": "Projection-only audit. Legacy lens P/S metadata is not consumed by the installed fisheyePolynomial helper, and continuous-pixel residuals remain unresolved; no target ray, IK, provider, or task success claim.",
    }
    out = Path("results") / "r32_fisheye_projection_audit.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["projection_model_verified"] else 1)
