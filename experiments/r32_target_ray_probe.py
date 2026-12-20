"""Probe one RGB-D target ray without granting it task authority.

This consumes an archived current-frame candidate and the digest-bound
projection LUT.  It is a diagnostic bridge only.  The output never becomes a
provider view, lease, IK input, or robot command.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np

from embodive.vision_projection import build_fisheye_ray_lut, unproject_pixel_depth


def main() -> dict:
    result_dir = Path(os.environ.get(
        "EMBODIVE_RESULT_DIR",
        "/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_top_target_640",
    ))
    calibration = json.loads((result_dir / "calibration.json").read_text())["cam"]
    required_units = ("depth_scale_m", "depth_encoding", "depth_unit_source",
                      "depth_annotator", "depth_dtype", "meters_per_scene_unit")
    missing_units = [key for key in required_units if key not in calibration]
    if missing_units:
        raise RuntimeError(f"stale calibration missing depth-unit receipt: {missing_units}")
    probe = json.loads((result_dir / "target_probe.json").read_text())
    summary = json.loads((result_dir / "summary.json").read_text())
    selected = probe.get("selected")
    if not selected:
        raise RuntimeError("target probe has no selected current-frame candidate")
    rgbd_depth = np.asarray(np.load(result_dir / "depth.npy"), dtype=float)
    u, v = selected["centroid_px"]
    col, row = int(round(u)), int(round(v))
    raw_depth = float(rgbd_depth[row, col])
    finite_depth = rgbd_depth[np.isfinite(rgbd_depth) & (rgbd_depth > 1e-8)]
    if not finite_depth.size or raw_depth <= 0:
        raise RuntimeError("current RGB-D depth is invalid")
    lut = build_fisheye_ray_lut(
        calibration,
        source="isaacsim.replicator.writers.utils.project_fisheye_polynomial",
    )
    optical = np.asarray(unproject_pixel_depth(u, v, raw_depth, calibration, ray_lut=lut))
    transform = np.asarray(calibration["optical_to_frame"], dtype=float)
    base = (transform @ np.r_[optical, 1.0])[:3]
    fixture = summary.get("visible_target_fixture")
    scorer_crosscheck = {"available": False, "used_for_provider": False}
    if fixture:
        truth = np.asarray(fixture["center_m"], dtype=float)
        scorer_crosscheck = {
            "available": True,
            "used_for_provider": False,
            "fixture_base_m": truth.tolist(),
            "probe_base_m": base.tolist(),
            "base_error_m": float(np.linalg.norm(base - truth)),
        }
    result = {
        "audit": "r32_target_ray_probe",
        "claim_boundary": "diagnostic_current_rgbd_ray / task_geometry_hold",
        "calibration_snapshot_id": calibration["snapshot_id"],
        "pixel_centroid": [float(u), float(v)],
        "lookup_pixel_nearest": [col, row],
        "raw_depth_annotator_units": raw_depth,
        "raw_depth_finite_min": float(finite_depth.min()),
        "raw_depth_finite_median": float(np.median(finite_depth)),
        "raw_depth_finite_max": float(finite_depth.max()),
        "scaled_depth_m": raw_depth * float(calibration["depth_scale_m"]),
        "depth_scale_m": float(calibration["depth_scale_m"]),
        "meters_per_scene_unit": float(calibration["meters_per_scene_unit"]),
        "depth_encoding": calibration.get("depth_encoding", "unspecified"),
        "depth_kind": calibration["depth_kind"],
        "optical_point_m": optical.tolist(),
        "base_point_m": base.tolist(),
        "lut_verification_digest": lut.verification_digest,
        "scorer_only_crosscheck": scorer_crosscheck,
        "task_geometry_verified": False,
        "provider_truth_inputs": False,
        "provider_calls": 0,
        "lease_issued": 0,
        "ik_calls": 0,
        "physical_robot_commands": 0,
        "skydive_called": False,
        "warning": "Diagnostic point only. Nearest-pixel sampling and unresolved continuous/lens residuals keep task geometry HOLD.",
    }
    out = Path("results") / "r32_target_ray_probe.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["task_geometry_verified"] is False else 1)
