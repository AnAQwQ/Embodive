"""Offline four-marker RGB-D calibration diagnostic.

The render contains four tiny scorer-only markers placed at fixed camera-local
offsets.  This script sees only the saved RGB-D frame, detects anonymous red
components, and compares their measured centroids/depths with the scorer-only
centres after the frame is frozen.  It never sends truth to a provider, grants
a lease, calls IK, or emits a robot command.  The result is a diagnostic screen
for target-point semantics and residual shape, not a calibrated model.
"""
from __future__ import annotations

import ast
import hashlib
import json
import os
import types
from pathlib import Path

import numpy as np

from embodive.vision_projection import build_fisheye_ray_lut, unproject_pixel_depth


def components(mask: np.ndarray, minimum_area: int = 5) -> list[list[tuple[int, int]]]:
    """Return 4-connected components without using scene truth."""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    output: list[list[tuple[int, int]]] = []
    for y, x in zip(*np.where(mask)):
        if seen[y, x]:
            continue
        stack = [(int(y), int(x))]
        seen[y, x] = True
        component: list[tuple[int, int]] = []
        while stack:
            yy, xx = stack.pop()
            component.append((yy, xx))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = yy + dy, xx + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(component) >= minimum_area:
            output.append(component)
    return output


def _official_projector() -> tuple[object, str]:
    """Load only NVIDIA's pure projection function, without starting Kit."""
    source_path = Path(
        "/home/xy/Skydive/G1-GenieSim/.kit/lib/python3.12/site-packages/"
        "isaacsim/exts/isaacsim.replicator.writers/isaacsim/replicator/writers/"
        "scripts/utils.py"
    )
    tree = ast.parse(source_path.read_text(encoding="utf-8"))
    wanted = {
        node.name: node for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name in {"invert_fisheye_polynomial", "project_fisheye_polynomial"}
    }
    if not {"invert_fisheye_polynomial", "project_fisheye_polynomial"}.issubset(wanted):
        raise RuntimeError("official fisheye projector is unavailable")
    namespace = {"np": np, "carb": types.SimpleNamespace(log_warn=lambda *_a, **_k: None)}
    exec(compile(ast.Module(body=[wanted["invert_fisheye_polynomial"],
                                 wanted["project_fisheye_polynomial"]], type_ignores=[]),
                 str(source_path), "exec"), namespace)
    return namespace["project_fisheye_polynomial"], hashlib.sha256(source_path.read_bytes()).hexdigest()


def _project(point_base: np.ndarray, calibration: dict, transform: np.ndarray, projector: object) -> np.ndarray:
    optical = np.linalg.inv(transform) @ np.r_[point_base, 1.0]
    return np.asarray(projector(
        np.array([optical[0], -optical[1], -optical[2], 1.0]),
        {
            "cameraFisheyePolynomial": calibration["fisheye_polynomial"],
            "cameraFisheyeOpticalCentre": calibration["fisheye_optical_centre"],
            "cameraFisheyeNominalWidth": calibration["fisheye_nominal_width"],
            "cameraFisheyeNominalHeight": calibration["fisheye_nominal_height"],
            "renderProductResolution": [calibration["width"], calibration["height"]],
        },
    ), dtype=float)


def main() -> dict:
    result_dir = Path(os.environ.get(
        "EMBODIVE_RESULT_DIR",
        "/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_quad_calibration_v1",
    ))
    summary = json.loads((result_dir / "summary.json").read_text(encoding="utf-8"))
    calibration = json.loads((result_dir / "calibration.json").read_text(encoding="utf-8"))["cam"]
    rgb = np.asarray(np.load(result_dir / "rgb.npy"))
    depth = np.asarray(np.load(result_dir / "depth.npy"), dtype=float)
    fixtures = list(summary.get("visible_target_fixtures") or [])
    if len(fixtures) != 4:
        raise RuntimeError(f"expected four scorer-only fixtures, got {len(fixtures)}")
    if rgb.ndim != 3 or rgb.shape[:2] != depth.shape:
        raise RuntimeError("RGB-D shape mismatch")
    rgb3 = rgb[..., :3].astype(np.int16)
    positive_depth = np.isfinite(depth) & (depth > 1e-8)
    mask = (rgb3[..., 0] - np.maximum(rgb3[..., 1], rgb3[..., 2]) >= 20) & positive_depth
    detected = []
    for component in components(mask):
        ys = np.asarray([p[0] for p in component], dtype=np.int32)
        xs = np.asarray([p[1] for p in component], dtype=np.int32)
        detected.append({
            "area_px": int(len(component)),
            "bbox_xywh": [int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)],
            "centroid_px": [float(xs.mean()), float(ys.mean())],
            "pixels": (ys, xs),
        })
    projector, helper_sha = _official_projector()
    transform = np.asarray(calibration["optical_to_frame"], dtype=float)
    lut = build_fisheye_ray_lut(
        calibration,
        source="isaacsim.replicator.writers.utils.project_fisheye_polynomial",
    )
    # Assignment is offline scorer-only nearest projected position.  The
    # detected RGB-D components remain anonymous to the runtime boundary.
    projected = [_project(np.asarray(item["center_m"], dtype=float), calibration, transform, projector)
                 for item in fixtures]
    remaining = set(range(len(detected)))
    assignment_max_px = 12.0
    rows = []
    for fixture, expected_px in zip(fixtures, projected):
        distances = {
            i: float(np.linalg.norm(np.asarray(detected[i]["centroid_px"]) - expected_px))
            for i in remaining
        }
        index = min(distances, key=distances.get)
        if distances[index] > assignment_max_px:
            raise RuntimeError(
                f"marker assignment exceeds frozen threshold: {distances[index]:.3f}px"
            )
        remaining.remove(index)
        item = detected[index]
        ys, xs = item.pop("pixels")
        samples = depth[ys, xs]
        finite = samples[np.isfinite(samples) & (samples > 1e-8)]
        if not finite.size:
            raise RuntimeError("marker component has no positive depth")
        centroid = np.asarray(item["centroid_px"], dtype=float)
        raw_depth = float(np.median(finite))
        optical = np.asarray(unproject_pixel_depth(
            centroid[0], centroid[1], raw_depth, calibration, ray_lut=lut), dtype=float)
        base = (transform @ np.r_[optical, 1.0])[:3]
        truth = np.asarray(fixture["center_m"], dtype=float)
        rows.append({
            "fixture_path": fixture["path"],
            "observed": item,
            "raw_depth_annotator_units": raw_depth,
            "depth_valid_fraction": float((np.isfinite(samples) & (samples > 1e-8)).mean()),
            "predicted_pixel_offline": expected_px.tolist(),
            "observed_centroid_pixel": centroid.tolist(),
            "pixel_residual_px": float(np.linalg.norm(expected_px - centroid)),
            "optical_point_m": optical.tolist(),
            "base_point_m": base.tolist(),
            "scorer_only_center_m": truth.tolist(),
            "base_residual_m": float(np.linalg.norm(base - truth)),
        })
    rows.sort(key=lambda row: row["fixture_path"])
    result = {
        "audit": "r32_quad_calibration_probe",
        "claim_boundary": "same_frame_four_marker_diagnostic / task_geometry_hold",
        "run_tag": result_dir.name,
        "calibration_snapshot_id": calibration["snapshot_id"],
        "lut_verification_digest": lut.verification_digest,
        "resolution": [int(calibration["width"]), int(calibration["height"])],
        "official_helper_sha256": helper_sha,
        "assignment": "offline_scorer_only_nearest_projected_pixel",
        "marker_count_expected": 4,
        "marker_count_observed": len(rows),
        "detected_component_count": len(detected),
        "assignment_max_px": assignment_max_px,
        "frame_digest": summary.get("frame_digest"),
        "rgb_sha256": hashlib.sha256((result_dir / "rgb.npy").read_bytes()).hexdigest(),
        "depth_sha256": hashlib.sha256((result_dir / "depth.npy").read_bytes()).hexdigest(),
        "calibration_sha256": hashlib.sha256((result_dir / "calibration.json").read_bytes()).hexdigest(),
        "markers": rows,
        "pixel_residual_max_px": max(row["pixel_residual_px"] for row in rows),
        "pixel_residual_rms_px": float(np.sqrt(np.mean([row["pixel_residual_px"] ** 2 for row in rows]))),
        "base_residual_max_m": max(row["base_residual_m"] for row in rows),
        "base_residual_rms_m": float(np.sqrt(np.mean([row["base_residual_m"] ** 2 for row in rows]))),
        "task_geometry_verified": False,
        "provider_truth_inputs": False,
        "provider_calls": 0,
        "lease_issued": 0,
        "ik_calls": 0,
        "physical_robot_commands": 0,
        "skydive_called": False,
        "warning": "Diagnostic only. Four same-frame markers screen residual shape but do not identify pose, lens, RGB-D registration, or depth-unit root cause. No fitting or task promotion was performed.",
    }
    out = Path("results") / "r32_quad_calibration_probe.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["task_geometry_verified"] is False else 1)
