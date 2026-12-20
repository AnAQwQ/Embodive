"""Explicit local calibration bridge for an official Isaac render product.

The official helper currently rejects one G1 camera because the USD prim says
``pinhole`` while the same render product reports ``fisheyePolynomial``. This
module keeps that disagreement visible and creates a calibration record only
when the annotator supplies the complete fisheye parameter set. It never
silently treats a fisheye stream as pinhole.
"""
from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import numpy as np


class IsaacCalibrationError(ValueError):
    """Raised when a render-product calibration cannot be trusted."""


def _finite_array(value: Any, name: str) -> np.ndarray:
    array = np.asarray(value, dtype=float)
    if array.size == 0 or not np.isfinite(array).all():
        raise IsaacCalibrationError(f"{name} is empty or non-finite")
    return array


def _rigid_transform(camera_world: np.ndarray, base_world: np.ndarray,
                     camera_view_transform: Any) -> tuple[tuple[float, ...], ...]:
    camera_world = _finite_array(camera_world, "camera_world").reshape(4, 4)
    base_world = _finite_array(base_world, "base_world").reshape(4, 4)
    view = _finite_array(camera_view_transform, "cameraViewTransform").reshape(4, 4)
    rendered_world = np.linalg.inv(view.T)
    if not np.allclose(camera_world, rendered_world, atol=1e-5, rtol=0):
        raise IsaacCalibrationError("rendered camera pose differs from local camera pose")
    transform = np.linalg.inv(base_world) @ rendered_world @ np.diag([1.0, -1.0, -1.0, 1.0])
    if (not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1, atol=1e-5)):
        raise IsaacCalibrationError("non-rigid optical-to-base transform")
    return tuple(tuple(float(v) for v in row) for row in transform)


def build_local_render_calibration(*, camera_path: str, base_path: str,
                                   camera_prim_metadata: Mapping[str, Any],
                                   params: Mapping[str, Any],
                                   camera_world: Any, base_world: Any,
                                   rgb: Any, depth: Any, snapshot_id: str,
                                   min_depth_fraction: float = 0.01,
                                   depth_annotator: str = "unknown") -> dict[str, Any]:
    """Build a local calibration record from one same-render RGB-D bundle.

    The bridge has one intentional exception to the official helper's legacy
    metadata check. A prim with ``lens_model=pinhole`` may be paired with an
    annotator whose declared model is ``fisheyePolynomial``. In that case the
    result is explicitly marked ``fisheye_polynomial`` and carries every
    fisheye parameter. Downstream projection code must handle that model.
    """
    if not camera_path or not base_path or not snapshot_id:
        raise IsaacCalibrationError("camera, base and snapshot identities are required")
    image = np.asarray(rgb)
    depth_array = np.asarray(depth)
    if image.ndim < 2 or depth_array.ndim != 2 or tuple(image.shape[:2]) != tuple(depth_array.shape):
        raise IsaacCalibrationError("RGB/depth dimensions differ or sensor missing")
    # Replicator distance annotators encode infinity as zero. Count only
    # positive finite samples as usable depth.
    finite_fraction = float((np.isfinite(depth_array) & (depth_array > 1e-8)).mean())
    if finite_fraction < float(min_depth_fraction):
        raise IsaacCalibrationError("depth contains too few finite samples")
    resolution = params.get("renderProductResolution")
    if resolution is None or list(np.asarray(resolution).reshape(-1)) != [image.shape[1], image.shape[0]]:
        raise IsaacCalibrationError("render product resolution mismatch")
    transform = _rigid_transform(camera_world, base_world, params.get("cameraViewTransform"))
    prim_model = str(camera_prim_metadata.get("lens_model", "pinhole"))
    projection_type = str(camera_prim_metadata.get("camera_projection_type", "pinhole"))
    annotator_model = str(params.get("cameraModel", ""))
    if prim_model in {"", "pinhole"} and annotator_model == "pinhole":
        model = "pinhole"
    elif prim_model in {"", "pinhole"} and annotator_model in {"fisheyePolynomial", "fisheye_polynomial"}:
        required = (
            "cameraFisheyeNominalWidth", "cameraFisheyeNominalHeight",
            "cameraFisheyeOpticalCentre", "cameraFisheyeMaxFOV",
            "cameraFisheyePolynomial", "cameraFisheyeLensP", "cameraFisheyeLensS",
        )
        if any(key not in params for key in required):
            raise IsaacCalibrationError("fisheye render is missing explicit model parameters")
        for key in required:
            _finite_array(params[key], key)
        model = "fisheye_polynomial"
    else:
        raise IsaacCalibrationError(
            f"unsupported camera model pairing: prim={prim_model}, projection={projection_type}, "
            f"annotator={annotator_model}"
        )
    meters = float(np.asarray(params.get("metersPerSceneUnit", 1.0)).reshape(-1)[0])
    if not math.isfinite(meters) or meters <= 0:
        raise IsaacCalibrationError("invalid scene unit scale")
    # Replicator distance annotators are float32 metres.  Keep the scene scale
    # as a separate receipt, but do not multiply an already-metric AOV by
    # metersPerSceneUnit.  Hardware RGB-D millimetre conventions must not leak
    # into Isaac renders either.
    _metric_annotators = {"distance_to_image_plane", "distance_to_camera"}
    _is_metric_aov = str(depth_annotator) in _metric_annotators
    depth_scale_m = 1.0 if _is_metric_aov else meters
    depth_encoding = "float32_meters" if _is_metric_aov else "float32_scene_units_unclassified"
    depth_unit_source = (
        "isaac_replicator_distance_annotator_meters"
        if _is_metric_aov else "same_render_scene_scale_unclassified"
    )
    result: dict[str, Any] = {
        "available": True,
        "snapshot_id": snapshot_id,
        "camera_path": camera_path,
        "base_path": base_path,
        "source": "same-render camera params plus local pose check",
        "model": model,
        "projection_model": annotator_model,
        "width": int(image.shape[1]),
        "height": int(image.shape[0]),
        "frame": "base_link",
        "units": "m",
        "optical_to_frame": [list(row) for row in transform],
        "depth_kind": "distance_to_image_plane",
        "depth_scale_m": depth_scale_m,
        "meters_per_scene_unit": meters,
        "depth_encoding": depth_encoding,
        "depth_unit_source": depth_unit_source,
        "depth_annotator": str(depth_annotator),
        "depth_dtype": str(depth_array.dtype),
        "rgb_depth_aligned": True,
        "pose_checked_against_render": True,
        "depth_finite_fraction": finite_fraction,
        "camera_prim_metadata": dict(camera_prim_metadata),
    }
    if model == "pinhole":
        projection = _finite_array(params.get("cameraProjection"), "cameraProjection").reshape(4, 4).T
        width, height = image.shape[1], image.shape[0]
        result.update({
            "fx": float(projection[0, 0] * width / 2),
            "fy": float(projection[1, 1] * height / 2),
            "cx": float((1 - projection[0, 2]) * width / 2),
            "cy": float((1 + projection[1, 2]) * height / 2),
            "distortion": [0.0] * 8,
        })
    else:
        result.update({
            "fisheye_nominal_width": float(np.asarray(params["cameraFisheyeNominalWidth"]).reshape(-1)[0]),
            "fisheye_nominal_height": float(np.asarray(params["cameraFisheyeNominalHeight"]).reshape(-1)[0]),
            "fisheye_optical_centre": np.asarray(params["cameraFisheyeOpticalCentre"], dtype=float).reshape(-1).tolist(),
            "fisheye_max_fov": float(np.asarray(params["cameraFisheyeMaxFOV"]).reshape(-1)[0]),
            "fisheye_polynomial": np.asarray(params["cameraFisheyePolynomial"], dtype=float).reshape(-1).tolist(),
            "fisheye_lens_p": np.asarray(params["cameraFisheyeLensP"], dtype=float).reshape(-1).tolist(),
            "fisheye_lens_s": np.asarray(params["cameraFisheyeLensS"], dtype=float).reshape(-1).tolist(),
        })
    return result
