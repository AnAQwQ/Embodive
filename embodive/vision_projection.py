"""Fail-closed pixel/depth projection for local perception.

Isaac's legacy ``fisheyePolynomial`` metadata does not by itself provide a
verified inverse ray equation.  This module therefore accepts a calibrated
ray lookup table (LUT) for fisheye streams and refuses to fall back to a
pinhole equation.  A pinhole path remains available for genuinely pinhole
calibrations.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Optional, Tuple

import numpy as np


class ProjectionError(ValueError):
    """Raised when a pixel cannot be projected with trusted calibration."""


@dataclass(frozen=True, slots=True)
class RayLUT:
    """Per-pixel camera rays produced by a separately verified calibration job."""

    rays: np.ndarray
    calibration_digest: str
    source: str = "calibrated_ray_lut"

    def __post_init__(self) -> None:
        array = np.asarray(self.rays, dtype=float)
        if array.ndim != 3 or array.shape[2] != 3 or not array.size:
            raise ProjectionError("ray LUT must have shape (height,width,3)")
        if not np.isfinite(array).all():
            raise ProjectionError("ray LUT contains non-finite values")
        norms = np.linalg.norm(array, axis=2)
        if np.any(norms < 1e-8):
            raise ProjectionError("ray LUT contains zero rays")
        if not self.calibration_digest or not self.source:
            raise ProjectionError("ray LUT identity is incomplete")
        object.__setattr__(self, "rays", array / norms[..., None])

    @property
    def shape(self) -> tuple[int, int]:
        return int(self.rays.shape[0]), int(self.rays.shape[1])


def _number(value: Any, name: str) -> float:
    try:
        output = float(value)
    except (TypeError, ValueError):
        raise ProjectionError(f"{name} is not numeric") from None
    if not math.isfinite(output):
        raise ProjectionError(f"{name} is non-finite")
    return output


def _pixel_depth_m(depth_value: Any, calibration: Mapping[str, Any]) -> float:
    value = _number(depth_value, "depth")
    scale = _number(calibration.get("depth_scale_m", 1.0), "depth_scale_m")
    if scale <= 0:
        raise ProjectionError("depth_scale_m must be positive")
    depth_m = value * scale
    if depth_m <= 0:
        raise ProjectionError("depth must be positive")
    return depth_m


def pixel_to_ray(u: float, v: float, calibration: Mapping[str, Any],
                 *, ray_lut: Optional[RayLUT] = None) -> tuple[float, float, float]:
    """Return a unit optical ray for one image pixel.

    ``fisheye_polynomial`` requires a LUT whose digest equals the calibration
    snapshot.  No polynomial-to-pinhole approximation is performed here.
    """
    width = int(calibration.get("width", 0))
    height = int(calibration.get("height", 0))
    if width <= 0 or height <= 0:
        raise ProjectionError("calibration resolution missing")
    x, y = _number(u, "u"), _number(v, "v")
    if not (0 <= x < width and 0 <= y < height):
        raise ProjectionError("pixel outside calibrated image")
    model = str(calibration.get("model", ""))
    if model == "fisheye_polynomial":
        expected = str(calibration.get("snapshot_id", ""))
        if ray_lut is None:
            raise ProjectionError("fisheye_ray_lut_required")
        if expected and ray_lut.calibration_digest != expected:
            raise ProjectionError("fisheye_lut_calibration_mismatch")
        row, col = int(round(y)), int(round(x))
        rays = ray_lut.rays
        if rays.shape[:2] != (height, width):
            raise ProjectionError("fisheye LUT resolution mismatch")
        ray = rays[row, col]
        if ray[2] <= 1e-8:
            raise ProjectionError("fisheye ray points away from optical axis")
        return tuple(float(item) for item in ray)
    if model != "pinhole":
        raise ProjectionError(f"unsupported_projection_model:{model}")
    fx, fy = _number(calibration.get("fx"), "fx"), _number(calibration.get("fy"), "fy")
    cx, cy = _number(calibration.get("cx"), "cx"), _number(calibration.get("cy"), "cy")
    if fx <= 0 or fy <= 0:
        raise ProjectionError("pinhole focal lengths must be positive")
    ray = np.array([(x - cx) / fx, (y - cy) / fy, 1.0], dtype=float)
    ray /= np.linalg.norm(ray)
    return tuple(float(item) for item in ray)


def unproject_pixel_depth(u: float, v: float, depth_value: Any,
                          calibration: Mapping[str, Any], *,
                          ray_lut: Optional[RayLUT] = None) -> tuple[float, float, float]:
    """Convert one aligned pixel/depth sample to metres in optical coordinates."""
    ray = np.asarray(pixel_to_ray(u, v, calibration, ray_lut=ray_lut), dtype=float)
    depth_m = _pixel_depth_m(depth_value, calibration)
    kind = str(calibration.get("depth_kind", ""))
    if kind == "distance_to_camera":
        point = ray * depth_m
    elif kind == "distance_to_image_plane":
        if ray[2] <= 1e-8:
            raise ProjectionError("ray has no positive image-plane component")
        point = ray * (depth_m / ray[2])
    else:
        raise ProjectionError(f"unsupported_depth_kind:{kind}")
    if not np.isfinite(point).all():
        raise ProjectionError("unprojected point is non-finite")
    return tuple(float(item) for item in point)

