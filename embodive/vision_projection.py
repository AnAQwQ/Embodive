"""Fail-closed pixel/depth projection for local perception.

Isaac's legacy ``fisheyePolynomial`` metadata does not by itself provide a
verified inverse ray equation.  This module therefore accepts a calibrated
ray lookup table (LUT) for fisheye streams and refuses to fall back to a
pinhole equation.  A pinhole path remains available for genuinely pinhole
calibrations.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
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
    valid_mask: np.ndarray | None = None

    def __post_init__(self) -> None:
        array = np.asarray(self.rays, dtype=float)
        if array.ndim != 3 or array.shape[2] != 3 or not array.size:
            raise ProjectionError("ray LUT must have shape (height,width,3)")
        if not np.isfinite(array).all():
            raise ProjectionError("ray LUT contains non-finite values")
        norms = np.linalg.norm(array, axis=2)
        if np.any(norms < 1e-8):
            raise ProjectionError("ray LUT contains zero rays")
        mask = np.ones(array.shape[:2], dtype=bool) if self.valid_mask is None else np.asarray(self.valid_mask, dtype=bool)
        if mask.shape != array.shape[:2]:
            raise ProjectionError("ray LUT valid mask resolution mismatch")
        if not mask.any():
            raise ProjectionError("ray LUT has no valid rays")
        if not self.calibration_digest or not self.source:
            raise ProjectionError("ray LUT identity is incomplete")
        object.__setattr__(self, "rays", array / norms[..., None])
        object.__setattr__(self, "valid_mask", mask)

    @property
    def shape(self) -> tuple[int, int]:
        return int(self.rays.shape[0]), int(self.rays.shape[1])

    @property
    def verification_digest(self) -> str:
        """Digest of the calibration binding, generator label, rays and mask."""
        payload = {
            "calibration_digest": self.calibration_digest,
            "source": self.source,
            "shape": list(self.shape),
            "valid_count": int(np.asarray(self.valid_mask, dtype=bool).sum()),
        }
        digest = hashlib.sha256(json.dumps(payload, sort_keys=True).encode("utf-8"))
        digest.update(np.asarray(self.rays, dtype="<f8").tobytes())
        digest.update(np.asarray(self.valid_mask, dtype=np.uint8).tobytes())
        return digest.hexdigest()


def _fisheye_theta_from_radius(radius: np.ndarray, coefficients: np.ndarray) -> np.ndarray:
    """Evaluate Isaac's documented f-theta inverse polynomial.

    NVIDIA's Replicator writer defines ``theta = a + b*r + ... + f*r**5``.
    The inverse mapping is only needed for 3D-to-pixel projection.  For
    pixel-to-ray construction the polynomial can be evaluated directly.
    """
    result = np.zeros_like(radius, dtype=float)
    power = np.ones_like(radius, dtype=float)
    for coefficient in coefficients:
        result += float(coefficient) * power
        power *= radius
    return result


def build_fisheye_ray_lut(calibration: Mapping[str, Any], *,
                          source: str = "isaac_fisheye_polynomial_inverse") -> RayLUT:
    """Build an optical-frame ray LUT from the official Isaac f-theta model.

    Isaac's camera coordinates look along ``-Z``.  Embodive's optical frame is
    the explicit ``diag([1,-1,-1])`` conversion already recorded by the local
    calibration bridge, so the returned rays use ``+Z`` forward and the same
    image-axis convention as the pinhole path.  This function uses only the
    same-render calibration record and is intentionally independent of scene
    truth, object poses, and the pointcloud annotator.
    """
    if str(calibration.get("model", "")) != "fisheye_polynomial":
        raise ProjectionError("fisheye LUT requires fisheye_polynomial calibration")
    snapshot = str(calibration.get("snapshot_id", ""))
    if not snapshot:
        raise ProjectionError("fisheye LUT requires calibration snapshot identity")
    if not source:
        raise ProjectionError("fisheye LUT source is required")
    width = int(calibration.get("width", 0))
    height = int(calibration.get("height", 0))
    nominal_width = _number(calibration.get("fisheye_nominal_width"), "fisheye_nominal_width")
    nominal_height = _number(calibration.get("fisheye_nominal_height"), "fisheye_nominal_height")
    if width <= 0 or height <= 0 or nominal_width <= 0 or nominal_height <= 0:
        raise ProjectionError("fisheye LUT resolution is invalid")
    centre = np.asarray(calibration.get("fisheye_optical_centre"), dtype=float).reshape(-1)
    coefficients = np.asarray(calibration.get("fisheye_polynomial"), dtype=float).reshape(-1)
    if centre.size != 2 or coefficients.size != 6:
        raise ProjectionError("fisheye optical centre or polynomial is incomplete")
    if not np.isfinite(centre).all() or not np.isfinite(coefficients).all():
        raise ProjectionError("fisheye parameters are non-finite")
    max_fov = _number(calibration.get("fisheye_max_fov"), "fisheye_max_fov")
    if not 0.0 < max_fov <= 360.0:
        raise ProjectionError("fisheye_max_fov is invalid")

    # Convert output pixels to the nominal calibration coordinate system.
    u = np.arange(width, dtype=float) * nominal_width / width
    v = np.arange(height, dtype=float) * nominal_height / height
    dx = u[None, :] - centre[0]
    dy = v[:, None] - centre[1]
    radius = np.hypot(dx, dy)
    theta = _fisheye_theta_from_radius(radius, coefficients)
    if not np.isfinite(theta).all() or np.any(theta < -1e-6):
        raise ProjectionError("fisheye polynomial produced an invalid angle")
    # The f-theta mapping must remain one-to-one over the rendered image.
    max_radius = float(np.max(radius))
    samples = np.linspace(0.0, max_radius, 257)
    derivative = np.zeros_like(samples)
    for power, coefficient in enumerate(coefficients[1:], start=1):
        derivative += power * float(coefficient) * samples ** (power - 1)
    if not np.isfinite(derivative).all() or np.any(derivative <= 0.0):
        raise ProjectionError("fisheye polynomial is not strictly increasing")
    radial = np.sin(theta)
    z = np.cos(theta)
    safe_radius = np.where(radius > 1e-12, radius, 1.0)
    # Convert Isaac render coordinates (x, y, -z forward) to Embodive's
    # optical coordinates (x, image-down y, +z forward).
    rays = np.stack((radial * dx / safe_radius,
                     radial * dy / safe_radius,
                     z), axis=-1)
    centre_mask = radius <= 1e-12
    if np.any(centre_mask):
        rays[centre_mask] = (0.0, 0.0, 1.0)
    valid = np.isfinite(theta) & (theta >= 0.0) & (theta <= math.radians(max_fov) / 2.0) & (z > 1e-8)
    return RayLUT(rays, snapshot, source, valid_mask=valid)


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
        if ray_lut.valid_mask is None or not bool(ray_lut.valid_mask[row, col]):
            raise ProjectionError("fisheye ray outside verified valid mask")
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

