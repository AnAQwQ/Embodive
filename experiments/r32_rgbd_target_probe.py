"""Create a red-component RGB-D probe from one archived render.

The component is anonymous current-frame evidence.  It contains no USD path,
object pose, or simulator truth and never dispatches a provider call.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np


def largest_component(mask: np.ndarray) -> list[tuple[int, int]]:
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    best: list[tuple[int, int]] = []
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
        if len(component) > len(best):
            best = component
    return best


def main() -> dict:
    result_dir = Path(os.environ.get(
        "EMBODIVE_RESULT_DIR",
        "/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_top_target_640_unitfix",
    ))
    rgb = np.asarray(np.load(result_dir / "rgb.npy"))
    depth = np.asarray(np.load(result_dir / "depth.npy"), dtype=float)
    rgb3 = rgb[..., :3].astype(np.int16)
    # Keep the whole current frame.  A fixed lower-image mask would delete the
    # visible target in the Top_Camera render and would turn a detector prior
    # into an undocumented scene intervention.
    mask = ((rgb3[..., 0] - np.maximum(rgb3[..., 1], rgb3[..., 2]) >= 20)
            & np.isfinite(depth) & (depth > 1e-8))
    component = largest_component(mask)
    if len(component) < 5:
        raise RuntimeError("RGB-D probe found no sufficiently large component")
    ys = np.asarray([p[0] for p in component], dtype=np.int32)
    xs = np.asarray([p[1] for p in component], dtype=np.int32)
    probe = {
        "detector_kind": "rgbd_color_prototype",
        "input": "current_rgb_depth_only",
        "candidate_count": 1,
        "candidates": [{
            "area_px": int(len(component)),
            "bbox_xywh": [int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)],
            "centroid_px": [float(xs.mean()), float(ys.mean())],
            "depth_valid_fraction": float(np.isfinite(depth[ys, xs]).mean()),
            "depth_median_m": float(np.median(depth[ys, xs])),
        }],
        "provider_truth_inputs": False,
        "provider_calls": 0,
        "physical_robot_commands": 0,
    }
    probe["selected"] = probe["candidates"][0]
    probe["target_gate_status"] = "HOLD"
    probe["hold_reason"] = "diagnostic_probe_requires_geometry_gate"
    out = result_dir / "target_probe.json"
    out.write_text(json.dumps(probe, indent=2) + "\n")
    print(json.dumps(probe, indent=2))
    return probe


if __name__ == "__main__":
    raise SystemExit(0 if main()["candidate_count"] == 1 else 1)
