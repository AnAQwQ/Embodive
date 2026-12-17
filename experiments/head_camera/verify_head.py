"""Post-capture checks for native_probe.py. No control or inference.

Run with python -B verify_head.py <capture directory> <input plan.json>.
These are layout-specific visibility checks, not perception or control input.
"""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(out, plan_file):
    s = json.loads((out/"summary.json").read_text())
    assert s["success"] and not (out/"error.txt").exists()
    assert s["plan_sha256"] == digest(plan_file)
    for name, expected in s["files"].items():
        assert digest(out/name) == expected
    rgba = np.array(Image.open(out/"head.png"))
    assert rgba.shape == (800,1280,3) and rgba.dtype == np.uint8
    assert hashlib.sha256(rgba.tobytes()).hexdigest() == s["stats"]["rgb_sha256"]
    depth = np.load(out/"depth_m.npy", allow_pickle=False)
    assert depth.shape == rgba.shape[:2] and depth.dtype.kind == 'f'
    assert s["stats"]["valid_depth_pixels"] == np.count_nonzero(
        np.isfinite(depth) & (depth > .01) & (depth < 5.))
    for cap in s["captures"]:
        for key in ("physics_s", "physics_steps", "timeline_s"):
            assert cap["before"][key] == cap["after"][key] == s["clock"][key]

    # CameraParams supplies a linear projection. Verify local depth support
    # at nominal fixture centers, without assuming lens distortion is absent.
    T = np.linalg.inv(np.array(s["T_world_cv"]))
    K = np.array(s["K_linear"])
    p = json.loads(plan_file.read_text())
    pts = [(j["source"], p["size_m"][2]) for j in p["jobs"]]
    pts += [(b, .005) for b in p["bin_centers"]]
    rois = []
    for (x,y), h in pts:
        x_cam, y_cam, z, _ = T @ [x, y, p["deck_z"]+h, 1.]
        u,v,_ = K @ [x_cam/z,y_cam/z,1.]
        i,j = int(u),int(v)
        region = np.s_[j-11:j+12,i-11:i+12]
        rgb = np.median(rgba[region],axis=(0,1)).astype(int)
        distances = depth[region]
        assert distances.shape == (23,23)
        depth_m = float(np.median(distances))
        rois.append(dict(kind="block" if h>.005 else "bin",uv=[i,j],rgb=rgb.tolist(),
                         median_depth_m=round(depth_m,5),
                         median_depth_delta_mm=round((depth_m-z)*1000,2),
                         support=round(float(np.mean(abs(distances-z)<.009)),3)))
    rois.sort(key=lambda roi:(roi["kind"]!="block",roi["uv"][0]))
    for roi in rois:
        assert roi["support"]>.95, roi
    return dict(files_verified=True,paused_capture_verified=True,layout_check_only=True,
                order="left to right, blocks then bins",rows=rois)


if __name__ == "__main__":
    print(json.dumps(verify(Path(sys.argv[1]),Path(sys.argv[2])),indent=2))
