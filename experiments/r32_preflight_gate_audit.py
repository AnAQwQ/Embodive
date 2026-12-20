"""Verify the pre-request remote-control gate on one official RGB-D packet."""
from __future__ import annotations

import hashlib
import json
import os
from dataclasses import replace
from pathlib import Path

import numpy as np

from embodive.isaac_rgbd_adapter import sensor_frame_from_render_bundle
from embodive.lease_authority import ObservationAuthority
from experiments.r32_real_rgbd_mailbox_loop import _track_from_rgbd

ROOT = Path(__file__).resolve().parents[1]
CAPTURE = Path(os.environ.get(
    "EMBODIVE_CAPTURE_DIR",
    str(ROOT / "results" / "isaac" / "embodive_r32_right_approach_20261220_0742")))


def digest(value) -> str:
    return hashlib.sha256(json.dumps(value, sort_keys=True, default=str).encode()).hexdigest()


def main() -> dict:
    rgb = np.load(CAPTURE / "rgb.npy")
    depth = np.load(CAPTURE / "depth.npy")
    calibration = json.loads((CAPTURE / "calibration.json").read_text(encoding="utf-8"))["cam"]
    track, metrics = _track_from_rgbd(rgb, depth, calibration)
    frame = sensor_frame_from_render_bundle(
        {"images": {"cam": rgb}, "depth": {"cam": depth},
         "calibration": {"cam": calibration}},
        epoch="r32-preflight", seq=0, capture_time_ns=0, arrival_time_ns=1,
        stream_id="official_g1_rgbd", sync_group_id="preflight-0",
        calibration_digest=calibration["snapshot_id"], tracks=(track,),
        fresh_until_ns=200)
    authority = ObservationAuthority()
    weak = authority.check(frame, target_track=track.track_id, now_ns=110)
    strong_track = replace(track, pixel_area=25.0, confidence=0.85,
                           visibility=0.85)
    strong_frame = replace(frame, frame_digest=digest((frame.frame_digest, "strong")),
                           tracks=(strong_track,))
    strong = authority.check(strong_frame, target_track=strong_track.track_id, now_ns=110)
    result = {
        "pass": weak.status == "HOLD" and weak.reason == "target_component_too_small"
                and strong.status == "PERMITTED",
        "capture": CAPTURE.name,
        "weak_candidate": {"status": weak.status, "reason": weak.reason,
                            "provider_dispatches": 0},
        "nominal_candidate": {"status": strong.status, "reason": strong.reason,
                               "provider_dispatches": 1},
        "tracker": metrics,
        "physical_robot_commands": 0,
        "official_skydive": False,
        "claim_boundary": "pre-request local observation gate audit",
    }
    out = ROOT / "results" / os.environ.get("EMBODIVE_RESULT_NAME",
                                             "r32_preflight_gate_audit.json")
    out.write_text(json.dumps(result, indent=2, sort_keys=True), encoding="utf-8")
    print(json.dumps(result, indent=2, sort_keys=True))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
