"""Real RGB-D capture to semantic mailbox to local replan audit.

This experiment consumes one archived official Isaac RGB-D capture. A small
RGB-D-only tracker proposes an anonymous local track. The provider boundary
receives an allowlisted metadata view and a deterministic semantic replay
backend returns a skill proposal. Local lease checks and replanning remain
authoritative. No simulator object, pose, USD path, or robot command enters the
provider view.
"""
from __future__ import annotations

from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
from typing import Any

import numpy as np

from embodive.backend_mailbox import (
    BackendCapabilities,
    BackendMailbox,
    MemoryTrace,
    ProviderProposal,
    ProviderRequest,
    ReplayBackend,
    ReplayPlan,
    derive_trace_metrics,
)
from embodive.isaac_rgbd_adapter import sensor_frame_from_render_bundle
from embodive.local_replan import LocalReplanner
from embodive.perception_contract import (
    SkillLease,
    TrackObservation,
    assert_no_truth,
    provider_view,
)


ROOT = Path(__file__).resolve().parents[1]
CAPTURE = Path(os.environ.get(
    "EMBODIVE_CAPTURE_DIR",
    str(ROOT / "results" / "isaac" / "embodive_r32_rgbd_right_open_capture_20261220_0543")))


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":"), default=str).encode()
    ).hexdigest()


def _largest_component(mask: np.ndarray) -> list[tuple[int, int]]:
    """Return the largest 4-connected component without external vision APIs."""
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


def _track_from_rgbd(rgb: np.ndarray, depth: np.ndarray, calibration: dict[str, Any]) -> tuple[TrackObservation, dict[str, Any]]:
    """Produce one anonymous track from local color/depth evidence only."""
    if rgb.ndim != 3 or depth.ndim != 2 or tuple(rgb.shape[:2]) != tuple(depth.shape):
        raise ValueError("RGB-D shape mismatch")
    rgb3 = rgb[..., :3].astype(np.int16)
    finite = np.isfinite(depth)
    # The fixture's target has a warm color. Restricting the detector to the
    # lower image avoids turning the robot's upper structure into a target.
    red_residual = rgb3[..., 0] - np.maximum(rgb3[..., 1], rgb3[..., 2])
    mask = (red_residual >= 20) & finite
    mask[: int(mask.shape[0] * 0.70)] = False
    component = _largest_component(mask)
    if len(component) < 5:
        raise ValueError("local RGB-D tracker found no sufficiently large component")
    ys = np.asarray([p[0] for p in component], dtype=np.int32)
    xs = np.asarray([p[1] for p in component], dtype=np.int32)
    z = float(np.median(depth[ys, xs]))
    fx, fy = float(calibration["fx"]), float(calibration["fy"])
    cx, cy = float(calibration["cx"]), float(calibration["cy"])
    relative_xyz = ((float(xs.mean()) - cx) * z / fx,
                    (float(ys.mean()) - cy) * z / fy,
                    z)
    x0, x1 = int(xs.min()), int(xs.max()) + 1
    y0, y1 = int(ys.min()), int(ys.max()) + 1
    area = len(component)
    confidence = min(0.95, 0.55 + min(0.35, area / 200.0))
    hypothesis = _digest({"bbox": [x0, y0, x1 - x0, y1 - y0],
                          "median_depth_m": round(z, 8), "area": area})
    track = TrackObservation(
        track_id="track:rgbd-red-0",
        state="confirmed",
        bbox_xywh=(float(x0), float(y0), float(x1 - x0), float(y1 - y0)),
        relative_xyz_m=relative_xyz,
        covariance=(0.01, 0.0, 0.0, 0.01, 0.0, 0.01),
        visibility=min(1.0, area / 30.0),
        occlusion=0.0,
        last_seen_seq=0,
        confidence=confidence,
        association_margin=0.25,
        hypothesis_digest=hypothesis,
        pixel_area=float(area),
    )
    return track, {"component_area": area, "bbox_xywh": list(track.bbox_xywh),
                   "median_depth_m": z, "relative_xyz_m": list(relative_xyz),
                   "confidence": confidence}


def _provider_payload(frame, rgb: np.ndarray, depth: np.ndarray, calibration: dict[str, Any]) -> dict[str, Any]:
    view = provider_view("pick the visible target", frame).as_dict()
    # Explicit allowlist. The local optical-to-base transform is intentionally
    # omitted. Raw pixels remain content-addressed media outside this JSON.
    view["schema"] = "g1-rgbd-semantic-v1"
    view["modalities"] = {
        "rgb": {"shape": list(rgb.shape), "dtype": str(rgb.dtype),
                "encoding": "rgba8", "sha256": hashlib.sha256(rgb.tobytes()).hexdigest()},
        "depth": {"shape": list(depth.shape), "dtype": str(depth.dtype),
                  "encoding": "distance_to_image_plane", "units": "m",
                  "sha256": hashlib.sha256(depth.tobytes()).hexdigest()},
    }
    view["camera_intrinsics"] = {
        key: calibration[key] for key in ("model", "width", "height", "fx", "fy", "cx", "cy")
    }
    view["depth_scale_m"] = float(calibration.get("depth_scale_m", 1.0))
    assert_no_truth(view)
    return view


def main() -> dict[str, Any]:
    rgb = np.load(CAPTURE / "rgb.npy")
    depth = np.load(CAPTURE / "depth.npy")
    calibration = json.loads((CAPTURE / "calibration.json").read_text())["cam"]
    bundle = {"images": {"cam": rgb}, "depth": {"cam": depth},
              "calibration": {"cam": calibration}}
    track, track_metrics = _track_from_rgbd(rgb, depth, calibration)
    frame = sensor_frame_from_render_bundle(
        bundle, epoch="r32-real-rgbd-1", seq=0, capture_time_ns=1_000_000,
        arrival_time_ns=1_000_100, stream_id="official_g1_right_rgbd",
        sync_group_id="render-right-open-0",
        calibration_digest=calibration["snapshot_id"], tracks=[track],
        fresh_until_ns=1_010_000,
    )
    payload = _provider_payload(frame, rgb, depth, calibration)
    proposal = ProviderProposal("pick", track.track_id, track.hypothesis_digest, confidence=track.confidence)
    replay = ReplayBackend(
        plans={0: ReplayPlan(delay_ns=250)},
        proposal=proposal,
    )
    trace = MemoryTrace()
    mailbox = BackendMailbox(
        replay.dispatch, replay.cancel, trace=trace, backend_kind="replay-real-rgbd",
        capabilities=BackendCapabilities("replay", "deterministic-rgbd", max_in_flight=1),
    )
    request = ProviderRequest(
        request_id="req:real-rgbd-0", epoch=frame.epoch, revision=0,
        observation_seq=frame.seq, frame_digest=frame.frame_digest,
        calibration_digest=frame.calibration_digest, task="pick",
        provider_view=payload, enqueue_ns=1_000_100, deadline_ns=1_005_000,
        capture_ns=frame.capture_time_ns,
    )
    call_id = mailbox.offer(request, 1_000_100)
    responses = replay.poll(1_000_350)
    accepted = mailbox.complete(responses[0], 1_000_350) if responses else None
    if call_id is None or accepted is None:
        raise RuntimeError("semantic replay proposal was not accepted")
    if accepted.skill_id not in {"pick"} or accepted.target_track != track.track_id:
        raise RuntimeError("proposal failed local skill/track binding")
    lease = SkillLease(
        lease_id="lease:real-rgbd-0", skill_id=accepted.skill_id,
        target_track=accepted.target_track,
        target_hypothesis_digest=accepted.target_hypothesis_digest,
        epoch=frame.epoch, frame_digest=frame.frame_digest,
        calibration_digest=frame.calibration_digest,
        expires_at_ns=1_020_000, confidence=accepted.confidence,
        issued_seq=frame.seq,
    )
    replanner = LocalReplanner(nominal_xyz_m=(0.0, 0.0, 0.10))
    decision = replanner.replan(frame, lease, 1_000_400)
    changed_track = replace(track, relative_xyz_m=(track.relative_xyz_m[0] + 0.01,
                                                    track.relative_xyz_m[1] - 0.01,
                                                    track.relative_xyz_m[2]),
                            last_seen_seq=1)
    changed_frame = replace(frame, seq=1, frame_digest=_digest((frame.frame_digest, "reobserve")),
                            tracks=(changed_track,), fresh_until_ns=1_030_000)
    changed_decision = replanner.replan(changed_frame, lease, 1_000_500)
    stale_decision = replanner.replan(frame, lease, 1_020_001)
    wrong_track = replace(changed_track, hypothesis_digest=_digest("wrong-hypothesis"))
    wrong_frame = replace(changed_frame, frame_digest=_digest((frame.frame_digest, "wrong")),
                          tracks=(wrong_track,))
    wrong_decision = replanner.replan(wrong_frame, lease, 1_000_500)
    metrics = derive_trace_metrics(trace.events)
    passed = all((
        np.isfinite(depth).any(),
        call_id == "call:1",
        accepted is not None,
        decision.status == "EXECUTE",
        changed_decision.status == "EXECUTE",
        decision.plan is not None and changed_decision.plan is not None,
        decision.plan.source_frame_digest != changed_decision.plan.source_frame_digest,
        stale_decision.status == "HOLD",
        wrong_decision.status == "HOLD",
        len(trace.events) >= 3,
    ))
    result = {
        "pass": bool(passed),
        "capture": CAPTURE.name,
        "capture_frame_digest": frame.frame_digest,
        "provider_view_schema": payload["schema"],
        "provider_view_digest": request.provider_view_digest,
        "provider_truth_keys_scanned": True,
        "provider_payload_has_raw_media": False,
        "tracker": track_metrics,
        "mailbox_call_id": call_id,
        "accepted_skill": accepted.skill_id,
        "initial_decision": decision.status,
        "reobserve_decision": changed_decision.status,
        "stale_decision": stale_decision.status,
        "wrong_hypothesis_decision": wrong_decision.status,
        "trace_events": len(trace.events),
        "trace_metrics": metrics,
        "physical_robot_commands": 0,
        "official_skydive": False,
        "claim_boundary": "sensor-model RGB-D semantic bridge with replay backend",
    }
    out = ROOT / "results" / os.environ.get("EMBODIVE_RESULT_NAME", "r32_real_rgbd_mailbox_loop.json")
    out.write_bytes(json.dumps(result, indent=2).encode("utf-8"))
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
