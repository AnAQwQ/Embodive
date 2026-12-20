"""Plan-only gate using the official G1 seven-DoF solver.

This script keeps the RGB-D provider boundary and calibration local, then asks
the official `.probe` kinematics solver for a bounded candidate. It never
starts Isaac physics, writes robot commands, or treats a plan-only candidate as
task success.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from embodive.control_envelope import JointEnvelope
from embodive.g1_ik_adapter import (
    CalibrationRecord, CalibrationRegistry, G1IKAdapter, G1IKResult,
    PickSkillContext,
)
from embodive.perception_contract import SkillLease
from embodive.target_gate import TargetQualityGate
from experiments.r32_real_rgbd_mailbox_loop import (
    CAPTURE, _track_from_rgbd, np as capture_np, sensor_frame_from_render_bundle,
)

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT.parent / "G1-GenieSim"
if str(ROOT / "experiments" / "fixture") not in sys.path:
    sys.path.insert(0, str(ROOT / "experiments" / "fixture"))
import batch_cups as official  # type: ignore  # runs in the official .probe environment


class OfficialSevenDofSolver:
    def __init__(self, arm: str = "right") -> None:
        self.arm = arm
        sl = slice(0, 7) if arm == "left" else slice(7, 14)
        self.names = tuple(official.solver.joint_names[sl])
        self.lower = np.asarray(official.solver.lower[sl], dtype=float) + .018
        self.upper = np.asarray(official.solver.upper[sl], dtype=float) - .018
        self.current = np.asarray([official.j[name] for name in self.names], dtype=float)

    def solve(self, *, arm: str, target_xyz_base_m: tuple[float, float, float],
              yaw_rad: float, tilt_rad: float, gripper_width_m: float,
              current_q: dict[str, float]) -> G1IKResult:
        if arm != self.arm:
            raise ValueError("solver arm mismatch")
        a, tilt = yaw_rad, tilt_rad
        x = np.array([-np.cos(a), -np.sin(a), 0.])
        z = np.array([np.sin(a) * np.cos(tilt), -np.cos(a) * np.cos(tilt), -np.sin(tilt)])
        if self.arm == "right":
            x *= [-1, 1, -1]
            z *= [1, -1, 1]
        rotation = np.column_stack([x, np.cross(z, x), z])
        previous = np.asarray([current_q[name] for name in self.names], dtype=float)
        target = np.asarray(target_xyz_base_m, dtype=float) - .135 * z

        def residual(q):
            fk = official.root @ official.solver._fk(self.arm, q)
            angle = Rotation.from_matrix(rotation.T @ fk[:3, :3]).as_rotvec()
            return np.r_[fk[:3, 3] - target, .17 * angle, .00012 * (q - previous)]

        result = least_squares(residual, previous, bounds=(self.lower, self.upper),
                               max_nfev=100, ftol=1e-9, gtol=1e-10)
        err = float(np.linalg.norm(result.fun[:6]))
        if not np.isfinite(result.x).all() or err > 5e-4:
            raise ValueError(f"official IK residual {err}")
        return G1IKResult(self.names, tuple(float(x) for x in result.x), err, True)


def main() -> dict[str, object]:
    rgb = capture_np.load(CAPTURE / "rgb.npy")
    depth = capture_np.load(CAPTURE / "depth.npy")
    calibration = json.loads((CAPTURE / "calibration.json").read_text(encoding="utf-8"))["cam"]
    track, tracker_metrics = _track_from_rgbd(rgb, depth, calibration)
    frame = sensor_frame_from_render_bundle(
        {"images": {"cam": rgb}, "depth": {"cam": depth},
         "calibration": {"cam": calibration}},
        epoch="r32-ik-plan-1", seq=0, capture_time_ns=1_000_000,
        arrival_time_ns=1_000_100, stream_id="official_g1_right_rgbd",
        sync_group_id="render-right-open-0",
        calibration_digest=calibration["snapshot_id"], tracks=[track],
        fresh_until_ns=1_010_000,
    )
    lease = SkillLease("lease:ik-plan", "pick", track.track_id, track.hypothesis_digest,
                       frame.epoch, frame.frame_digest, frame.calibration_digest,
                       1_020_000, track.confidence, frame.seq)
    transform = tuple(tuple(float(x) for x in row) for row in calibration["optical_to_frame"])
    registry = CalibrationRegistry([CalibrationRecord(
        frame.calibration_digest, transform, "official-camera-calibration-local")])
    solver = OfficialSevenDofSolver("right")
    envelope = JointEnvelope(solver.names, tuple(solver.lower), tuple(solver.upper),
                             (0.4,) * 7, 1.0, 2.0)
    adapter = G1IKAdapter(registry, solver, envelope,
                          target_gate=TargetQualityGate())
    current_q = {name: float(value) for name, value in zip(solver.names, solver.current)}
    candidates = [(0, 78), (0, 73), (0, 82), (90, 78), (90, 65),
                  (90, 54), (180, 78), (-90, 83), (42, 7), (50, 7)]
    contexts = [PickSkillContext("right", math.radians(yaw), math.radians(tilt), .03, current_q)
                for yaw, tilt in candidates]
    context = contexts[0]
    nominal = adapter.plan(frame, lease, context, 1_000_200)
    perturbed_track = track.__class__(
        track.track_id, track.state, track.bbox_xywh,
        (track.relative_xyz_m[0] + .02, track.relative_xyz_m[1] - .015, track.relative_xyz_m[2]),
        track.covariance, track.visibility, track.occlusion, track.last_seen_seq,
        track.confidence, track.association_margin, track.hypothesis_digest,
    )
    perturbed = frame.__class__(
        frame.epoch, 1, frame.capture_time_ns + 1, frame.arrival_time_ns + 1,
        hashlib.sha256((frame.frame_digest + ":dy-yaw").encode()).hexdigest(),
        frame.calibration_digest, frame.stream_id, frame.sync_group_id,
        frame.coordinate_frame, frame.units, frame.modality_digests,
        (perturbed_track,), frame.quality, frame.fresh_until_ns + 1,
    )
    perturbed_lease = SkillLease(
        lease.lease_id, lease.skill_id, lease.target_track, lease.target_hypothesis_digest,
        perturbed.epoch, perturbed.frame_digest, perturbed.calibration_digest,
        lease.expires_at_ns, lease.confidence, perturbed.seq)
    shifted = adapter.plan(perturbed, perturbed_lease, context, 1_000_201)
    plan_changed = bool(nominal.plan and shifted.plan and nominal.plan.joint_chunk != shifted.plan.joint_chunk)
    attempts = [{"yaw_deg": y, "tilt_deg": t,
                 "nominal": adapter.plan(frame, lease, ctx, 1_000_200).status,
                 "shifted": adapter.plan(perturbed, perturbed_lease, ctx, 1_000_201).status}
                for (y, t), ctx in zip(candidates, contexts)]
    for ctx, attempt in zip(contexts, attempts):
        n = adapter.plan(frame, lease, ctx, 1_000_200)
        s = adapter.plan(perturbed, perturbed_lease, ctx, 1_000_201)
        if n.plan and s.plan and n.plan.joint_chunk != s.plan.joint_chunk:
            context, nominal, shifted, plan_changed = ctx, n, s, True
            break
    result = {
        "pass": nominal.status == "EXECUTE" and shifted.status == "EXECUTE" and plan_changed,
        "capture": CAPTURE.name, "calibration_digest": frame.calibration_digest,
        "solver": "official UsdIKFKSolver via batch_cups", "arm": context.arm,
        "nominal_status": nominal.status, "shifted_status": shifted.status,
        "nominal_reason": nominal.reason, "shifted_reason": shifted.reason,
        "nominal_residual_m": None if nominal.plan is None else nominal.plan.residual_m,
        "shifted_residual_m": None if shifted.plan is None else shifted.plan.residual_m,
        "nominal_target_base_m": None if nominal.plan is None else nominal.plan.target_xyz_base_m,
        "shifted_target_base_m": None if shifted.plan is None else shifted.plan.target_xyz_base_m,
        "joint_chunk_changed_under_dy_m": plan_changed,
        "candidate_attempts": attempts,
        "selected_yaw_deg": math.degrees(context.approach_yaw_rad),
        "selected_tilt_deg": math.degrees(context.approach_tilt_rad),
        "tracker": tracker_metrics, "physical_robot_commands": 0,
        "official_skydive": False,
        "claim_boundary": "official G1 IK plan-only perturbation gate",
        "collision_scope": "solver-reported candidate only; no physics execution",
    }
    out = ROOT / "results" / os.environ.get("EMBODIVE_RESULT_NAME", "r32_g1_ik_plan_gate.json")
    out.write_bytes(json.dumps(result, indent=2, sort_keys=True).encode("utf-8"))
    print(json.dumps(result, indent=2, sort_keys=True))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
