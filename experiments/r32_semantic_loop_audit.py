"""CPU semantic-loop audit from a redacted sensor frame to local replanning.

The provider is a deterministic ReplayBackend. This validates the local
protocol path only. It is explicitly not visual, Isaac, Skydive or hardware
evidence.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from embodive.backend_mailbox import (
    BackendMailbox, MemoryTrace, ProviderProposal, ProviderRequest,
    ReplayBackend, ReplayPlan,
)
from embodive.local_replan import LocalReplanner
from embodive.perception_contract import (
    SensorFrame, SkillLease, TrackObservation, provider_view,
)


def frame(seq: int, epoch: str = "epoch:1", fresh_until: int | None = None) -> SensorFrame:
    arrival = 1000 + seq * 10
    track = TrackObservation(
        track_id="track:local-a", state="confirmed", bbox_xywh=(10, 10, 40, 40),
        relative_xyz_m=(0.10 + seq * 0.001, 0.0, 0.20), covariance=(0.0,) * 6,
        visibility=1.0, occlusion=0.0, last_seen_seq=seq, confidence=.9,
        association_margin=.8, hypothesis_digest="hypothesis:a")
    return SensorFrame(
        epoch=epoch, seq=seq, capture_time_ns=arrival - 2, arrival_time_ns=arrival,
        frame_digest=f"frame:{epoch}:{seq}", calibration_digest="calibration:1",
        stream_id="synthetic-rgbd", sync_group_id=f"sync:{seq}",
        coordinate_frame="base", units="SI", modality_digests={"rgb": f"rgb:{seq}"},
        tracks=(track,), quality=1.0,
        fresh_until_ns=arrival + 50 if fresh_until is None else fresh_until)


def main() -> dict:
    trace = MemoryTrace()
    backend = ReplayBackend(
        {0: ReplayPlan(delay_ns=5)},
        proposal=ProviderProposal("pick", "track:local-a", "hypothesis:a", confidence=.9))
    mailbox = BackendMailbox(backend.dispatch, backend.cancel, trace,
                             backend_kind="deterministic_stub")
    first = frame(0)
    view = provider_view("desktop_pick", first).as_dict()
    request = ProviderRequest(
        request_id="request:epoch:1:0", epoch=first.epoch, revision=0,
        observation_seq=first.seq, frame_digest=first.frame_digest,
        calibration_digest=first.calibration_digest, task="desktop_pick",
        provider_view=view, enqueue_ns=first.arrival_time_ns,
        deadline_ns=first.arrival_time_ns + 40,
        capture_ns=first.capture_time_ns)
    call_id = mailbox.offer(request, first.arrival_time_ns)
    responses = backend.poll(first.arrival_time_ns + 5)
    proposal = mailbox.complete(responses[0], first.arrival_time_ns + 5)
    lease = SkillLease(
        lease_id=f"lease:{call_id}", skill_id=proposal.skill_id,
        target_track=proposal.target_track,
        target_hypothesis_digest=proposal.target_hypothesis_digest,
        epoch=first.epoch, frame_digest=first.frame_digest,
        calibration_digest=first.calibration_digest,
        expires_at_ns=first.arrival_time_ns + 45,
        confidence=proposal.confidence, issued_seq=first.seq)
    replanner = LocalReplanner((0.10, 0.0, 0.20))
    decisions = [replanner.replan(frame(seq), lease, 1000 + seq * 10 + 1)
                 for seq in range(1, 5)]
    stale = replanner.replan(frame(5, fresh_until=1050), lease, 1051)
    wrong_epoch = replanner.replan(frame(6, epoch="epoch:2"), lease, 1061)

    race_trace = MemoryTrace()
    race_backend = ReplayBackend({0: ReplayPlan(delay_ns=20), 1: ReplayPlan(delay_ns=0)})
    race_box = BackendMailbox(race_backend.dispatch, race_backend.cancel, race_trace,
                              backend_kind="deterministic_stub")
    r0 = frame(0)
    r1 = frame(1)
    q0 = ProviderRequest("race:0", "epoch:1", 0, 0, r0.frame_digest,
                         r0.calibration_digest, "desktop_pick", provider_view("desktop_pick", r0).as_dict(),
                         2000, 2050, r0.capture_time_ns)
    q1 = ProviderRequest("race:1", "epoch:1", 1, 1, r1.frame_digest,
                         r1.calibration_digest, "desktop_pick", provider_view("desktop_pick", r1).as_dict(),
                         2010, 2060, r1.capture_time_ns)
    race_box.offer(q0, 2000)
    race_box.offer(q1, 2010)
    old_response = race_backend.poll(2020)
    old_discarded = bool(old_response) and race_box.complete(old_response[0], 2020) is None

    events = [e.as_dict() for e in trace.events + race_trace.events]
    trace_bytes = json.dumps(events, sort_keys=True, separators=(",", ":")).encode()
    result = {
        "audit": "r32_semantic_loop_contract",
        "pass": all((proposal is not None,
                      all(d.status == "EXECUTE" and d.plan is not None for d in decisions),
                      stale.status == "HOLD", wrong_epoch.status == "HOLD",
                      old_discarded,
                      all("truth" not in json.dumps(e).lower() for e in events),
                      all(e["monotonic_ns"] >= 0 for e in events))),
        "execute_decisions": sum(d.status == "EXECUTE" for d in decisions),
        "stale_hold": stale.status == "HOLD",
        "wrong_epoch_hold": wrong_epoch.status == "HOLD",
        "old_response_discarded": old_discarded,
        "provider_truth_inputs": False,
        "physical_robot_commands": 0,
        "trace_events": len(events),
        "trace_sha256": hashlib.sha256(trace_bytes).hexdigest(),
        "skydive_called": False,
        "warning": "CPU semantic-loop protocol audit only. No visual, Isaac or robot claim.",
    }
    out = Path("results") / "r32_semantic_loop_audit.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
