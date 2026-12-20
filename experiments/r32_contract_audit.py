"""CPU-only R32 contract audit.

This is not an Isaac success-rate experiment. It verifies that independent,
hashed scene metadata reaches a local observer/replanner without leaking truth,
and that stale or identity-mismatched leases become HOLD.
"""
from __future__ import annotations
import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from embodive.scene_manifest import make_manifest
from embodive.perception_contract import SensorFrame, TrackObservation, SkillLease, provider_view
from embodive.local_replan import LocalReplanner

def run():
    episodes=[]
    for i in range(10):
        split="dev" if i < 6 else "holdout"
        dy_mm=(-8 if i % 2 else 8)
        yaw_deg=(-10 if i % 3 else 10)
        m=make_manifest(f"R32-{i:02d}",f"layout-{i}",split,
                        {"dy_mm":dy_mm,"yaw_deg":yaw_deg,"occlusion_frames":i%3},
                        seed=100+i,asset_sha256=f"asset-{i}",
                        camera_calibration_id="g1-head-v1",truth_sha256=f"truth-{i}")
        x=.10 + .001*i
        t=TrackObservation("trk_target","confirmed",(1,2,3,4),(x,.20+dy_mm/1000,.30),
                           (1.,0.,0.,1.),.95,0.,7,.92,.81,f"hyp-{i}")
        frame=SensorFrame("epoch-1",7,100,110,f"frame-{i}","calib-1","head_rgbd",
                          "sync-7","cam","SI",{"rgb":f"rgb-{i}","depth":f"depth-{i}"},
                          (t,),.95,200)
        lease=SkillLease(f"lease-{i}","pick","trk_target",f"hyp-{i}","epoch-1",
                         f"frame-{i}","calib-1",300,.70)
        view=provider_view("pick target",frame).as_dict()
        rp=LocalReplanner((.10,.20,.30))
        decision=rp.replan(frame,lease,200)
        fresh_next=SensorFrame("epoch-1",8,120,130,f"frame-next-{i}","calib-1","head_rgbd",
                          "sync-8","cam","SI",{"rgb":"r","depth":"d"},(t,),.95,220)
        next_frame=rp.replan(fresh_next,lease,200)
        stale=rp.replan(frame,lease,201)
        wrong=rp.replan(SensorFrame("epoch-2",7,100,110,f"frame-{i}","calib-1","head_rgbd",
                          "sync-7","cam","SI",{"rgb":"r","depth":"d"},(t,),.95,200),lease,200)
        episodes.append({"manifest_id":m.manifest_id,"split":split,"manifest_digest":m.digest(),
                         "provider_truth_sha256_present":"truth_sha256" in m.provider_metadata(),
                         "provider_truth_repr":any(k in repr(view).lower() for k in ("sim_pos","contact","object_id")),
                         "replan_status":decision.status,"replan_dy":decision.plan.steps[-1]["dy"] if decision.plan else None,
                         "next_frame_status":next_frame.status,
                         "stale_status":stale.status,"wrong_epoch_status":wrong.status})
    out={"protocol":"R32-contract-audit","episodes":episodes,
         "unique_manifest_digests":len({e["manifest_digest"] for e in episodes}),
         "provider_truth_leaks":sum(e["provider_truth_sha256_present"] or e["provider_truth_repr"] for e in episodes),
         "replans":sum(e["replan_status"]=="EXECUTE" and e["next_frame_status"]=="EXECUTE" and abs(e["replan_dy"])>0 for e in episodes),
         "stale_holds":sum(e["stale_status"]=="HOLD" for e in episodes),
         "wrong_epoch_holds":sum(e["wrong_epoch_status"]=="HOLD" for e in episodes)}
    out["pass"]=(out["unique_manifest_digests"]==10 and out["provider_truth_leaks"]==0 and
                 out["replans"]==10 and out["stale_holds"]==10 and out["wrong_epoch_holds"]==10)
    path=Path(__file__).resolve().parents[1]/"results"/"r32_contract_audit.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(out,indent=2),encoding="utf-8")
    print(json.dumps(out,indent=2))

if __name__=="__main__": run()
