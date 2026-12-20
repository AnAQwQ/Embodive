from embodive.scene_manifest import make_manifest
from embodive.perception_contract import SensorFrame, TrackObservation, SkillLease
from embodive.local_replan import LocalReplanner

def _frame(x=.1, epoch="e1", seq=7, digest="f7", calibration_digest="c1"):
    t=TrackObservation("trk_target","confirmed",(1,2,3,4),(x,.2,.3),(1.,0.,0.,1.),.95,0.,seq,.9,.8,"h1")
    return SensorFrame(epoch,seq,100,110,digest,calibration_digest,"head_rgbd","s7","cam","SI",{"rgb":"r","depth":"d"},(t,),.95,200)

def test_manifest_is_hash_frozen_and_truth_is_not_provider_metadata():
    m=make_manifest("D01","layout-0","dev",{"dy_mm":8,"yaw_deg":10},seed=3,asset_sha256="a",camera_calibration_id="c",truth_sha256="secret")
    assert len(m.digest()) == 64
    assert "truth_sha256" not in m.provider_metadata()

def test_local_replan_consumes_estimate_and_changes_plan():
    lease=SkillLease("l1","pick","trk_target","h1","e1","f7","c1",300,.7)
    d=LocalReplanner((.1,.2,.3)).replan(_frame(.12),lease,200)
    assert d.status == "EXECUTE"
    assert d.plan is not None and d.plan.steps[-1]["dx"] > 0

def test_local_replan_holds_on_stale_or_wrong_identity():
    lease=SkillLease("l1","pick","trk_target","h1","e1","f7","c1",300,.7)
    rp=LocalReplanner((.1,.2,.3))
    assert rp.replan(_frame(),lease,201).status == "HOLD"
    assert rp.replan(_frame(digest="f8",seq=8),lease,200).status == "EXECUTE"
    assert rp.replan(_frame(digest="f8",seq=8,calibration_digest="c2"),lease,200).status == "HOLD"
