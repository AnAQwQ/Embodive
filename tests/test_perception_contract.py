import pytest
from embodive.perception_contract import SensorFrame, TrackObservation, SkillLease, LocalPlan, provider_view

def track(digest="h1", state="confirmed", confidence=.9):
    return TrackObservation("trk_a", state, (1,2,3,4), (0.1,0.2,0.3),
                            (1.,0.,0.,1.), .95, 0., 7, confidence, .8, digest)

def frame(**kw):
    base = dict(epoch="e1", seq=7, capture_time_ns=100, arrival_time_ns=110,
                frame_digest="f7", calibration_digest="c1", stream_id="head_rgbd",
                sync_group_id="s7", coordinate_frame="cam", units="SI",
                modality_digests={"rgb":"r7","depth":"d7"}, tracks=(track(),),
                quality=.95, fresh_until_ns=200)
    base.update(kw)
    return SensorFrame(**base)

def test_arrival_and_freshness_are_explicit():
    with pytest.raises(ValueError): frame(arrival_time_ns=99)
    assert frame().fresh(200)
    assert not frame().fresh(201)

def test_provider_view_redacts_truth_and_keeps_opaque_identity():
    data = provider_view("pick red cup", frame()).as_dict()
    assert data["tracks"][0]["track_id"] == "trk_a"
    assert "sim_pos" not in repr(data) and "contact" not in repr(data)

def test_lease_invalidates_on_frame_calibration_epoch_or_identity_change():
    lease = SkillLease("l1","pick","trk_a","h1","e1","f7","c1",300,.7)
    assert lease.valid_for(frame(), 200)
    assert lease.valid_for(frame(frame_digest="f8", seq=8), 200)
    assert not lease.valid_for(frame(calibration_digest="c2"), 200)
    assert not lease.valid_for(frame(epoch="e2"), 200)
    assert not lease.valid_for(frame(tracks=(track("h2"),)), 200)
    assert not lease.valid_for(frame(tracks=(track(state="lost"),)), 200)

def test_plan_requires_short_horizon_limits_and_stop():
    p = LocalPlan("p","l1","e1","f7","trk_a",({"q":0.0},)*12,.5,1.2,("target_lost","collision"))
    assert len(p.steps) == 12
    with pytest.raises(ValueError):
        LocalPlan("p","l1","e1","f7","trk_a",({"q":0.0},)*13,.5,1.2,("stop",))
