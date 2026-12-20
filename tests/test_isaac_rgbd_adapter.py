import pytest
import numpy as np
from embodive.isaac_rgbd_adapter import sensor_frame_from_render_bundle
from embodive.perception_contract import TrackObservation

def _track():
    return TrackObservation("trk_local","confirmed",(0,0,1,1),(0.1,0.2,0.3),
                            (1.,0.,0.,1.),.9,0.,1,.8,.7,"hyp")

def test_same_render_bundle_is_bound_into_one_frame():
    b={"images":{"head":np.zeros((2, 2, 3), dtype=np.uint8)},
       "depth":{"head":np.ones((2, 2), dtype=np.float32)},
       "calibration":{"head":{"fx":1}}}
    f=sensor_frame_from_render_bundle(b,epoch="e",seq=1,capture_time_ns=10,arrival_time_ns=11,
                                      stream_id="head",sync_group_id="sync-1",calibration_digest="c",
                                      tracks=[_track()],fresh_until_ns=30)
    assert f.units == "SI" and f.target("trk_local") is not None
    assert set(f.modality_digests) == {"rgb","depth","calibration"}

def test_missing_camera_or_calibration_is_rejected():
    with pytest.raises(ValueError):
        sensor_frame_from_render_bundle({"images":{},"depth":{},"calibration":{}},epoch="e",seq=1,
                                        capture_time_ns=10,arrival_time_ns=11,stream_id="h",
                                        sync_group_id="s",calibration_digest="c",tracks=[],fresh_until_ns=30)

def test_camera_keys_and_depth_validity_are_hard_gates():
    with pytest.raises(ValueError, match="camera keys"):
        sensor_frame_from_render_bundle(
            {"images": {"head": np.zeros((2, 2, 3), np.uint8)},
             "depth": {"wrist": np.ones((2, 2), np.float32)},
             "calibration": {"head": {"fx": 1}}},
            epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
            stream_id="h", sync_group_id="s", calibration_digest="c",
            tracks=[], fresh_until_ns=30)
    with pytest.raises(ValueError, match="finite"):
        sensor_frame_from_render_bundle(
            {"images": {"head": np.zeros((2, 2, 3), np.uint8)},
             "depth": {"head": np.full((2, 2), np.inf, np.float32)},
             "calibration": {"head": {"fx": 1}}},
            epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
            stream_id="h", sync_group_id="s", calibration_digest="c",
            tracks=[], fresh_until_ns=30)
