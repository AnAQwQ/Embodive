import pytest
from embodive.control_envelope import JointEnvelope

def env():
    return JointEnvelope(("j1","j2"),(-1.,-2.),(1.,2.),(.1,.2),.5,1.0)

def test_targets_are_clipped_and_chunk_is_bounded():
    e=env(); rows=e.interpolate({"j1":0.,"j2":0.},{"j1":2.,"j2":-3.},12)
    assert len(rows)==12
    assert rows[-1]["j1"] <= .1 and rows[-1]["j2"] >= -.2

def test_joint_set_and_horizon_are_strict():
    with pytest.raises(ValueError): env().interpolate({"j1":0.},{"j1":0.,"j2":0.})
    with pytest.raises(ValueError): env().interpolate({"j1":0.,"j2":0.},{"j1":0.,"j2":0.},13)
