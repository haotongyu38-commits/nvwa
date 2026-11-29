import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts"))
from c_joint_calibrate import solve
def fixtures():
    rng=np.random.default_rng(42);r=np.array([[0,-1,0],[1,0,0],[0,0,1]]);t=np.array([.1,.02,.04])
    def rows(n,k):
        return [dict(capture_id=str(k+i%3),optical_m=p.tolist(),body_m=(r@p+t).tolist()) for i,p in enumerate(rng.uniform(-.4,.4,(n,3)))]
    return dict(fit=rows(12,0),holdout=rows(9,10))
def test_synthetic_solver_only():
    x=solve(fixtures());assert np.allclose(x["translation_m"],[.1,.02,.04])
    assert x["holdout"]["rms_m"]<1e-9
    assert np.allclose(np.abs(x["quaternion_xyzw"]),[0,0,2**-.5,2**-.5])
def test_holdout_independent_and_degenerate():
    d=fixtures();d["holdout"][0]["capture_id"]=d["fit"][0]["capture_id"]
    with pytest.raises(ValueError):solve(d)
    d=fixtures()
    for x in d["fit"]:x["optical_m"]=[0,0,0]
    with pytest.raises(ValueError):solve(d)
