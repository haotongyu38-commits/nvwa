import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts"))
from c_joint_probe import fixed_metrics
def test_repeatability_not_absolute_accuracy():
    x=fixed_metrics([(0,0,0),(.01,0,0),(-.01,0,0)])
    assert abs(x["rms_about_mean_m"]-(2/3)**.5*.01)<1e-12
    assert x["p95_about_mean_m"]==.01
    assert "not absolute accuracy" in x["scope"]
