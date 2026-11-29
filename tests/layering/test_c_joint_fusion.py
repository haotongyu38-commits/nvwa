import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts"))
from c_joint_fusion_core import Fusion,MS
CAL=dict(frame="optical",t=(.1,0,0),q=(0,0,0,1))
def setup():
    f=Fusion(CAL);f.health_update(1000*MS,1000*MS,True,1000*MS)
    f.odom(1000*MS,1000*MS,1000*MS,"camera_init","body",(0,0,0),(0,0,0,1))
    return f
def test_waited_not_extrapolated():
    f=setup()
    assert f.enqueue("rgb",1033*MS,"optical",1040*MS,1040*MS)==[]
    out=f.odom(1100*MS,1110*MS,1110*MS,"camera_init","body",(.1,0,0),(0,0,0,1))
    assert out[0]["valid"] and out[0]["reason"]=="WAITED" and out[0]["wait_ms"]==70
    assert abs(out[0]["position_m"][0]-.133)<1e-9
def test_deadline_no_future_and_bound():
    f=setup();f.enqueue("rgb",1033*MS,"optical",1040*MS,1040*MS)
    x=f.drain(1191*MS,1191*MS)[0]
    assert not x["valid"] and x["reason"]=="NO_BRACKET"
    f=Fusion(CAL,capacity=1)
    f.enqueue("rgb",1000*MS,"optical",1000*MS,1000*MS)
    assert f.enqueue("rgb",1033*MS,"optical",1033*MS,1033*MS)[0]["reason"]=="QUEUE_OVERFLOW"
def test_disconnect_clears_only_spatial():
    f=setup();f.enqueue("rgb",1033*MS,"optical",1040*MS,1040*MS)
    x=f.health_update(1050*MS,1050*MS,False,1050*MS)
    assert x and not x[0]["valid"] and not f.pending and not f.samples
    assert f.epoch==1
def test_reject_wrong_frame():
    f=setup()
    assert not f.enqueue("rgb",1033*MS,"bad",1040*MS,1040*MS)[0]["valid"]

def test_invalidation_without_pending_and_consensus_reset():
    f=setup();f.odom(1100*MS,1100*MS,1100*MS,"camera_init","body",(.1,0,0),(0,0,0,1))
    assert f.enqueue("rgb",1050*MS,"optical",1100*MS,1100*MS)[0]["valid"]
    assert f.last_mode
    f.spatial.observe("t",1050*MS,(0,0,0))
    out=f.reset("TEST",1110*MS)
    assert out[-1]["kind"]=="invalidate" and not f.last_mode and not f.spatial.tracks
def test_spatial_consensus_separate():
    from c_joint_fusion_core import SpatialConsensus
    c=SpatialConsensus()
    for i in range(3):out=c.observe("x",(1000+i*30)*MS,(.001*i,0,0))
    assert out["stationary_candidate"] and not out["physical_fixed_target_verified"]
    assert not c.observe("x",1100*MS,(1,0,0))["stationary_candidate"]
