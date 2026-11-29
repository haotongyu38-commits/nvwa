import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts"))
from c_joint_global_reference import RegistrationIdentity,field_sites
def test_session_identity_and_no_replay():
    s=RegistrationIdentity()
    assert s.update("m",1,1,"m",100,100)=="NEW_GLOBAL_SESSION"
    assert s.update("m",1,1,"m",100,100)=="REPLAY_OR_ROLLBACK"
    assert s.update("m",1,2,"m",100,101)=="TF_EVIDENCE_MISMATCH"
    assert s.update("n",2,1,"m",100,100)=="MAP_MISMATCH"
    assert s.update("m",2,1,"m",100,100)=="NEW_GLOBAL_SESSION"
def test_unknown_sites_not_filled():
    assert field_sites({"frame_id":"map","tower_sites":[]},"m")=={"status":"UNKNOWN","sites":[]}
    assert field_sites({"frame_id":"map","tower_sites":[{"site_id":1,"xy":[0,0]}]},"m")["status"]=="INVALID"
