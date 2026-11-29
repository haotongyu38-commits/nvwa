from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def test_replay_isolation_and_inputs():
    s=(ROOT/"scripts/c_joint_bag.sh").read_text()
    assert "ROS_DOMAIN_ID=23" in s and "--clock --topics" in s
    assert 'play "$bag" --clock --topics "${inputs[@]}"' in s
    assert "use_sim_time:=true" in s
