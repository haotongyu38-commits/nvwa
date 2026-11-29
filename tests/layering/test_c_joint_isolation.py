from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def test_c_visual_local_tracker_is_independent():
    src=(ROOT/"nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp").read_text()
    assert 'if(!c_joint_&&track_use_odom_&&flip_tf_' in src
    assert 'c_pose_buffer_' not in src and 'c_health_sub_' not in src
    assert 'c_optical_targets_pub_->publish(c_targets)' in src
    assert 'w.observation.center' in src
    assert 'w.cube&&!w.inferred&&!w.cube->inferred' in src
def test_sidecar_no_control_or_visual_reset():
    src=(ROOT/"scripts/c_joint_spatial.py").read_text()
    assert 'c_joint/spatial_result' in src
    assert 'c_joint/optical_targets' in src
    assert 'cmd_vel' not in src and 'TransformBroadcaster' not in src
