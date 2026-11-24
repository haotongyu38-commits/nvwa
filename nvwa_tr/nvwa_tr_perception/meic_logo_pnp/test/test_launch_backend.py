import importlib.util
import os

import pytest

LAUNCH_FILE = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'logo_pnp.launch.py'))


def load_launch_module():
    spec = importlib.util.spec_from_file_location('logo_pnp_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def launch_module():
    return load_launch_module()


# ---------------- 后端互斥（审查项 7）----------------

def test_tensorrt_by_default(launch_module):
    assert launch_module.resolve_vision_backend('true', 'false') == 'tensorrt'


def test_cpu_fallback_forces_opencv(launch_module):
    assert launch_module.resolve_vision_backend('false', 'false') == 'opencv'
    assert launch_module.resolve_vision_backend('false', 'true') == 'opencv'


def test_both_switches_true_is_a_hard_error(launch_module):
    """改造前 use_tensorrt 与 cpu_fallback 各自独立：两个都开就起两个位姿节点，
    抢同一个 /nuwa/logo/pose。现在必须直接报错，而不是猜谁优先。"""
    with pytest.raises(ValueError) as info:
        launch_module.resolve_vision_backend('true', 'true')
    assert 'use_tensorrt' in str(info.value)
    assert '/nuwa/logo/pose' in str(info.value)


def test_boolean_parsing_accepts_common_spellings(launch_module):
    for truthy in ('true', 'True', '1', 'yes', 'on', True):
        assert launch_module.resolve_vision_backend(truthy, 'false') == 'tensorrt'
    for falsy in ('false', 'False', '0', 'no', 'off', False):
        assert launch_module.resolve_vision_backend(falsy, 'false') == 'opencv'


# ---------------- 只能有一个位姿节点 ----------------

def test_launch_declares_exactly_one_pose_node(launch_module):
    source = open(LAUNCH_FILE, encoding='utf-8').read()
    assert source.count("executable='logo_pnp_node'") == 1, '只能有一个位姿节点定义'
    assert 'logo_pnp_cpu' not in source, (
        'CPU 节点叫 logo_pnp_cpu 时，yaml 的 logo_pnp 段一条参数都读不到')


def test_pose_node_name_matches_yaml_section(launch_module):
    source = open(LAUNCH_FILE, encoding='utf-8').read()
    assert "name='logo_pnp'," in source
    params_yaml = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'logo_ros_params.yaml'))
    import yaml

    with open(params_yaml, encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    assert 'logo_pnp' in document, 'yaml 必须有 logo_pnp 段，且节点名要与之相同'


def test_description_builds_with_one_opaque_vision_step(launch_module):
    from launch.actions import OpaqueFunction

    description = launch_module.generate_launch_description()
    opaque = [entity for entity in description.entities if isinstance(entity, OpaqueFunction)]
    assert len(opaque) == 1, '位姿节点必须在 launch 期按后端唯一决定'
