import math
import os
import sys

import pytest

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))

from logo_control_logic import (  # noqa: E402
    FramePairer,
    FrameStamp,
    MODE_FULL,
    MODE_STOP,
    REASON_DETECTION_INVALID,
    REASON_FRAME_MISMATCH,
    REASON_FUTURE_STAMP,
    REASON_KEYPOINTS_MISSING,
    REASON_NO_DETECTION,
    REASON_NO_POSE,
    REASON_NO_RESULTS,
    REASON_PID_NONFINITE,
    REASON_POSE_NOT_FORWARD,
    REASON_STALE,
    make_pose,
    parse_results_json,
)


class StubPid:
    """测试用 PID：可指定输出，记录 reset 次数。"""

    def __init__(self, output=0.0):
        self.output = output
        self.resets = 0
        self.steps = []

    def reset(self):
        self.resets += 1

    def step(self, error, dt):
        self.steps.append((error, dt))
        return self.output


def envelope(detections, sec=100, nanosec=0):
    import json

    return json.dumps(
        {'stamp_sec': sec, 'stamp_nanosec': nanosec, 'result': {'detections': detections}})


def det_with_keypoints(us, valid=True):
    return {
        'valid': valid,
        'bbox_xyxy_px': [min(us), 100.0, max(us), 200.0],
        'keypoints': [{'u_px': u, 'v_px': 150.0, 'confidence': 0.9} for u in us],
    }


# ---------------- JSON 结构（P0-1 核心）----------------

def test_parses_real_nested_structure():
    """真实发布结构是 {"result": {"detections": [...]}}。"""
    obs = parse_results_json(envelope([det_with_keypoints([100.0, 300.0])]))
    assert obs is not None
    assert obs.center_u == pytest.approx(200.0)
    assert obs.reason == 'OK'
    assert obs.stamp.key() == (100, 0)


def test_rejects_toplevel_detections_only():
    """旧 JSON 结构（detections 在顶层）必须判为结构不符，不能静默当空检测。

    改造前的代码读顶层 detections，在真实结构下**永远**拿到空列表，
    于是横向控制永远不工作且没有任何报错。这条测试锁住那个失效模式。
    """
    import json

    # 带上合法 stamp，把断言**只**压在"结构"上：正文在顶层、result 缺失
    legacy = json.dumps({
        'stamp_sec': 100, 'stamp_nanosec': 0,
        'detections': [det_with_keypoints([100.0, 300.0])],
    })
    assert parse_results_json(legacy) is None


def test_missing_detections_key_is_not_empty_result():
    import json

    assert parse_results_json(json.dumps({'stamp_sec': 1, 'stamp_nanosec': 0,
                                          'result': {}})) is None


def test_empty_detections_is_no_detection():
    obs = parse_results_json(envelope([]))
    assert obs is not None
    assert obs.center_u is None
    assert obs.reason == REASON_NO_DETECTION


def test_detection_valid_false_marks_invalid():
    obs = parse_results_json(envelope([det_with_keypoints([100.0], valid=False)]))
    assert obs is not None
    assert obs.center_u is None
    assert obs.reason == REASON_DETECTION_INVALID


def test_malformed_json_returns_none():
    assert parse_results_json('{not json') is None
    assert parse_results_json('') is None


def test_bad_stamp_rejected():
    import json

    bad = json.dumps({'stamp_sec': 1, 'stamp_nanosec': 2000000000,
                      'result': {'detections': []}})
    assert parse_results_json(bad) is None


def test_bbox_fallback_when_no_keypoints():
    det = {'valid': True, 'bbox_xyxy_px': [100.0, 50.0, 300.0, 250.0], 'keypoints': []}
    obs = parse_results_json(envelope([det]))
    assert obs is not None
    assert obs.center_u == pytest.approx(200.0)


def test_low_confidence_keypoints_are_dropped():
    det = {
        'valid': True,
        'bbox_xyxy_px': [0.0, 0.0, 400.0, 40.0],
        'keypoints': [
            {'u_px': 100.0, 'confidence': 0.9},
            {'u_px': 900.0, 'confidence': 0.05},  # 低置信，必须丢弃
        ],
    }
    obs = parse_results_json(envelope([det]))
    assert obs is not None
    assert obs.center_u == pytest.approx(100.0)


def test_no_usable_center_marks_keypoints_missing():
    det = {'valid': True, 'bbox_xyxy_px': [None, 1.0, None, 2.0], 'keypoints': []}
    obs = parse_results_json(envelope([det]))
    assert obs is not None
    assert obs.center_u is None
    assert obs.reason == REASON_KEYPOINTS_MISSING


# ---------------- 帧配对与控制决策（P0-4 核心）----------------

def good_observation(sec=100, nanosec=0):
    return parse_results_json(envelope([det_with_keypoints([250.0, 350.0])],
                                       sec=sec, nanosec=nanosec))


def decide(pairer, now_s=100.0, max_age_s=0.2, target=0.6, cx=300.0,
           pid_long=None, pid_lat=None, dt=0.05, allow_lateral_opt=False):
    return pairer.decide(
        now_s=now_s, max_age_s=max_age_s, target_distance_m=target, cx_px=cx,
        pid_long=pid_long if pid_long is not None else StubPid(0.1),
        pid_lat=pid_lat if pid_lat is not None else StubPid(0.2),
        dt=dt, allow_longitudinal_without_lateral=allow_lateral_opt)


def test_same_frame_produces_full_decision():
    pairer = FramePairer()
    pairer.set_results(good_observation())
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.01, -0.02, 0.75))
    decision = decide(pairer, now_s=100.05)
    assert decision.valid
    assert decision.mode == MODE_FULL
    assert decision.center_u == pytest.approx(300.0)
    assert decision.distance_m == pytest.approx(0.75)
    assert math.isfinite(decision.v_long)
    assert math.isfinite(decision.w_lat)


def test_mismatched_frame_stops():
    """检测与位姿不是同一帧 -> 必须停车，不能拼凑。"""
    pairer = FramePairer()
    pairer.set_results(good_observation(sec=100, nanosec=0))
    pairer.set_pose(make_pose(FrameStamp(100, 50000000), 0.01, 0.0, 0.75))
    decision = decide(pairer, now_s=100.05)
    assert not decision.valid
    assert decision.mode == MODE_STOP
    assert decision.reason == REASON_FRAME_MISMATCH
    assert decision.v_long == 0.0
    assert decision.w_lat == 0.0


def test_nanosec_is_part_of_frame_identity():
    """同一秒内的不同纳秒也是不同帧。"""
    pairer = FramePairer()
    pairer.set_results(good_observation(sec=100, nanosec=1))
    pairer.set_pose(make_pose(FrameStamp(100, 2), 0.0, 0.0, 0.75))
    assert decide(pairer, now_s=100.05).reason == REASON_FRAME_MISMATCH


def test_pose_only_never_produces_nan_motion():
    """改造前的核心缺陷：只有位姿时 valid=True 但 angular.z=NaN。"""
    pairer = FramePairer()
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    decision = decide(pairer, now_s=100.05)
    assert not decision.valid
    assert decision.reason == REASON_NO_RESULTS
    assert decision.v_long == 0.0
    assert decision.w_lat == 0.0
    assert math.isfinite(decision.v_long) and math.isfinite(decision.w_lat)


def test_results_only_stops():
    pairer = FramePairer()
    pairer.set_results(good_observation())
    decision = decide(pairer, now_s=100.05)
    assert not decision.valid
    assert decision.reason == REASON_NO_POSE
    assert math.isfinite(decision.w_lat)


def test_stale_stops_and_resets_pids():
    pairer = FramePairer()
    pairer.set_results(good_observation())
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    pid_long, pid_lat = StubPid(0.1), StubPid(0.2)
    decision = decide(pairer, now_s=100.5, max_age_s=0.2, pid_long=pid_long, pid_lat=pid_lat)
    assert decision.reason == REASON_STALE
    assert pid_long.resets >= 1 and pid_lat.resets >= 1
    assert decision.v_long == 0.0 and decision.w_lat == 0.0


def test_future_stamp_stops():
    pairer = FramePairer()
    pairer.set_results(good_observation(sec=200))
    pairer.set_pose(make_pose(FrameStamp(200, 0), 0.0, 0.0, 0.75))
    decision = decide(pairer, now_s=100.0)
    assert decision.reason == REASON_FUTURE_STAMP


def test_pose_not_forward_stops():
    pairer = FramePairer()
    pairer.set_results(good_observation())
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, -0.2))
    assert decide(pairer, now_s=100.05).reason == REASON_POSE_NOT_FORWARD


def test_detection_invalid_stops():
    pairer = FramePairer()
    pairer.set_results(parse_results_json(envelope([det_with_keypoints([100.0], valid=False)])))
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    assert decide(pairer, now_s=100.05).reason == REASON_DETECTION_INVALID


def test_longitudinal_only_requires_opt_in():
    """横向不可观测时默认停车；显式开启后只给纵向、横向给有限 0。"""
    pairer = FramePairer()
    pairer.set_results(parse_results_json(envelope([])))  # 无检测 -> center_u=None
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))

    default_decision = decide(pairer, now_s=100.05)
    assert not default_decision.valid
    assert default_decision.reason == REASON_NO_DETECTION

    opted_in = decide(pairer, now_s=100.05, allow_lateral_opt=True)
    assert opted_in.valid
    assert opted_in.w_lat == 0.0
    assert math.isfinite(opted_in.v_long)


def test_pid_nonfinite_stops():
    pairer = FramePairer()
    pairer.set_results(good_observation())
    pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    decision = decide(pairer, now_s=100.05, pid_lat=StubPid(math.nan))
    assert not decision.valid
    assert decision.reason == REASON_PID_NONFINITE
    assert math.isfinite(decision.v_long) and math.isfinite(decision.w_lat)


@pytest.mark.parametrize('scenario', [
    'no_results', 'no_pose', 'mismatch', 'stale', 'future', 'not_forward',
    'detection_invalid', 'no_detection', 'pid_nan',
])
def test_every_branch_keeps_motion_finite(scenario):
    """任何分支都不许把 NaN 塞进速度字段。"""
    pairer = FramePairer()
    now_s, dt = 100.05, 0.05
    pid_long, pid_lat = StubPid(0.1), StubPid(0.2)
    if scenario != 'no_results':
        pairer.set_results(good_observation())
    if scenario != 'no_pose':
        pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    if scenario == 'mismatch':
        pairer.set_pose(make_pose(FrameStamp(100, 999), 0.0, 0.0, 0.75))
    if scenario == 'stale':
        now_s = 101.0
    if scenario == 'future':
        now_s = 50.0
    if scenario == 'not_forward':
        pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.0))
    if scenario == 'detection_invalid':
        pairer.set_results(
            parse_results_json(envelope([det_with_keypoints([100.0], valid=False)])))
        pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    if scenario == 'no_detection':
        pairer.set_results(parse_results_json(envelope([])))
        pairer.set_pose(make_pose(FrameStamp(100, 0), 0.0, 0.0, 0.75))
    if scenario == 'pid_nan':
        pid_lat = StubPid(math.nan)
    decision = decide(pairer, now_s=now_s, pid_long=pid_long, pid_lat=pid_lat, dt=dt)
    assert math.isfinite(decision.v_long), scenario
    assert math.isfinite(decision.w_lat), scenario
    if not decision.valid:
        assert decision.v_long == 0.0 and decision.w_lat == 0.0, scenario
        assert decision.reason and decision.reason != 'OK', scenario


# ---------------- 参数表与 yaml 的键必须一致（审查项 6）----------------

def test_yaml_keys_match_declared_parameters():
    """ROS 2 对未声明的覆盖参数不报错、直接忽略。

    改造前 logo_ros_params.yaml 写 kp_distance/ki_distance/kp_pixel/ki_pixel，
    节点声明的是 kp_long/ki_long/kp_lat/ki_lat —— 调参静默失效。
    这条测试把两侧键集合钉在一起。
    """
    import yaml

    from logo_control_logic import PARAMETER_DEFAULTS

    path = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'logo_ros_params.yaml'))
    with open(path, encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    section = document['logo_target_pub']['ros__parameters']
    unknown = sorted(set(section) - set(PARAMETER_DEFAULTS))
    assert not unknown, f'yaml 里这些键节点根本没声明（会被静默忽略）：{unknown}'
    missing = sorted(set(PARAMETER_DEFAULTS) - set(section))
    assert not missing, f'这些已声明参数在 yaml 里没有出现：{missing}'


def test_yaml_has_no_legacy_pid_names():
    path = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'logo_ros_params.yaml'))
    # 只看**生效的键**，注释里提到旧名字是用来解释事故的，不算
    lines = [line.split('#', 1)[0] for line in open(path, encoding='utf-8')]
    source = '\n'.join(lines)
    for legacy in ('kp_distance', 'ki_distance', 'kp_pixel', 'ki_pixel'):
        assert legacy not in source, f'旧参数名回来了：{legacy}'
    assert 'image_cx_px: 301.13' not in source, '旧主点不能回到配置里'
