import os
import sys

import pytest

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))

from camera_calibration import (  # noqa: E402
    CalibrationError,
    default_calibration_path,
    load_calibration,
)

REPO_CALIBRATION = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'camera_measured.yaml'))

GOOD = """
calibrated: true
image_width: 1280
image_height: 960
camera_matrix: [690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]
distortion_model: plumb_bob
dist_coeffs: [0.02, -0.04, 0.0005, -0.0004, 0]
frame_id: camera_optical_frame
"""


def write(tmp_path, text, name='cal.yaml'):
    path = tmp_path / name
    path.write_text(text, encoding='utf-8')
    return str(path)


# ---------------- 真实标定文件 ----------------

def test_repo_calibration_loads():
    assert os.path.isfile(REPO_CALIBRATION), REPO_CALIBRATION
    cal = load_calibration(REPO_CALIBRATION)
    assert (cal.image_width, cal.image_height) == (1280, 960)
    assert cal.fx == pytest.approx(690.422565358, rel=1e-9)
    assert cal.fy == pytest.approx(690.604650644, rel=1e-9)
    # 主点必须接近图像中心（1280x960 -> 640,480）；301 那套是 640x480 的旧值
    assert cal.cx > 600.0 and cal.cy > 450.0
    assert cal.calibrated
    assert cal.frame_id == 'camera_optical_frame'
    assert len(cal.dist_coeffs) == 5


def test_k_row_is_camera_info_layout():
    cal = load_calibration(REPO_CALIBRATION)
    row = cal.k_row()
    assert len(row) == 9
    assert row == [cal.fx, 0.0, cal.cx, 0.0, cal.fy, cal.cy, 0.0, 0.0, 1.0]


def test_default_path_finds_source_tree_calibration():
    path = default_calibration_path()
    assert path, '默认标定路径必须能找到 camera_measured.yaml，不能靠内置默认内参'
    assert path.endswith('camera_measured.yaml')


# ---------------- 尺寸校验（这次事故的核心）----------------

def test_size_mismatch_is_rejected():
    """640x480 采集配 1280x960 标定 = 内参完全失效，必须拒绝。"""
    cal = load_calibration(REPO_CALIBRATION)
    assert cal.check_size(1280, 960) == ''
    message = cal.check_size(640, 480)
    assert message, '尺寸不一致必须给出可展示的错误'
    assert '1280x960' in message and '640x480' in message


# ---------------- 结构校验 ----------------

def test_missing_file_raises():
    with pytest.raises(CalibrationError):
        load_calibration('/nonexistent/camera.yaml')


def test_empty_path_raises():
    with pytest.raises(CalibrationError):
        load_calibration('')


def test_missing_field_names_the_field(tmp_path):
    text = GOOD.replace('image_width: 1280\n', '')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert 'image_width' in str(info.value)


def test_short_matrix_rejected(tmp_path):
    text = GOOD.replace('[690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]',
                        '[690.0, 0, 640.0, 0, 690.0, 480.0]')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert 'camera_matrix' in str(info.value)


def test_negative_focal_rejected(tmp_path):
    text = GOOD.replace('[690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]',
                        '[-690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert 'fx/fy' in str(info.value)


def test_principal_point_outside_image_rejected(tmp_path):
    text = GOOD.replace('[690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]',
                        '[690.0, 0, 500.0, 0, 690.0, 480.0, 0, 0, 1]')
    text = text.replace('image_width: 1280', 'image_width: 400')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert '主点' in str(info.value)


def test_skew_matrix_rejected(tmp_path):
    text = GOOD.replace('[690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1]',
                        '[690.0, 0.5, 640.0, 0, 690.0, 480.0, 0, 0, 1]')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert 'camera_matrix' in str(info.value)


def test_bad_distortion_length_rejected(tmp_path):
    text = GOOD.replace('[0.02, -0.04, 0.0005, -0.0004, 0]', '[0.02, -0.04, 0.0005]')
    with pytest.raises(CalibrationError) as info:
        load_calibration(write(tmp_path, text))
    assert 'dist_coeffs' in str(info.value)


def test_non_finite_rejected(tmp_path):
    text = GOOD.replace('[0.02, -0.04, 0.0005, -0.0004, 0]', '[.nan, -0.04, 0.0005, -0.0004, 0]')
    with pytest.raises(CalibrationError):
        load_calibration(write(tmp_path, text))


def test_not_a_mapping_rejected(tmp_path):
    with pytest.raises(CalibrationError):
        load_calibration(write(tmp_path, '- 1\n- 2\n'))


def test_uncalibrated_flag_is_preserved(tmp_path):
    cal = load_calibration(write(tmp_path, GOOD.replace('calibrated: true', 'calibrated: false')))
    assert cal.calibrated is False


# ---------------- 回归：脚本里不得再硬编码内参 ----------------

def test_usb_camera_pub_has_no_hardcoded_intrinsics():
    """改造前 usb_camera_pub.py 把 640x480 时代的内参写成 argparse 默认值。

    这条测试直接扫源码：那几个数一旦回来，就重新变成"两套内参"。
    """
    script = os.path.normpath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'usb_camera_pub.py'))
    source = open(script, encoding='utf-8').read()
    for legacy in ('688.0191783510085', '687.6319730382172',
                   '301.12863564555886', '260.13517419791515'):
        assert legacy not in source, f'硬编码内参回来了：{legacy}'
    assert 'default=640' not in source and 'default=480' not in source, \
        '分辨率默认值不能再写死 640x480'
    assert 'load_calibration' in source and 'check_size' in source, \
        '必须从标定文件加载并做尺寸校验'


# ---------------- 主点解析（审查项 6）----------------

def test_resolve_cx_uses_calibration_when_unset():
    from camera_calibration import resolve_cx_px

    cal = load_calibration(REPO_CALIBRATION)
    assert resolve_cx_px(0.0, cal) == pytest.approx(cal.cx)
    assert resolve_cx_px(None, cal) == pytest.approx(cal.cx)
    assert resolve_cx_px(float('nan'), cal) == pytest.approx(cal.cx)


def test_resolve_cx_respects_explicit_value():
    from camera_calibration import resolve_cx_px

    assert resolve_cx_px(320.0, None) == pytest.approx(320.0)


def test_resolve_cx_without_calibration_refuses_legacy_default():
    from camera_calibration import CalibrationError, resolve_cx_px

    with pytest.raises(CalibrationError):
        resolve_cx_px(0.0, None)
