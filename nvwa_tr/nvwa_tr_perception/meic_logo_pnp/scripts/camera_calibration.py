#!/usr/bin/env python3
"""相机标定的**唯一来源**（纯逻辑，不 import rclpy）。

为什么需要这个模块
------------------
改造前 `usb_camera_pub.py` 把内参硬编码成 argparse 默认值
（`fx=688.02 fy=687.63 cx=301.13 cy=260.14`，对应 640×480），
而仓库真正实测的标定在 `config/camera_measured.yaml`
（`fx=690.42 fy=690.60 cx=626.73 cy=508.63`，1280×960）。于是：

* `logo_pnp` 用真实标定，测距准；
* 通过 ROS 话题发布出去的 `CameraInfo` 却是另一套参数；
* 谁订阅这条 `CameraInfo` 谁就拿到错的主点和焦距 ——
  servo / detector 的距离与横向误差会整体偏掉，而且**没有任何报错**。

本模块把标定收敛成一个不可变对象，并提供"采集尺寸必须与标定尺寸一致"的硬校验：
尺寸不一致时 K 完全失效，宁可拒绝启动，也不能带着错内参跑。
"""

from dataclasses import dataclass
import math
import os
from typing import List, Tuple

import yaml

DEFAULT_DISTORTION_MODEL = 'plumb_bob'
DEFAULT_FRAME_ID = 'camera_optical_frame'


class CalibrationError(ValueError):
    """标定文件不可用。消息必须能直接指导修法。"""


@dataclass(frozen=True)
class Calibration:
    image_width: int
    image_height: int
    fx: float
    fy: float
    cx: float
    cy: float
    dist_coeffs: Tuple[float, ...]
    distortion_model: str = DEFAULT_DISTORTION_MODEL
    frame_id: str = DEFAULT_FRAME_ID
    calibrated: bool = False
    source: str = ''

    def k_row(self) -> List[float]:
        """sensor_msgs/CameraInfo.k 的 9 个元素（行优先）。"""
        return [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]

    def size_matches(self, width: int, height: int) -> bool:
        return self.image_width == int(width) and self.image_height == int(height)

    def check_size(self, width: int, height: int) -> str:
        """尺寸一致返回空串，否则返回可直接展示的错误说明。"""
        if self.size_matches(width, height):
            return ''
        return (
            f'采集尺寸 {int(width)}x{int(height)} 与标定尺寸 '
            f'{self.image_width}x{self.image_height} 不一致：'
            f'{self.source or "标定"} 的 fx/fy/cx/cy 在这种分辨率下完全无效，'
            f'拒绝以错内参发布 CameraInfo')


def _require(mapping, key, source):
    if key not in mapping:
        raise CalibrationError(f'{source} 缺少字段 `{key}`')
    return mapping[key]


def _as_finite_float(value, name, source) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise CalibrationError(f'{source} 的 `{name}` 不是数字：{value!r}')
    if not math.isfinite(number):
        raise CalibrationError(f'{source} 的 `{name}` 不是有限数：{value!r}')
    return number


def load_calibration(path: str) -> Calibration:
    """从 yaml 读取标定。任何结构问题都抛 CalibrationError（含字段名）。"""
    if not path:
        raise CalibrationError('未指定标定文件路径')
    if not os.path.isfile(path):
        raise CalibrationError(f'标定文件不存在：{path}')
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            raw = yaml.safe_load(handle)
    except yaml.YAMLError as exc:
        raise CalibrationError(f'标定文件不是合法 yaml：{path}（{exc}）')
    if not isinstance(raw, dict):
        raise CalibrationError(f'标定文件内容不是映射：{path}')
    source = path

    width = int(_as_finite_float(_require(raw, 'image_width', source), 'image_width', source))
    height = int(_as_finite_float(_require(raw, 'image_height', source), 'image_height', source))
    if width <= 0 or height <= 0:
        raise CalibrationError(f'{source} 的标定分辨率非法：{width}x{height}')

    matrix = _require(raw, 'camera_matrix', source)
    if not isinstance(matrix, (list, tuple)) or len(matrix) != 9:
        raise CalibrationError(f'{source} 的 `camera_matrix` 必须是 9 个数，实际 {matrix!r}')
    values = [_as_finite_float(v, 'camera_matrix', source) for v in matrix]
    fx, cx, fy, cy = values[0], values[2], values[4], values[5]
    # 只允许标准的无倾斜内参矩阵：k[1]/k[3] 非零说明标定文件不是我们期望的格式
    if abs(values[1]) > 1e-9 or abs(values[3]) > 1e-9 or abs(values[6]) > 1e-9 \
            or abs(values[7]) > 1e-9 or abs(values[8] - 1.0) > 1e-9:
        raise CalibrationError(f'{source} 的 `camera_matrix` 不是标准内参矩阵：{matrix!r}')
    if fx <= 0.0 or fy <= 0.0:
        raise CalibrationError(f'{source} 的 fx/fy 必须为正：fx={fx} fy={fy}')
    if not (0.0 < cx < width) or not (0.0 < cy < height):
        raise CalibrationError(
            f'{source} 的主点 ({cx}, {cy}) 落在图像 {width}x{height} 之外')

    distortion = raw.get('dist_coeffs', [])
    if not isinstance(distortion, (list, tuple)):
        raise CalibrationError(f'{source} 的 `dist_coeffs` 必须是列表，实际 {distortion!r}')
    if len(distortion) not in (0, 4, 5, 8, 12, 14):
        raise CalibrationError(
            f'{source} 的 `dist_coeffs` 长度 {len(distortion)} 不是 OpenCV 支持的长度')
    coeffs = tuple(_as_finite_float(v, 'dist_coeffs', source) for v in distortion)

    return Calibration(
        image_width=width,
        image_height=height,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        dist_coeffs=coeffs,
        distortion_model=str(raw.get('distortion_model', DEFAULT_DISTORTION_MODEL)),
        frame_id=str(raw.get('frame_id', DEFAULT_FRAME_ID)),
        calibrated=bool(raw.get('calibrated', False)),
        source=source,
    )


def default_calibration_path() -> str:
    """依次找一个可信的标定文件：安装目录 -> 源码树。

    找不到就返回空串，让调用方显式报错，**不内置任何默认内参**：
    内置默认值正是上一次"两套内参"事故的根源。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        # install/meic_logo_pnp/lib/meic_logo_pnp/ -> install/meic_logo_pnp/share/...
        os.path.join(here, '..', '..', 'share', 'meic_logo_pnp', 'config',
                     'camera_measured.yaml'),
        # 源码树：.../meic_logo_pnp/scripts/ -> .../meic_logo_pnp/config/...
        os.path.join(here, '..', 'config', 'camera_measured.yaml'),
    ]
    for candidate in candidates:
        resolved = os.path.normpath(candidate)
        if os.path.isfile(resolved):
            return resolved
    return ''


def resolve_cx_px(configured_cx, calibration=None) -> float:
    """控制用的图像主点：显式配置优先，否则取标定文件。

    `configured_cx <= 0` 表示"没配"——此时**必须**有标定文件，
    否则宁可不给数，也不退回 640×480 时代的 301.13。
    """
    if configured_cx is not None:
        try:
            value = float(configured_cx)
        except (TypeError, ValueError):
            raise CalibrationError(f'image_cx_px 不是数字：{configured_cx!r}')
        if math.isfinite(value) and value > 0.0:
            return value
    if calibration is None:
        raise CalibrationError(
            'image_cx_px <= 0 且没有可用标定文件：拒绝使用内置默认主点')
    return float(calibration.cx)
