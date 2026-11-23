#!/usr/bin/env python3
"""把 USB 相机包装成 ROS 图像话题，供 servo / detector 订阅。

存在的理由：`logo_pnp --source 2` 是自己开设备，servo 只吃 ROS 话题。
中间缺的就是这一层。没有它，你验 servo 时只能看到 LOST。

发布：
  {ns}/rgb            sensor_msgs/Image          bgr8
  {ns}/camera_info    sensor_msgs/CameraInfo     来自标定文件，**不内置任何默认内参**
默认 ns = /nuwa/camera_head（servo 的默认图像话题就是它）。

内参唯一来源（2026-11 审查修正）
---------------------------------
改造前本脚本把 fx/fy/cx/cy 硬编码成 argparse 默认值
（`fx=688.02 cx=301.13`，640×480 时代的数），与 `config/camera_measured.yaml`
（`fx=690.42 cx=626.73`，1280×960）是两套。结果是：独立 PnP 用真标定测距准，
而这条 ROS 话题发出去的 CameraInfo 是另一套参数，谁订阅谁拿到错主点。

现在只认标定文件：
* `--camera` 缺省自动定位 `camera_measured.yaml`（安装目录 -> 源码树）；
* 请求的采集尺寸默认取标定尺寸；
* 实际帧尺寸与标定尺寸不一致时**拒绝启动**——K 在这种分辨率下完全失效，
  宁可起不来，也不能带着错内参静默运行。
"""
import argparse
import os
import sys

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from camera_calibration import CalibrationError, default_calibration_path, load_calibration


def resolve_device(spec):
    """USB 相机重新插拔后序号会变，'auto' 按 /sys 里的名字找，跳过笔记本内置相机。"""
    if str(spec).isdigit():
        return int(spec)
    import glob
    for path in sorted(glob.glob('/sys/class/video4linux/video*')):
        try:
            name = open(path + '/name').read().strip()
        except OSError:
            continue
        if 'Integrated' in name:
            continue
        if not any(k in name for k in ('USB', 'LRCP', 'U3-')):
            continue
        # 一个相机有两个节点：index=0 是采集口，index=1 是元数据口，
        # 打开元数据口会报 "not a capture device"。
        try:
            if int(open(path + '/index').read().strip()) != 0:
                continue
        except (OSError, ValueError):
            continue
        return int(path.rsplit('video', 1)[1])
    raise RuntimeError('没找到 USB 相机')


class UsbCameraPub(Node):
    def __init__(self, args) -> None:
        super().__init__('usb_camera_pub')
        self.args = args
        try:
            self.cal = load_calibration(args.camera)
        except CalibrationError as exc:
            raise RuntimeError(f'标定不可用：{exc}') from exc
        if not self.cal.calibrated:
            self.get_logger().warn(
                f'标定文件标记 calibrated=false：{self.cal.source}，'
                '内参可能只是名义值，不要用于精度验收')

        # 相机流必须是 **sensor-data(best effort)**：这与 ros2 生态里相机驱动的
        # 惯例一致（realsense / usb_cam 都是 best effort）。用默认可靠 QoS 发布时，
        # 订阅端用 SensorDataQoS 会**收不到任何帧**，现象就是"节点在跑但不出结果"。
        qos = qos_profile_sensor_data
        self.pub = self.create_publisher(Image, f'{args.ns}/rgb', qos)
        self.info_pub = self.create_publisher(CameraInfo, f'{args.ns}/camera_info', qos)
        self.cap = cv2.VideoCapture(resolve_device(args.device))
        if not self.cap.isOpened():
            raise RuntimeError(f'打不开相机 {args.device}')
        # 分辨率要**真的设**：很多 UVC 相机不改就是 640x480，
        # 而 CAP_PROP_FRAME_WIDTH 会骗人（返回 1280 但帧是 640）。
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

        # 以**实际帧尺寸**验收：CAP_PROP_* 不可信，必须先拿一帧看真的多大。
        ok, probe = self.cap.read()
        if not ok:
            raise RuntimeError(f'相机 {args.device} 打不开或取不到帧')
        actual_h, actual_w = probe.shape[:2]
        problem = self.cal.check_size(actual_w, actual_h)
        if problem:
            raise RuntimeError(problem)

        self.frames = 0
        self.create_timer(1.0 / args.fps, self.tick)
        self.get_logger().info(
            f'相机 {args.device} -> {args.ns}/rgb  {actual_w}x{actual_h}@{args.fps}Hz  '
            f'标定 {os.path.basename(self.cal.source)}  '
            f'fx={self.cal.fx:.2f} fy={self.cal.fy:.2f} '
            f'cx={self.cal.cx:.2f} cy={self.cal.cy:.2f} '
            f'frame_id={self.cal.frame_id}')

    def tick(self) -> None:
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('取帧失败', throttle_duration_sec=2.0)
            return
        h, w = frame.shape[:2]
        # 尺寸在运行期变化（切模式/掉线重连）同样会让标定失效，必须显式报出来
        problem = self.cal.check_size(w, h)
        if problem:
            self.get_logger().error(problem, throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.cal.frame_id
        msg.height, msg.width = h, w
        msg.encoding = 'bgr8'
        msg.step = w * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)

        info = CameraInfo()
        info.header = msg.header
        info.width, info.height = w, h
        info.k = self.cal.k_row()
        info.d = list(self.cal.dist_coeffs)
        info.distortion_model = self.cal.distortion_model
        self.info_pub.publish(info)

        self.frames += 1
        if self.frames % 100 == 0:
            self.get_logger().info(f'已发 {self.frames} 帧')


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default='auto', help='auto 或序号')
    # 分辨率默认取**标定尺寸**，不再写死 640x480（那个默认值正是两套内参的来源之一）
    ap.add_argument('--width', type=int, default=None,
                    help='采集宽度，默认取标定文件的 image_width')
    ap.add_argument('--height', type=int, default=None,
                    help='采集高度，默认取标定文件的 image_height')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--ns', default='/nuwa/camera_head')
    ap.add_argument('--camera', default='',
                    help='标定 yaml；默认自动定位 camera_measured.yaml')
    # launch / ros2 run 会追加 --ros-args ...，不能让 argparse 把它们当错误
    args, _ = ap.parse_known_args()

    if not args.camera:
        args.camera = default_calibration_path()
    try:
        cal = load_calibration(args.camera)
    except CalibrationError as exc:
        print(f'[usb_camera_pub] 标定不可用：{exc}', file=sys.stderr)
        raise SystemExit(2)
    if args.width is None:
        args.width = cal.image_width
    if args.height is None:
        args.height = cal.image_height

    rclpy.init()
    node = UsbCameraPub(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
