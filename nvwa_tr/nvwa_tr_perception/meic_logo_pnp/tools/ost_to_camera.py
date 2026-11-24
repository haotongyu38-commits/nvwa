#!/usr/bin/env python3
"""把 ROS camera_calibration 产出的 ost.yaml 转成本包使用的 camera_measured.yaml。

用法:
  python3 tools/ost_to_camera.py ost.yaml -o config/camera_measured.yaml
  python3 tools/ost_to_camera.py ost.yaml -o out.yaml --scale 0.5   # 1280x960 -> 640x480

ost.yaml 里 camera_matrix 是 rows/cols/data 结构，本包要的是一行 9 个数；
图像尺寸必须和实际运行时一致，否则内参失效（本包会直接拒绝不匹配的帧）。
"""
import argparse
import sys

import yaml


def flatten(node):
    if isinstance(node, dict) and 'data' in node:
        return [float(v) for v in node['data']]
    if isinstance(node, (list, tuple)):
        return [float(v) for v in node]
    raise ValueError('无法解析矩阵节点: %r' % (node,))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('ost', help='cameracalibrator 输出的 ost.yaml')
    ap.add_argument('-o', '--output', required=True)
    ap.add_argument('--scale', type=float, default=1.0,
                    help='按分辨率缩放内参（0.5 = 1280x960 标定转 640x480 使用）')
    ap.add_argument('--frame-id', default='camera_optical_frame')
    args = ap.parse_args()

    with open(args.ost, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    k = flatten(data['camera_matrix'])
    d = flatten(data['distortion_coefficients'])
    w = int(round(int(data['image_width']) * args.scale))
    h = int(round(int(data['image_height']) * args.scale))
    if len(k) != 9:
        sys.exit('camera_matrix 不是 9 个元素')
    # 分辨率缩放：fx/cx 乘 s，fy/cy 也乘 s；skew 和最后一行保持原样
    k = [k[0] * args.scale, k[1], k[2] * args.scale,
         k[3], k[4] * args.scale, k[5] * args.scale,
         k[6], k[7], k[8]]
    model = data.get('distortion_model', 'plumb_bob')
    if model not in ('plumb_bob', 'rational_polynomial'):
        sys.exit('只支持 plumb_bob/rational_polynomial，当前: %s' % model)
    if len(d) < 5:
        d = d + [0.0] * (5 - len(d))

    out = ['# 由 camera_calibration 标定生成（tools/ost_to_camera.py）',
           '# 分辨率 %dx%d —— 运行时采集尺寸必须一致，否则内参失效。' % (w, h),
           'calibrated: true',
           'image_width: %d' % w,
           'image_height: %d' % h,
           'camera_matrix: [%.12g, %.12g, %.12g,' % (k[0], k[1], k[2]),
           '                %.12g, %.12g, %.12g,' % (k[3], k[4], k[5]),
           '                %.12g, %.12g, %.12g]' % (k[6], k[7], k[8]),
           'distortion_model: %s' % model,
           'dist_coeffs: [%.12g, %.12g, %.12g, %.12g, %.12g]'
           % (d[0], d[1], d[2], d[3], d[4]),
           'frame_id: %s' % args.frame_id,
           '']
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out))
    print('已写入 %s (%dx%d, fx=%.3f fy=%.3f)' % (args.output, w, h, k[0], k[4]))


if __name__ == '__main__':
    main()
