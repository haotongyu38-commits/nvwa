#!/usr/bin/env python3
"""把 pb2025_robot_description 的 xmacro 模型转成 URDF 并打印到 stdout。

为什么需要这个脚本：上游 `robot_description_launch.py` 依赖
`joint_state_publisher`（自研分支）和 `nav2_common` 的 RewrittenYaml，
只为了拿一份 URDF 就把整条链拖进来不划算。这里只复用上游真正不可替代的部分：
xmacro -> SDF -> URDF（`xmacro` + `sdformat_tools`）。

TF 来源（都来自上游模型文件，不是我们编的）：
    base_footprint --0 0 0.077--> chassis --0.0496 0.0936 0.435--> front_mid360
"""
import argparse
import os
import sys


def build_urdf(xmacro_name: str) -> str:
    from ament_index_python.packages import get_package_share_directory
    from sdformat_tools.urdf_generator import UrdfGenerator
    from xmacro.xmacro4sdf import XMLMacro4sdf

    share = get_package_share_directory("pb2025_robot_description")
    path = os.path.join(share, "resource", "xmacro", xmacro_name)
    if not os.path.exists(path):
        raise SystemExit(f"找不到 xmacro 文件: {path}")

    macro = XMLMacro4sdf()
    macro.set_xml_file(path)
    macro.generate()
    generator = UrdfGenerator()
    generator.parse_from_sdf_string(macro.to_string())
    return generator.to_string()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--xmacro", default="pb2025_sentry_robot.sdf.xmacro",
                    help="pb2025_robot_description/resource/xmacro 下的文件名")
    ap.add_argument("--out", default="", help="输出文件；留空打印到 stdout")
    args = ap.parse_args()

    urdf = build_urdf(args.xmacro)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as fh:
            fh.write(urdf)
        print(f"URDF 已写入 {args.out}（{len(urdf)} 字节）", file=sys.stderr)
    else:
        sys.stdout.write(urdf)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
