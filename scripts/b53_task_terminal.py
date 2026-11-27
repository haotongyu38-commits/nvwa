#!/usr/bin/env python3
"""Read-only B53 diagnostic terminal. Never publishes motion/task commands."""
import argparse
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray
from nvwa_interfaces.msg import TowerState


def fields(s):
    return {v.key: v.value for v in s.values}


class Monitor(Node):
    def __init__(self, args):
        super().__init__("b53_task_terminal")
        self.args = args
        self.frame = None
        self.rx = 0.
        self.ref = None
        self.stats = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(DiagnosticArray, "/br/diagnostics/b53_task_preview", self.on_frame, qos)
        self.create_subscription(DiagnosticArray, "/br/diagnostics/box_pipeline_stats", self.on_stats, qos)
        self.create_subscription(TowerState, "/br/tower/finished_reference", self.on_ref, 10)
        self.create_timer(.2, self.draw)

    def on_frame(self, m):
        if m.status and m.status[0].name == "b53/frame" and fields(m.status[0]).get("execution_authorized") == "false":
            self.frame, self.rx = m, time.monotonic()

    def on_stats(self, m):
        self.stats = fields(m.status[0]) if m.status else {}

    def on_ref(self, m):
        if (self.args.tower_id and m.tower_id == self.args.tower_id and
                m.site_id == m.tower_id and m.header.frame_id == "map" and
                m.verified and m.state_version > 0 and .8 <= m.confidence <= 1 and
                m.top_orientation in ("RED_UP", "BLUE_UP") and
                (self.ref is None or m.state_version > self.ref.state_version)):
            self.ref = m

    def draw(self):
        lines = ["B53 视觉任务诊断  |  只读 / 不授权执行", "=" * 65]
        fps = lambda key: self.stats.get(key, "?")[:5]
        lines.append(f"Pose {fps('pose_completed_fps')} FPS  Seg {fps('seg_completed_fps')} FPS  Geo {fps('geometry_fps')} FPS")
        target = self.args.target_up
        source = "手动测试目标" if target else "未提供"
        if self.ref is not None:
            if target and target != self.ref.top_orientation:
                target, source = None, "手动目标与参考冲突"
            else:
                target, source = self.ref.top_orientation, f"塔{self.ref.tower_id} 已验证参考 v{self.ref.state_version}"
            lines.append("参考层序: " + " / ".join(self.ref.layers_bottom_to_top))
        lines.append(f"指定塔: {self.args.tower_id or '未指定'} | 目标: {target or 'UNKNOWN'} ({source})")
        lines.append("未建立现场塔身份关联；仅比较当前候选与指定目标。")
        m = self.frame
        stamp = (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec) if m else 0
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9 if m else 999
        if not m or not 0 <= age <= .5 or time.monotonic() - self.rx > .5:
            lines.append("等待新鲜 RGB-D 证据 / STALE — 不提供任务结论")
        else:
            f = fields(m.status[0])
            lines.append(f"帧 {f.get('sequence')}  age={age*1000:.0f}ms | 合并过滤 Pose={f.get('merged_pose')} Seg={f.get('merged_seg')}")
            lines.append(f.get("geometry", "NO_GEOMETRY"))
            lines.append(f"尺寸排除 Pose={f.get('size_rejected_pose','?')} 实例={f.get('size_rejected_seg','?')} | 未关联 top={f.get('unresolved_top','?')}")
            lines.append("假设: 相机水平=" + f.get("level_assumed", "?") + "  对置双色模型=" + f.get("split_assumed", "?"))
            candidates = []
            top_count = 0
            for s in m.status[1:]:
                d = fields(s)
                name = {"0":"红塔基", "1":"蓝塔基", "2":"塔顶"}.get(d.get("class_id"), "?")
                lines.append(f"#{s.name.rsplit('/',1)[-1]} {name} 棱段 {d.get('longest_mm','?')}mm / 面边界 {d.get('outline_mm','?')}mm  面 {d.get('planes','?')}")
                if d.get("top_rejected") == "true":
                    lines.append(f"    排除 top200: 支持跨度 {d.get('supported_span_mm','?')}mm")
                if d.get("top_candidate") == "true":
                    top_count += 1
                    up = d.get("up", "UNKNOWN")
                    lines.append(f"    颜色朝上: {up} | {d.get('orientation_reason','?')}")
                    if up != "UNKNOWN":
                        candidates.append(d)
                        if target:
                            angle = float(d["red_angle_deg" if target == "RED_UP" else "blue_angle_deg"])
                            local = ("方向匹配 / 无需翻转" if up == target and 0 <= angle <= 5.1 else
                                     "约90°翻转" if 84.9 <= angle <= 95.1 else
                                     "约180°翻转" if 174.9 <= angle <= 180.1 else "UNKNOWN")
                            lines.append(f"    此候选: {local} ({angle:.1f}°)，非全场任务确认")
            if len(candidates) != 1 or top_count != 1 or not target or f.get("unresolved_top") != "0":
                lines.append(f"全场任务: UNKNOWN — 方向已知 {len(candidates)}/{top_count}，未关联 {f.get('unresolved_top','?')}")
            else:
                d = candidates[0]
                angle = float(d["red_angle_deg" if target == "RED_UP" else "blue_angle_deg"])
                if d["up"] == target and 0 <= angle <= 5.1:
                    result = "方向匹配 / 不需要翻转"
                elif 84.9 <= angle <= 95.1:
                    result = "需要约 90° 翻转（候选）"
                elif 174.9 <= angle <= 180.1:
                    result = "需要约 180° 翻转（候选）"
                else:
                    result = "UNKNOWN / 方向证据不充分"
                lines.append(f"任务: {result} | 角度 {angle:.1f}°")
                lines.append("仅局部相机水平假设下的方向比较，非完整塔结构匹配或抓取授权。")
        print("\033[H\033[2J" + "\n".join(lines), flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--target-up", choices=["RED_UP", "BLUE_UP"], default=os.getenv("B53_TARGET_UP") or None)
    p.add_argument("--tower-id", type=int, choices=range(1,9), default=int(os.environ["B53_TARGET_TOWER"]) if os.getenv("B53_TARGET_TOWER") else None)
    a = p.parse_args()
    rclpy.init(args=[])
    n = Monitor(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
