"""BR-side observer for advisory inventory labels shown by TR."""
import json

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nvwa_interfaces.msg import TrInventory
from rclpy.node import Node
from std_msgs.msg import String

from .inventory_protocol import InventoryConsensus


class TrInventoryObserver(Node):
    def __init__(self):
        super().__init__("br_tr_inventory_observer")
        camera = self.declare_parameter("camera_id", "").value
        frame = self.declare_parameter("optical_frame", "").value
        width = int(self.declare_parameter("image_width", 0).value)
        height = int(self.declare_parameter("image_height", 0).value)
        family = self.declare_parameter("tag_family", "tag36h11").value
        input_topic = self.declare_parameter(
            "input_topic", "/br/diagnostics/tr_inventory_tag").value
        output_topic = self.declare_parameter(
            "output_topic", "/br/vision/tr_inventory").value
        health_topic = self.declare_parameter(
            "health_topic", "/br/diagnostics/tr_observation_health").value
        ttl_ms = int(self.declare_parameter("ttl_ms", 300).value)
        min_frames = int(self.declare_parameter("min_frames", 3).value)
        min_span_ms = int(self.declare_parameter("min_span_ms", 100).value)
        max_gap_ms = int(self.declare_parameter("max_gap_ms", 180).value)
        min_edge_px = float(self.declare_parameter("min_quad_edge_px", 12.).value)
        min_area_px = float(self.declare_parameter("min_quad_area_px", 144.).value)

        if (not camera or not frame or not input_topic.startswith("/br/diagnostics/")
                or not output_topic.startswith("/br/vision/")
                or not health_topic.startswith("/br/diagnostics/")
                or len({input_topic, output_topic, health_topic}) != 3):
            raise ValueError("Explicit BR diagnostic input and isolated output topics required")
        self.core = InventoryConsensus(
            camera, frame, width, height, tag_family=family, ttl_ms=ttl_ms,
            min_frames=min_frames, min_span_ms=min_span_ms, max_gap_ms=max_gap_ms,
            min_edge_px=min_edge_px, min_area_px=min_area_px)
        self.pub = self.create_publisher(TrInventory, output_topic, 10)
        self.health_pub = self.create_publisher(DiagnosticArray, health_topic, 10)
        self.sub = self.create_subscription(String, input_topic, self.receive, 10)
        self.timer = self.create_timer(.02, self.expire)
        self.last_state = None
        self.get_logger().info(
            "read-only advisory inventory observer; no mission/controller output")

    def publish_state(self, state):
        msg = TrInventory()
        msg.header.frame_id = state.frame_id or self.core.frame_id
        if state.stamp_ns > 0:
            msg.header.stamp.sec = state.stamp_ns // 1_000_000_000
            msg.header.stamp.nanosec = state.stamp_ns % 1_000_000_000
        msg.camera_id = state.camera_id or self.core.camera_id
        msg.tag_family = state.tag_family
        msg.tag_id = state.tag_id
        msg.reported_red_count = state.red_count
        msg.reported_blue_count = state.blue_count
        msg.reported_top_count = state.top_count
        msg.reported_total_count = state.total_count
        msg.confirmations = state.confirmations
        msg.valid = state.valid
        msg.advisory_only = True
        msg.physical_inventory_verified = False
        msg.display_freshness_verified = False
        msg.reason = state.reason
        self.pub.publish(msg)

        out = DiagnosticArray()
        out.header = msg.header
        status = DiagnosticStatus()
        status.name = "tr_inventory_observation"
        status.hardware_id = msg.camera_id
        status.level = DiagnosticStatus.OK if state.valid else DiagnosticStatus.WARN
        status.message = state.reason
        for key, value in (
            ("valid", str(state.valid).lower()),
            ("advisory_only", "true"),
            ("physical_inventory_verified", "false"),
            ("display_freshness_verified", "false"),
            ("confirmations", str(state.confirmations)),
            ("tag_id", str(state.tag_id)),
            ("camera_id", msg.camera_id),
            ("optical_frame", msg.header.frame_id),
        ):
            item = KeyValue()
            item.key, item.value = key, value
            status.values.append(item)
        out.status.append(status)
        self.health_pub.publish(out)
        self.last_state = state

    def receive(self, message):
        now = self.get_clock().now().nanoseconds
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            state = self.core.reject("INVALID_JSON")
        else:
            state = self.core.observe(payload, now)
        self.publish_state(state)

    def expire(self):
        state = self.core.current(self.get_clock().now().nanoseconds)
        if state != self.last_state:
            self.publish_state(state)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrInventoryObserver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
