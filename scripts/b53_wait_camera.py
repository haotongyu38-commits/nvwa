"""Wait for fresh, non-empty RealSense messages before launching the viewer."""
import argparse
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--depth", action="store_true")
    parser.add_argument("--seconds", type=float, default=15)
    args = parser.parse_args()

    topics = ["/br/wrist/color/image_raw"]
    if args.depth:
        topics.append("/br/wrist/aligned_depth_to_color/image_raw")
    pending = set(topics)

    def receive(topic, msg):
        if msg.width and msg.height and len(msg.data) >= msg.step * msg.height > 0:
            pending.discard(topic)

    rclpy.init()
    node = rclpy.create_node("b53_camera_readiness", enable_rosout=False)
    try:
        for topic in topics:
            node.create_subscription(
                Image, topic, lambda msg, name=topic: receive(name, msg), qos_profile_sensor_data
            )
        end = time.monotonic() + args.seconds
        while pending and rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pending:
            print("[B53] Camera startup timed out waiting for " + ", ".join(sorted(pending)), flush=True)
            return 1
        print("[B53] Camera streams ready: " + ", ".join(topics), flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
