#!/usr/bin/env python3
"""Bench-only TRANSFER scan requests. Not installed in robot run by launch guard."""
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class BenchScanner(Node):
    def __init__(self):
        super().__init__('nvwa_bench_scanner')
        rate = float(self.declare_parameter('rate_hz', 2.0).value)
        zone = str(self.declare_parameter('zone', 'transfer_01').value)
        if not (0.2 <= rate <= 2.0) or zone != 'transfer_01':
            raise ValueError('Bench scanner only permits TRANSFER / transfer_01 at 0.2..2Hz')
        self.payload = json.dumps({'kind': 'TRANSFER', 'zone': zone})
        self.pub = self.create_publisher(String, '/nuwa/vision/request', 10)
        self.timer = self.create_timer(1.0/rate, self.send)
        self.get_logger().info('BENCH_ONLY auto TRANSFER, no robot motion or grasp authorization')

    def send(self):
        msg = String(); msg.data = self.payload
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = BenchScanner()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
