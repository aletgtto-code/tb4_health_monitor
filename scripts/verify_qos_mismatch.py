#!/usr/bin/env python3
"""验证 ROS 2 QoS 兼容规则：BEST_EFFORT 发布者 vs RELIABLE 订阅者（错配断流）vs SensorDataQoS（正常连通）"""

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

try:
    from rclpy.qos_event import SubscriptionEventCallbacks
except Exception:
    SubscriptionEventCallbacks = None


class QosMismatchVerifier(Node):
    def __init__(self):
        super().__init__("qos_mismatch_verifier")
        self.pub_count = 0
        self.reliable_rx = 0
        self.sensor_rx = 0
        self.incompat_events = 0

        topic = "/qos_mismatch_demo"
        best_effort_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub = self.create_publisher(LaserScan, topic, best_effort_qos)

        kwargs = {}
        if SubscriptionEventCallbacks is not None:
            kwargs["event_callbacks"] = SubscriptionEventCallbacks(
                incompatible_qos=self._on_incompat
            )

        self.sub_reliable = self.create_subscription(
            LaserScan, topic, self._on_reliable, reliable_qos, **kwargs
        )
        self.sub_sensor = self.create_subscription(
            LaserScan, topic, self._on_sensor, qos_profile_sensor_data
        )
        self.timer = self.create_timer(0.1, self._on_timer)

    def _on_incompat(self, event):
        self.incompat_events += event.total_count_change

    def _on_reliable(self, _msg):
        self.reliable_rx += 1

    def _on_sensor(self, _msg):
        self.sensor_rx += 1

    def _on_timer(self):
        self.pub.publish(LaserScan())
        self.pub_count += 1


def main():
    rclpy.init()
    node = QosMismatchVerifier()
    try:
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < 3.2:
            rclpy.spin_once(node, timeout_sec=0.05)

        passed = (node.pub_count >= 20) and (node.reliable_rx == 0) and (node.sensor_rx >= 15)
        print("============================================================")
        print(f"Publisher (BEST_EFFORT) 发送帧数      : {node.pub_count}")
        print(f"Subscriber A (RELIABLE 错配) 收到帧数  : {node.reliable_rx} (incompatible_qos 事件: {node.incompat_events})")
        print(f"Subscriber B (SensorDataQoS) 收到帧数 : {node.sensor_rx}")
        print(f"验收结论                              : {'✅ PASS (复现静默断流并验证 SensorDataQoS 兼容)' if passed else '❌ FAIL'}")
        print("============================================================")
        sys.exit(0 if passed else 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
