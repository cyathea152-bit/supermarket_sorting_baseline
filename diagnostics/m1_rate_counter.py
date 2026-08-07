import statistics
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan


class Counter(Node):
    def __init__(self):
        super().__init__("m1_rate_counter")
        self.times = {"rgb": [], "scan": []}
        self.create_subscription(
            Image,
            "/head_camera/color/image_raw",
            lambda _msg: self.times["rgb"].append(time.monotonic()),
            10,
        )
        self.create_subscription(
            LaserScan,
            "/slamware_ros_sdk_server_node/scan",
            lambda _msg: self.times["scan"].append(time.monotonic()),
            10,
        )


rclpy.init()
node = Counter()
started = time.monotonic()
while time.monotonic() - started < 35.0:
    rclpy.spin_once(node, timeout_sec=0.1)
elapsed = time.monotonic() - started
for name, values in node.times.items():
    intervals = [b - a for a, b in zip(values, values[1:])]
    print(
        name,
        "count=", len(values),
        "elapsed=", round(elapsed, 3),
        "rate=", round(len(values) / elapsed, 3),
        "min=", round(min(intervals), 4) if intervals else None,
        "max=", round(max(intervals), 4) if intervals else None,
        "std=", round(statistics.pstdev(intervals), 5) if intervals else None,
    )
node.destroy_node()
rclpy.shutdown()
