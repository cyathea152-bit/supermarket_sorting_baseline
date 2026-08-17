#!/usr/bin/env python3
"""Independent final /cmd_vel owner for V3 R1.5."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from common.base_supervisor import BaseVelocitySupervisor


class BaseCommandSupervisorNode(Node):
    def __init__(self):
        super().__init__("base_command_supervisor")
        self.supervisor = BaseVelocitySupervisor()
        self.last_status = None
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 5)
        self.create_subscription(
            Twist,
            "/baseline/cmd_vel_desired",
            self.desired_cb,
            10,
        )
        self.create_subscription(
            LaserScan,
            "/slamware_ros_sdk_server_node/scan",
            self.scan_cb,
            10,
        )
        self.timer = self.create_timer(
            1.0 / self.supervisor.config.publish_hz,
            self.tick,
        )
        self.get_logger().info(
            "BaseCommandSupervisor owns /cmd_vel; desired TTL=0.25s; "
            "LaserScan gate=clustered fail-closed"
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def desired_cb(self, message):
        if not self.supervisor.receive_desired(
            linear=message.linear.x,
            angular=message.angular.z,
            stamp=self.now(),
        ):
            self.get_logger().warning("BASE_COMMAND_REJECTED = NONFINITE")

    def scan_cb(self, message):
        self.supervisor.laser_gate.update(
            ranges=message.ranges,
            angle_min=message.angle_min,
            angle_increment=message.angle_increment,
            received_at=self.now(),
            range_min=message.range_min,
            range_max=message.range_max,
        )

    def tick(self):
        output = self.supervisor.tick(now=self.now())
        if output.status != self.last_status:
            message = (
                f"BASE_SUPERVISOR = {output.status}; front_min_m="
                f"{self.supervisor.laser_gate.front_min_m}; "
                f"all_min_m={self.supervisor.laser_gate.all_min_m}"
            )
            # rclpy severity is fixed at each source callsite.
            if output.status in {"PASS", "LASER_SLOW", "COMMAND_ZERO"}:
                self.get_logger().info(message)
            else:
                self.get_logger().warning(message)
            self.last_status = output.status
        command = Twist()
        command.linear.x = output.linear_x
        command.angular.z = output.angular_z
        self.cmd_vel_pub.publish(command)

    def publish_shutdown_zero(self):
        self.supervisor.force_zero()
        zero = Twist()
        for _ in range(5):
            self.cmd_vel_pub.publish(zero)

    def destroy_node(self):
        self.publish_shutdown_zero()
        return super().destroy_node()


def main():
    rclpy.init()
    node = BaseCommandSupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
