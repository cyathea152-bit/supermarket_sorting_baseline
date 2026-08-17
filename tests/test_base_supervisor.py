import math
import unittest

import numpy as np

from common.base_supervisor import BaseVelocitySupervisor, SupervisorConfig


def clear_scan(supervisor, stamp=1.0):
    supervisor.laser_gate.update(
        ranges=np.full(360, 2.0),
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / 360.0,
        received_at=stamp,
    )


class BaseVelocitySupervisorTests(unittest.TestCase):
    def test_fails_closed_without_fresh_desired_command(self):
        supervisor = BaseVelocitySupervisor()
        self.assertEqual(supervisor.tick(now=1.0).status, "COMMAND_TIMEOUT")

    def test_fails_closed_when_scan_is_stale(self):
        supervisor = BaseVelocitySupervisor()
        supervisor.receive_desired(linear=0.2, angular=0.0, stamp=1.0)
        output = supervisor.tick(now=1.1)
        self.assertEqual(output.status, "LASER_SCAN_STALE")
        self.assertEqual((output.linear_x, output.angular_z), (0.0, 0.0))

    def test_fresh_command_is_acceleration_limited(self):
        supervisor = BaseVelocitySupervisor()
        clear_scan(supervisor)
        supervisor.receive_desired(linear=0.4, angular=0.0, stamp=1.0)
        output = supervisor.tick(now=1.1)
        self.assertEqual(output.status, "PASS")
        self.assertAlmostEqual(
            output.linear_x,
            SupervisorConfig().max_linear_acc_mps2
            / SupervisorConfig().publish_hz,
        )

    def test_command_timeout_stops_immediately(self):
        supervisor = BaseVelocitySupervisor()
        clear_scan(supervisor)
        supervisor.receive_desired(linear=0.2, angular=0.0, stamp=1.0)
        self.assertGreater(supervisor.tick(now=1.1).linear_x, 0.0)
        output = supervisor.tick(now=1.3)
        self.assertEqual(output.status, "COMMAND_TIMEOUT")
        self.assertEqual(output.linear_x, 0.0)

    def test_clustered_front_obstacle_stops_immediately(self):
        supervisor = BaseVelocitySupervisor()
        ranges = np.full(360, 2.0)
        ranges[179:182] = 0.4
        supervisor.laser_gate.update(
            ranges=ranges,
            angle_min=-math.pi,
            angle_increment=2.0 * math.pi / 360.0,
            received_at=1.0,
        )
        supervisor.receive_desired(linear=0.2, angular=0.0, stamp=1.0)
        output = supervisor.tick(now=1.1)
        self.assertEqual(output.status, "LASER_HARD_STOP")
        self.assertEqual(output.linear_x, 0.0)


if __name__ == "__main__":
    unittest.main()
