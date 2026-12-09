"""Unit tests for differential-drive kinematics and odometry math."""

import math
import unittest

from motor_control.kinematics import (
    DiffDriveParams,
    DifferentialDriveKinematics,
    OdometryState,
    rpm_to_rad_per_sec,
)


class TestKinematics(unittest.TestCase):
    def setUp(self) -> None:
        self.kin = DifferentialDriveKinematics(
            DiffDriveParams(wheel_radius=0.0435, track_width=0.182, max_rpm=115.0)
        )

    def test_straight_forward_round_trip(self) -> None:
        targets = self.kin.twist_to_wheel_rpms(linear_x=0.3, angular_z=0.0)
        self.assertAlmostEqual(targets.left_rpm, targets.right_rpm, places=6)
        self.assertGreater(targets.left_rpm, 0.0)

        vx, wz = self.kin.wheel_rpms_to_twist(targets.left_rpm, targets.right_rpm)
        self.assertAlmostEqual(vx, 0.3, places=5)
        self.assertAlmostEqual(wz, 0.0, places=5)

    def test_spin_in_place(self) -> None:
        targets = self.kin.twist_to_wheel_rpms(linear_x=0.0, angular_z=1.0)
        self.assertAlmostEqual(targets.left_rpm, -targets.right_rpm, places=6)
        self.assertLess(targets.left_rpm, 0.0)
        self.assertGreater(targets.right_rpm, 0.0)

        vx, wz = self.kin.wheel_rpms_to_twist(targets.left_rpm, targets.right_rpm)
        self.assertAlmostEqual(vx, 0.0, places=5)
        self.assertAlmostEqual(wz, 1.0, places=5)

    def test_proportional_max_rpm_clamping(self) -> None:
        targets = self.kin.twist_to_wheel_rpms(linear_x=2.0, angular_z=3.0)
        self.assertLessEqual(max(abs(targets.left_rpm), abs(targets.right_rpm)), 115.0001)
        self.assertAlmostEqual(max(abs(targets.left_rpm), abs(targets.right_rpm)), 115.0, places=5)

    def test_integrate_odometry_forward_and_turn(self) -> None:
        state = OdometryState()
        state = self.kin.integrate_odometry(state, linear_x=0.5, angular_z=0.0, dt=2.0)
        self.assertAlmostEqual(state.x, 1.0, places=6)
        self.assertAlmostEqual(state.y, 0.0, places=6)
        self.assertAlmostEqual(state.theta, 0.0, places=6)

        state = self.kin.integrate_odometry(state, linear_x=0.0, angular_z=math.pi / 2.0, dt=1.0)
        self.assertAlmostEqual(state.theta, math.pi / 2.0, places=6)

    def test_rpm_to_rad_per_sec(self) -> None:
        self.assertAlmostEqual(rpm_to_rad_per_sec(60.0), 2.0 * math.pi, places=6)


if __name__ == '__main__':
    unittest.main()
