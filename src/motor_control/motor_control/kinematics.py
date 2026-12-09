"""Four-wheel differential-drive kinematics and odometry math utilities."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DiffDriveParams:
    """Physical parameters for 4-wheel differential-drive kinematics."""

    wheel_radius: float
    track_width: float
    max_rpm: float = 115.0
    angular_scale: float = 1.0

    def __post_init__(self) -> None:
        if self.wheel_radius <= 0.0:
            raise ValueError('wheel_radius must be positive')
        if self.track_width <= 0.0:
            raise ValueError('track_width must be positive')
        if self.max_rpm <= 0.0:
            raise ValueError('max_rpm must be positive')


@dataclass(frozen=True)
class WheelTargets:
    """Target rotational speeds (RPM) for left and right wheel pairs."""

    left_rpm: float
    right_rpm: float


@dataclass
class OdometryState:
    """2D planar robot pose in the odom frame."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def rpm_to_rad_per_sec(rpm: float) -> float:
    """Convert revolutions per minute to radians per second."""
    return rpm * (2.0 * math.pi / 60.0)


def rad_per_sec_to_rpm(rad_per_sec: float) -> float:
    """Convert radians per second to revolutions per minute."""
    return rad_per_sec * (60.0 / (2.0 * math.pi))


class DifferentialDriveKinematics:
    """Converts Twist commands to wheel RPMs and integrates wheel odometry."""

    def __init__(self, params: DiffDriveParams) -> None:
        self.params = params
        self._mps_to_rpm = 60.0 / (2.0 * math.pi * params.wheel_radius)
        self._rpm_to_mps = (2.0 * math.pi * params.wheel_radius) / 60.0

    def twist_to_wheel_rpms(self, linear_x: float, angular_z: float) -> WheelTargets:
        """Convert body linear.x (m/s) and angular.z (rad/s) into clamped wheel RPMs."""
        half_track = 0.5 * self.params.track_width
        v_left = linear_x - angular_z * half_track
        v_right = linear_x + angular_z * half_track

        left_rpm = v_left * self._mps_to_rpm
        right_rpm = v_right * self._mps_to_rpm

        peak_rpm = max(abs(left_rpm), abs(right_rpm))
        if peak_rpm > self.params.max_rpm:
            # Scale both sides proportionally so commanded turning curvature is preserved.
            scale = self.params.max_rpm / peak_rpm
            left_rpm *= scale
            right_rpm *= scale

        return WheelTargets(left_rpm=left_rpm, right_rpm=right_rpm)

    def wheel_rpms_to_twist(
        self, left_rpm: float, right_rpm: float
    ) -> tuple[float, float]:
        """Compute body (linear_x m/s, angular_z rad/s) from left and right wheel RPMs."""
        v_left = left_rpm * self._rpm_to_mps
        v_right = right_rpm * self._rpm_to_mps

        linear_x = 0.5 * (v_right + v_left)
        angular_z = (
            (v_right - v_left) / self.params.track_width
        ) * self.params.angular_scale
        return linear_x, angular_z

    @staticmethod
    def integrate_odometry(
        state: OdometryState, linear_x: float, angular_z: float, dt: float
    ) -> OdometryState:
        """Advance 2D pose using midpoint integration over time step dt (seconds)."""
        if dt <= 0.0:
            return OdometryState(x=state.x, y=state.y, theta=state.theta)

        theta_mid = state.theta + 0.5 * angular_z * dt
        return OdometryState(
            x=state.x + linear_x * math.cos(theta_mid) * dt,
            y=state.y + linear_x * math.sin(theta_mid) * dt,
            theta=wrap_angle(state.theta + angular_z * dt),
        )
