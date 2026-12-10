"""ROS 2 differential-drive node bridging /cmd_vel to DDSM115 motors and publishing odometry."""

from dataclasses import dataclass
import math
from typing import Any, Optional

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from motor_control.ddsm_hat_driver import (
    DdsmHatClient,
    DdsmSerialError,
    MockDdsmHatClient,
    MotorFeedback,
    SerialDdsmHatClient,
)
from motor_control.kinematics import (
    DiffDriveParams,
    DifferentialDriveKinematics,
    OdometryState,
    rpm_to_rad_per_sec,
    wrap_angle,
)


@dataclass(frozen=True)
class WheelChannel:
    """Configuration for a single wheel motor channel."""

    label: str
    side: str  # 'left' or 'right'
    motor_id: int
    sign: int
    joint_name: str


class MotorControlNode(Node):
    """Drives 4x DDSM115 hub motors via DDSM Driver HAT (A) and publishes /odom, /joint_states, /diagnostics."""

    def __init__(self) -> None:
        super().__init__('motor_control_node')
        self._declare_parameters()

        mock_hardware = bool(self._require_param('mock_hardware'))
        port = str(self._require_param('serial_port'))
        baudrate = int(self._require_param('baudrate'))
        serial_timeout = float(self._require_param('serial_timeout'))
        self._reconnect_interval_sec = float(
            self._require_param('reconnect_interval_sec')
        )

        self._control_rate_hz = float(self._require_param('control_rate_hz'))
        self._cmd_vel_timeout = float(self._require_param('cmd_vel_timeout'))
        self._heartbeat_ms = int(self._require_param('heartbeat_ms'))
        self._act = int(self._require_param('accel_time_01ms'))
        self._query_feedback_fallback = bool(
            self._require_param('query_feedback_fallback')
        )

        cmd_vel_topic = str(self._require_param('cmd_vel_topic'))
        use_stamped_cmd_vel = bool(self._require_param('use_stamped_cmd_vel'))
        odom_topic = str(self._require_param('odom_topic'))
        joint_states_topic = str(self._require_param('joint_states_topic'))
        diagnostics_topic = str(self._require_param('diagnostics_topic'))
        self._diagnostics_period_sec = float(
            self._require_param('diagnostics_period_sec')
        )
        self._warn_temperature_c = float(self._require_param('warn_temperature_c'))
        self._odom_frame = str(self._require_param('odom_frame'))
        self._base_frame = str(self._require_param('base_frame'))
        self._publish_odom_tf = bool(self._require_param('publish_odom_tf'))

        self._pose_cov_diag = [
            float(v) for v in self._require_param('odom_pose_covariance_diag')
        ]
        self._twist_cov_diag = [
            float(v) for v in self._require_param('odom_twist_covariance_diag')
        ]
        if len(self._pose_cov_diag) != 6 or len(self._twist_cov_diag) != 6:
            raise ValueError(
                'odom_pose_covariance_diag and odom_twist_covariance_diag must have 6 values'
            )

        self._kinematics = DifferentialDriveKinematics(
            DiffDriveParams(
                wheel_radius=float(self._require_param('wheel_radius')),
                track_width=float(self._require_param('track_width')),
                max_rpm=float(self._require_param('max_rpm')),
                angular_scale=float(self._require_param('angular_scale')),
            )
        )

        self._wheels = (
            WheelChannel(
                label='front_left',
                side='left',
                motor_id=int(self._require_param('front_left_id')),
                sign=self._normalize_sign(int(self._require_param('front_left_sign'))),
                joint_name=str(self._require_param('front_left_joint')),
            ),
            WheelChannel(
                label='front_right',
                side='right',
                motor_id=int(self._require_param('front_right_id')),
                sign=self._normalize_sign(int(self._require_param('front_right_sign'))),
                joint_name=str(self._require_param('front_right_joint')),
            ),
            WheelChannel(
                label='rear_left',
                side='left',
                motor_id=int(self._require_param('rear_left_id')),
                sign=self._normalize_sign(int(self._require_param('rear_left_sign'))),
                joint_name=str(self._require_param('rear_left_joint')),
            ),
            WheelChannel(
                label='rear_right',
                side='right',
                motor_id=int(self._require_param('rear_right_id')),
                sign=self._normalize_sign(int(self._require_param('rear_right_sign'))),
                joint_name=str(self._require_param('rear_right_joint')),
            ),
        )
        self._motor_ids = [wheel.motor_id for wheel in self._wheels]

        self._driver: DdsmHatClient = (
            MockDdsmHatClient()
            if mock_hardware
            else SerialDdsmHatClient(
                port=port,
                baudrate=baudrate,
                timeout=serial_timeout,
                open_on_init=False,
            )
        )
        self._serial_connected = False
        try:
            self._driver.reconnect()
            self._driver.initialize(self._motor_ids, heartbeat_ms=self._heartbeat_ms)
            self._serial_connected = True
        except DdsmSerialError as exc:
            self.get_logger().error(
                f'Initial HAT initialization failed (will retry): {exc}'
            )

        self._odom_state = OdometryState()
        self._wheel_angles: dict[str, float] = {w.joint_name: 0.0 for w in self._wheels}
        self._last_measured_rpm: dict[int, float] = {mid: 0.0 for mid in self._motor_ids}
        self._last_feedback: dict[int, Optional[MotorFeedback]] = {
            mid: None for mid in self._motor_ids
        }

        self._target_linear_x = 0.0
        self._target_angular_z = 0.0
        now = self.get_clock().now()
        self._last_cmd_time = now
        self._last_step_time = now
        self._last_reconnect_attempt = now
        self._last_diag_time = now

        if use_stamped_cmd_vel:
            self._cmd_sub = self.create_subscription(
                TwistStamped, cmd_vel_topic, self._cmd_vel_stamped_callback, 10
            )
        else:
            self._cmd_sub = self.create_subscription(
                Twist, cmd_vel_topic, self._cmd_vel_callback, 10
            )
        self._odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self._joint_pub = self.create_publisher(JointState, joint_states_topic, 10)
        self._diag_pub = self.create_publisher(DiagnosticArray, diagnostics_topic, 10)
        self._tf_broadcaster: Optional[TransformBroadcaster] = (
            TransformBroadcaster(self) if self._publish_odom_tf else None
        )

        period = 1.0 / max(self._control_rate_hz, 1.0)
        self._timer = self.create_timer(period, self._control_step)

        mode_label = 'MOCK' if mock_hardware else f'SERIAL ({port} @ {baudrate})'
        self.get_logger().info(
            f'motor_control started [{mode_label}] | IDs FL={self._wheels[0].motor_id}, '
            f'FR={self._wheels[1].motor_id}, RL={self._wheels[2].motor_id}, '
            f'RR={self._wheels[3].motor_id}'
        )

    def _declare_parameters(self) -> None:
        # All parameter values live exclusively in config/motor_control.yaml.
        param_types = {
            'mock_hardware': Parameter.Type.BOOL,
            'serial_port': Parameter.Type.STRING,
            'baudrate': Parameter.Type.INTEGER,
            'serial_timeout': Parameter.Type.DOUBLE,
            'reconnect_interval_sec': Parameter.Type.DOUBLE,
            'control_rate_hz': Parameter.Type.DOUBLE,
            'cmd_vel_timeout': Parameter.Type.DOUBLE,
            'heartbeat_ms': Parameter.Type.INTEGER,
            'accel_time_01ms': Parameter.Type.INTEGER,
            'query_feedback_fallback': Parameter.Type.BOOL,
            'wheel_radius': Parameter.Type.DOUBLE,
            'track_width': Parameter.Type.DOUBLE,
            'max_rpm': Parameter.Type.DOUBLE,
            'angular_scale': Parameter.Type.DOUBLE,
            'front_left_id': Parameter.Type.INTEGER,
            'front_right_id': Parameter.Type.INTEGER,
            'rear_left_id': Parameter.Type.INTEGER,
            'rear_right_id': Parameter.Type.INTEGER,
            'front_left_sign': Parameter.Type.INTEGER,
            'rear_left_sign': Parameter.Type.INTEGER,
            'front_right_sign': Parameter.Type.INTEGER,
            'rear_right_sign': Parameter.Type.INTEGER,
            'front_left_joint': Parameter.Type.STRING,
            'rear_left_joint': Parameter.Type.STRING,
            'front_right_joint': Parameter.Type.STRING,
            'rear_right_joint': Parameter.Type.STRING,
            'cmd_vel_topic': Parameter.Type.STRING,
            'use_stamped_cmd_vel': Parameter.Type.BOOL,
            'odom_topic': Parameter.Type.STRING,
            'joint_states_topic': Parameter.Type.STRING,
            'diagnostics_topic': Parameter.Type.STRING,
            'diagnostics_period_sec': Parameter.Type.DOUBLE,
            'warn_temperature_c': Parameter.Type.DOUBLE,
            'odom_frame': Parameter.Type.STRING,
            'base_frame': Parameter.Type.STRING,
            'publish_odom_tf': Parameter.Type.BOOL,
            'odom_pose_covariance_diag': Parameter.Type.DOUBLE_ARRAY,
            'odom_twist_covariance_diag': Parameter.Type.DOUBLE_ARRAY,
        }
        for name, param_type in param_types.items():
            self.declare_parameter(name, param_type)

    def _require_param(self, name: str) -> Any:
        try:
            return self.get_parameter(name).value
        except ParameterUninitializedException as exc:
            raise RuntimeError(
                f'Missing required parameter "{name}". '
                'Launch via motor_control.launch.py or pass --params-file config/motor_control.yaml.'
            ) from exc

    @staticmethod
    def _normalize_sign(sign: int) -> int:
        return -1 if sign < 0 else 1

    def _update_target_twist(self, linear_x: float, angular_z: float) -> None:
        self._target_linear_x = float(linear_x)
        self._target_angular_z = float(angular_z)
        self._last_cmd_time = self.get_clock().now()

    def _cmd_vel_callback(self, msg: Twist) -> None:
        self._update_target_twist(msg.linear.x, msg.angular.z)

    def _cmd_vel_stamped_callback(self, msg: TwistStamped) -> None:
        self._update_target_twist(msg.twist.linear.x, msg.twist.angular.z)

    def _attempt_reconnect(self, now) -> None:
        since_attempt = (now - self._last_reconnect_attempt).nanoseconds * 1e-9
        if since_attempt < self._reconnect_interval_sec:
            return
        self._last_reconnect_attempt = now
        try:
            self._driver.reconnect()
            self._driver.initialize(self._motor_ids, heartbeat_ms=self._heartbeat_ms)
            self._serial_connected = True
            self.get_logger().info('Reconnected to DDSM Driver HAT serial link.')
        except DdsmSerialError as exc:
            self.get_logger().warn(
                f'DDSM serial reconnect failed: {exc}',
                throttle_duration_sec=2.0,
            )

    def _drive_wheels(self, left_rpm: float, right_rpm: float) -> None:
        try:
            for wheel in self._wheels:
                side_rpm = left_rpm if wheel.side == 'left' else right_rpm
                motor_cmd_rpm = wheel.sign * side_rpm

                feedback = self._driver.set_speed(
                    wheel.motor_id, motor_cmd_rpm, act=self._act
                )
                if feedback is None and self._query_feedback_fallback:
                    feedback = self._driver.query_info(wheel.motor_id)

                if feedback is not None:
                    self._last_measured_rpm[wheel.motor_id] = feedback.rpm
                    self._last_feedback[wheel.motor_id] = feedback
                    if feedback.error:
                        self.get_logger().warn(
                            f'Motor {wheel.motor_id} ({wheel.label}) error code: {feedback.error}',
                            throttle_duration_sec=2.0,
                        )
        except DdsmSerialError as exc:
            self.get_logger().error(
                f'Serial link lost ({exc}); zeroing odometry velocity and scheduling reconnect.',
                throttle_duration_sec=2.0,
            )
            self._serial_connected = False
            self._last_reconnect_attempt = self.get_clock().now()
            for mid in self._motor_ids:
                self._last_measured_rpm[mid] = 0.0

    def _control_step(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_step_time).nanoseconds * 1e-9
        self._last_step_time = now

        if not self._serial_connected:
            self._attempt_reconnect(now)

        cmd_age = (now - self._last_cmd_time).nanoseconds * 1e-9
        if cmd_age > self._cmd_vel_timeout:
            linear_x = 0.0
            angular_z = 0.0
        else:
            linear_x = self._target_linear_x
            angular_z = self._target_angular_z

        targets = self._kinematics.twist_to_wheel_rpms(linear_x, angular_z)
        if self._serial_connected:
            self._drive_wheels(targets.left_rpm, targets.right_rpm)

        wheel_rpms: dict[str, list[float]] = {'left': [], 'right': []}
        joint_velocities: list[float] = []
        joint_positions: list[float] = []

        for wheel in self._wheels:
            # Convert motor-frame RPM back to robot forward-rolling RPM (+X forward)
            forward_rpm = wheel.sign * self._last_measured_rpm[wheel.motor_id]
            wheel_rpms[wheel.side].append(forward_rpm)

            ang_vel_rad_s = rpm_to_rad_per_sec(forward_rpm)
            if dt > 0.0:
                self._wheel_angles[wheel.joint_name] = wrap_angle(
                    self._wheel_angles[wheel.joint_name] + ang_vel_rad_s * dt
                )
            joint_velocities.append(ang_vel_rad_s)
            joint_positions.append(self._wheel_angles[wheel.joint_name])

        avg_left_rpm = sum(wheel_rpms['left']) / len(wheel_rpms['left'])
        avg_right_rpm = sum(wheel_rpms['right']) / len(wheel_rpms['right'])
        meas_vx, meas_wz = self._kinematics.wheel_rpms_to_twist(avg_left_rpm, avg_right_rpm)

        self._odom_state = self._kinematics.integrate_odometry(
            self._odom_state, meas_vx, meas_wz, dt
        )

        stamp = now.to_msg()
        self._publish_odometry(stamp, meas_vx, meas_wz)
        self._publish_joint_states(stamp, joint_positions, joint_velocities)

        if (now - self._last_diag_time).nanoseconds * 1e-9 >= self._diagnostics_period_sec:
            self._last_diag_time = now
            self._publish_diagnostics(stamp)

    def _publish_odometry(self, stamp, vx: float, wz: float) -> None:
        half_yaw = 0.5 * self._odom_state.theta
        qz = math.sin(half_yaw)
        qw = math.cos(half_yaw)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self._odom_frame
        odom_msg.child_frame_id = self._base_frame
        odom_msg.pose.pose.position.x = self._odom_state.x
        odom_msg.pose.pose.position.y = self._odom_state.y
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.angular.z = wz

        for i, val in enumerate(self._pose_cov_diag):
            odom_msg.pose.covariance[i * 7] = val
        for i, val in enumerate(self._twist_cov_diag):
            odom_msg.twist.covariance[i * 7] = val

        self._odom_pub.publish(odom_msg)

        if self._tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self._odom_frame
            tf_msg.child_frame_id = self._base_frame
            tf_msg.transform.translation.x = self._odom_state.x
            tf_msg.transform.translation.y = self._odom_state.y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_joint_states(
        self, stamp, positions: list[float], velocities: list[float]
    ) -> None:
        js = JointState()
        js.header.stamp = stamp
        js.name = [w.joint_name for w in self._wheels]
        js.position = positions
        js.velocity = velocities
        self._joint_pub.publish(js)

    def _publish_diagnostics(self, stamp) -> None:
        diag_array = DiagnosticArray()
        diag_array.header.stamp = stamp

        for wheel in self._wheels:
            fb = self._last_feedback.get(wheel.motor_id)
            status = DiagnosticStatus()
            status.name = f'motor_control: {wheel.label} (id={wheel.motor_id})'
            status.hardware_id = f'ddsm115_{wheel.motor_id}'

            if not self._serial_connected:
                status.level = DiagnosticStatus.ERROR
                status.message = 'Serial link disconnected'
            elif fb is None:
                status.level = DiagnosticStatus.WARN
                status.message = 'No telemetry received yet'
            elif fb.error:
                status.level = DiagnosticStatus.ERROR
                status.message = f'Motor fault code {fb.error}'
            elif fb.temperature is not None and fb.temperature >= self._warn_temperature_c:
                status.level = DiagnosticStatus.WARN
                status.message = f'High motor temperature ({fb.temperature:.1f} C)'
            else:
                status.level = DiagnosticStatus.OK
                status.message = 'OK'

            status.values = [
                KeyValue(key='serial_connected', value=str(self._serial_connected).lower()),
                KeyValue(
                    key='rpm',
                    value=f'{self._last_measured_rpm[wheel.motor_id]:.1f}',
                ),
                KeyValue(
                    key='temperature_c',
                    value='n/a' if fb is None or fb.temperature is None else f'{fb.temperature:.1f}',
                ),
                KeyValue(
                    key='current_a',
                    value='n/a' if fb is None or fb.current is None else f'{fb.current:.2f}',
                ),
                KeyValue(
                    key='error_code',
                    value='n/a' if fb is None or fb.error is None else str(fb.error),
                ),
            ]
            diag_array.status.append(status)

        self._diag_pub.publish(diag_array)

    def shutdown(self) -> None:
        """Stop all motors and close serial resources cleanly."""
        self.get_logger().info('Stopping all DDSM115 motors and closing driver.')
        self._driver.stop_all(self._motor_ids)
        self._driver.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[MotorControlNode] = None
    try:
        node = MotorControlNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
