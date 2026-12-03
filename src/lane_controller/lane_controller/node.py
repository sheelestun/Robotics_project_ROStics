from dataclasses import asdict, fields, replace
from time import monotonic_ns

from cv_bridge import CvBridge, CvBridgeError
import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from .control import DriveConfig, PIDController, fresh_frame
from .detector import DetectorConfig, detect_lane
from .visualization import render_debug


class LaneController(Node):
    def __init__(self) -> None:
        super().__init__('lane_controller')
        defaults = asdict(DetectorConfig())
        defaults.update(asdict(DriveConfig()))
        self._bridge = CvBridge()
        for name, default in defaults.items():
            value = list(default) if isinstance(default, tuple) else default
            self.declare_parameter(name, value)
        initial = [self.get_parameter(name) for name in defaults]
        self._config = self._reconfigure(DetectorConfig(), initial)
        self._drive = self._reconfigure(DriveConfig(), initial)
        self._controller = PIDController()
        enabled = self.declare_parameter(
            'drive_enabled', False, ParameterDescriptor(read_only=True)
        ).value
        self._cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10) if enabled else None
        self._last_frame = None
        self._timeout_reported = False
        if enabled:
            self._watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self._watchdog = self.create_timer(0.05, self._check_camera, clock=self._watchdog_clock)
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.add_post_set_parameters_callback(self._apply_parameters)
        self._debug = self.create_publisher(Image, '~/debug_image', qos_profile_sensor_data)
        self._status = self.create_publisher(DiagnosticArray, '~/status', 10)
        self._camera = self.create_subscription(
            Image, 'camera/image_raw', self._on_image, qos_profile_sensor_data
        )

    @staticmethod
    def _reconfigure(config, parameters):
        names = {field.name for field in fields(config)}
        return replace(config, **{
            param.name: tuple(param.value) if param.type_ == Parameter.Type.INTEGER_ARRAY else param.value
            for param in parameters
            if param.name in names
        })

    def _validate_parameters(self, parameters) -> SetParametersResult:
        try:
            self._reconfigure(self._config, parameters)
            self._reconfigure(self._drive, parameters)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _apply_parameters(self, parameters) -> None:
        detector = self._reconfigure(self._config, parameters)
        drive = self._reconfigure(self._drive, parameters)
        if detector != self._config or drive != self._drive:
            self._controller.reset()
        self._config, self._drive = detector, drive

    def _on_image(self, image: Image) -> None:
        receipt_ns = monotonic_ns()
        stamp_ns = image.header.stamp.sec * 1_000_000_000 + image.header.stamp.nanosec
        self._last_frame = (stamp_ns, receipt_ns)
        self._timeout_reported = False
        try:
            rgb = self._bridge.imgmsg_to_cv2(image, desired_encoding='rgb8')
            detection = detect_lane(rgb, self._config)
        except (CvBridgeError, ValueError, cv2.error) as error:
            self.stop()
            self._publish_status(image.header, DiagnosticStatus.ERROR, f'invalid_image: {error}', {})
            return

        estimate = detection.estimate
        level = DiagnosticStatus.OK if estimate.valid else DiagnosticStatus.WARN
        values = asdict(estimate)
        values.pop('reason')
        reason = estimate.reason
        if self._cmd is not None:
            if not self._frame_is_fresh():
                self.stop()
                reason = 'stale_frame'
                level = DiagnosticStatus.WARN
            elif estimate.valid:
                sample = self._controller.update(
                    estimate.center_x, estimate.target_x, image.width, stamp_ns, self._drive
                )
                values.update(
                    p_error=sample.error, command_linear_x=sample.linear, command_angular_z=sample.angular,
                    control_dt_s=sample.dt, integral_error=sample.integral, derivative_error=sample.derivative,
                )
                self._send_command(sample.linear, sample.angular)
            else:
                self.stop()
        self._publish_status(image.header, level, reason, values)

        debug_image = self._bridge.cv2_to_imgmsg(render_debug(rgb, detection), encoding='rgb8')
        debug_image.header = image.header
        self._debug.publish(debug_image)

    def _frame_is_fresh(self) -> bool:
        if self._last_frame is None:
            return False
        stamp_ns, receipt_ns = self._last_frame
        return fresh_frame(
            stamp_ns, self.get_clock().now().nanoseconds,
            monotonic_ns() - receipt_ns, self._drive.frame_timeout_s,
        )

    def _check_camera(self) -> None:
        if self._frame_is_fresh():
            return
        self.stop()
        if self._timeout_reported:
            return

        if self._last_frame is None:
            reason = 'waiting_for_frame'
        elif monotonic_ns() - self._last_frame[1] >= self._drive.frame_timeout_s * 1_000_000_000:
            reason = 'camera_timeout'
        else:
            return
        self._timeout_reported = True
        self.get_logger().info(reason)
        self._publish_status(
            Header(stamp=self.get_clock().now().to_msg()), DiagnosticStatus.STALE, reason, {}
        )

    def _send_command(self, linear: float, angular: float) -> None:
        if self._cmd is not None:
            command = TwistStamped()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = 'base_link'
            command.twist.linear.x = linear
            command.twist.angular.z = angular
            self._cmd.publish(command)

    def stop(self) -> None:
        self._controller.reset()
        self._send_command(0.0, 0.0)

    def _publish_status(self, header: Header, level: int, reason: str, values: dict) -> None:
        status = DiagnosticStatus(
            level=level,
            name='lane_controller: lane',
            message=reason,
            hardware_id=header.frame_id,
            values=[KeyValue(key=key, value=str(value)) for key, value in values.items() if value is not None],
        )
        self._status.publish(DiagnosticArray(header=header, status=[status]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = LaneController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
