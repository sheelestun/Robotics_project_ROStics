from dataclasses import asdict, replace

from cv_bridge import CvBridge, CvBridgeError
import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .detector import DetectorConfig, detect_lane
from .visualization import render_debug


class LaneController(Node):
    def __init__(self) -> None:
        super().__init__('lane_controller')
        defaults = asdict(DetectorConfig())
        self._parameter_names = tuple(defaults)
        self._bridge = CvBridge()
        for name, default in defaults.items():
            value = list(default) if isinstance(default, tuple) else default
            self.declare_parameter(name, value)
        initial = (self.get_parameter(name) for name in self._parameter_names)
        self._config = replace(DetectorConfig(), **self._updates(initial))
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.add_post_set_parameters_callback(self._apply_parameters)
        self._debug = self.create_publisher(Image, '~/debug_image', qos_profile_sensor_data)
        self._status = self.create_publisher(DiagnosticArray, '~/status', 10)
        self._camera = self.create_subscription(
            Image, 'camera/image_raw', self._on_image, qos_profile_sensor_data
        )

    def _updates(self, parameters) -> dict:
        return {
            param.name: tuple(param.value) if param.type_ == Parameter.Type.INTEGER_ARRAY else param.value
            for param in parameters
            if param.name in self._parameter_names
        }

    def _validate_parameters(self, parameters) -> SetParametersResult:
        try:
            replace(self._config, **self._updates(parameters))
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _apply_parameters(self, parameters) -> None:
        self._config = replace(self._config, **self._updates(parameters))

    def _on_image(self, image: Image) -> None:
        try:
            rgb = self._bridge.imgmsg_to_cv2(image, desired_encoding='rgb8')
            detection = detect_lane(rgb, self._config)
        except (CvBridgeError, ValueError, cv2.error) as error:
            self._publish_status(image, DiagnosticStatus.ERROR, f'invalid_image: {error}', {})
            return

        estimate = detection.estimate
        level = DiagnosticStatus.OK if estimate.valid else DiagnosticStatus.WARN
        values = asdict(estimate)
        values.pop('reason')
        self._publish_status(image, level, estimate.reason, values)

        debug_image = self._bridge.cv2_to_imgmsg(render_debug(rgb, detection), encoding='rgb8')
        debug_image.header = image.header
        self._debug.publish(debug_image)

    def _publish_status(self, image: Image, level: int, reason: str, values: dict) -> None:
        status = DiagnosticStatus(
            level=level,
            name='lane_controller: lane',
            message=reason,
            hardware_id=image.header.frame_id,
            values=[KeyValue(key=key, value=str(value)) for key, value in values.items() if value is not None],
        )
        self._status.publish(DiagnosticArray(header=image.header, status=[status]))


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
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
