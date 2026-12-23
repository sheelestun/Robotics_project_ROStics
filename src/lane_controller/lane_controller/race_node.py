"""ROS 2 sensor adapter for a single simulated AutoRace 2026 run."""
from dataclasses import asdict
from math import atan2, isfinite

import cv2
from cv_bridge import CvBridge, CvBridgeError
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan

from .observations import Perception, Position, laser_points
from .race import Race, Speeds, STOP


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class RaceNode(Node):
    def __init__(self):
        super().__init__('race')
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('This course profile requires the AutoRace 2026 simulator')
        speeds = {name: self.declare_parameter(name, default).value
                  for name, default in asdict(Speeds()).items()}
        self.race = Race(Speeds(**speeds))
        self.perception = Perception()
        self.position = Position()
        self.velocity = STOP
        self.last = dict.fromkeys(('camera', 'scan', 'imu', 'odom'), -1.0)
        self.bridge = CvBridge()
        self.previous_status = None
        self.last_publish = -1.0
        self.drive = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        self.status = self.create_publisher(DiagnosticArray, '~/status', 10)
        self.create_subscription(Image, 'camera/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        self.create_timer(1 / 30, self.control)

    def image(self, msg):
        if stamp(msg) <= self.last['camera']:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
            if min(frame.shape[:2]) < 32 or frame[::8, ::8].max() < 30:
                self.last['camera'] = -1.0
                return
            if self.race.state == 'WAIT_GREEN':
                self.perception.camera(frame)
            self.last['camera'] = stamp(msg)
        except (CvBridgeError, cv2.error, ValueError):
            self.last['camera'] = -1.0

    def scan(self, msg):
        if stamp(msg) <= self.last['scan']:
            return
        points = laser_points(msg.ranges, msg.angle_min, msg.angle_increment,
                              msg.range_min, msg.range_max)
        if not len(points):
            self.last['scan'] = -1.0
            return
        self.perception.scan(points, self.position.pose())
        self.last['scan'] = stamp(msg)

    def imu(self, msg):
        heading = yaw(msg.orientation)
        if isfinite(heading) and stamp(msg) > self.last['imu']:
            self.position.yaw = heading
            self.last['imu'] = stamp(msg)

    def odom(self, msg):
        pose = msg.pose.pose
        reading = pose.position.x, pose.position.y, yaw(pose.orientation)
        velocity = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if stamp(msg) > self.last['odom'] and all(map(isfinite, reading + velocity)):
            self.position.odometry(*reading)
            self.velocity = velocity
            self.last['odom'] = stamp(msg)

    def command(self, values):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = values
        self.drive.publish(msg)

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        pose = self.position.pose()
        scene = self.perception.scene
        reason = next(('stale_' + key for key, t in self.last.items()
                       if t < 0 or not -0.15 <= now - t <= 0.4), '')
        if not reason:
            cmd = self.race.step(now, pose, self.velocity, scene)
            if (cmd[0] > 0 and scene.front_blocked) or (cmd[0] < 0 and scene.rear_blocked):
                reason = 'obstacle'
        if reason:
            self.race.interrupt()
            cmd = STOP
        self.command(cmd)

        status = (self.race.state, reason, scene.first, scene.free, scene.gate_open)
        changed = status != self.previous_status
        if not changed and now - self.last_publish < 0.095:
            return
        if changed:
            self.get_logger().info(f'course {now:.3f} {status} pose={tuple(round(p, 3) for p in pose)}')
        self.previous_status = status
        self.last_publish = now
        data = dict(zip(('x', 'y', 'yaw'), pose))
        data.update(reason=reason, first=scene.first or '', free=scene.free or '',
                    gate_open=scene.gate_open, green=scene.green)
        diag = DiagnosticStatus(
            name='race', hardware_id='robocar', message=self.race.state,
            level=DiagnosticStatus.WARN if reason else DiagnosticStatus.OK,
            values=[KeyValue(key=k, value=str(v)) for k, v in data.items()],
        )
        report = DiagnosticArray(status=[diag])
        report.header.stamp = self.get_clock().now().to_msg()
        self.status.publish(report)


def main(args=None):
    rclpy.init(args=args)
    node = RaceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.command(STOP)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
