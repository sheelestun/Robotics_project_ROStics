"""Stationary calibration of the 2026 simulator. Run in an empty test world only."""
from math import cos, sin
from pathlib import Path
import subprocess
from time import monotonic

from cv_bridge import CvBridge
import cv2
import numpy as np
from referee_console.sim_track_control import set_gate, set_layout, set_light
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__(
            'stationary_sensor_probe',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.image = self.scan = self.imu = None
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

    def on_image(self, msg):
        self.image = msg

    def on_scan(self, msg):
        self.scan = msg

    def on_imu(self, msg):
        self.imu = msg

    def sample(self, name):
        start = self.get_clock().now().nanoseconds
        deadline = monotonic() + 60
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            messages = (self.scan, self.image, self.imu)
            if all(m and rclpy.time.Time.from_msg(m.header.stamp).nanoseconds > start + 900_000_000
                   for m in messages):
                break
        else:
            raise TimeoutError(f'No fresh data at {name}')
        rgb = self.bridge.imgmsg_to_cv2(self.image, 'rgb8')
        cv2.imwrite(f'probe/{name}.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        if name in ('red', 'yellow', 'green'):
            led = rgb[165:210, 165:240].astype(np.int16)
            for channel in (0, 1):
                diff = led[:, :, channel] - led[:, :, 1 - channel]
                y, x = np.unravel_index(diff.argmax(), diff.shape)
                print(name, 'peak', channel, x + 165, y + 165, led[y, x], 'pixels', (diff > 65).sum())
        scan = self.scan
        ranges = np.asarray(scan.ranges)
        valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
        indices = np.flatnonzero(valid)
        angles = scan.angle_min + indices * scan.angle_increment + np.pi
        xy = np.column_stack((ranges[indices] * np.cos(angles) - 0.13, ranges[indices] * np.sin(angles)))
        q = self.imu.orientation
        print(name, 'IMU', np.round([q.x, q.y, q.z, q.w], 4), 'laser', scan.header.frame_id,
              scan.angle_min, scan.angle_max, 'returns', len(xy))
        for group in np.split(xy, np.where(np.linalg.norm(np.diff(xy, axis=0), axis=1) > 0.09)[0] + 1):
            if len(group) >= 2:
                print('  cluster', len(group), group.min(axis=0).round(3), group.max(axis=0).round(3))


def place(x, y, yaw):
    pose = (f'name: "robocar" position: {{x: {x} y: {y} z: 0.043}} '
            f'orientation: {{z: {sin(yaw / 2)} w: {cos(yaw / 2)}}}')
    reply = subprocess.check_output([
        'gz', 'service', '-s', '/world/autorace_2026/set_pose/blocking',
        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '-r', pose,
    ], text=True)
    if 'data: true' not in reply:
        raise RuntimeError(reply)


def main():
    Path('probe').mkdir(exist_ok=True)
    rclpy.init()
    node = Probe()
    try:
        node.sample('red')
        if node.count_publishers('/cmd_vel'):
            raise RuntimeError('Stop controllers before calibration')
        for color in ('yellow', 'green'):
            set_light(color)
            node.sample(color)
        set_light('red')
        place(0.39, 1.65, np.pi)
        node.sample('blocks_left')
        set_layout('right', 'right')
        node.sample('blocks_right')
        place(-1.59, 0.04, 0.0)
        node.sample('park_right')
        set_layout('left', 'left')
        node.sample('park_left')
        place(-0.45, -0.88, np.pi)
        node.sample('closed')
        set_gate('open')
        node.sample('open')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
