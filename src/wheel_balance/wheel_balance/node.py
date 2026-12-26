import fcntl
import os
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from .core import Balance

try:
    from pymavlink.dialects.v20 import ardupilotmega as mav
except ImportError:
    import ardupilotmega as mav  # standalone generated dialect on Orange Pi


class Filter(Node):
    def __init__(self):
        super().__init__('wheel_balance')
        track = self.declare_parameter('track_m', 0.).value
        port = self.declare_parameter('usb', '/dev/serial/by-id/usb-ArduPilot_Pixhawk1_170041000451383237373732-if00').value
        if not (port.startswith('/dev/serial/by-id/usb-ArduPilot_Pixhawk1_')
                and os.path.realpath(port).startswith('/dev/ttyACM')):
            raise ValueError('Expected Pixhawk USB, never the Agent UART')
        self.balance = Balance(track)
        self.parser = mav.MAVLink(None)
        self.parser.robust_parsing = True
        self.pub = self.create_publisher(TwistStamped, 'balanced_cmd', 1)
        self.sub = self.create_subscription(TwistStamped, 'raw_cmd', self.command, 1)
        if self.pub.topic_name == self.sub.topic_name or self.pub.topic_name == '/ap/cmd_vel':
            raise ValueError('Invalid command remapping')
        self.fd = os.open(port, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
        fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        tty.setraw(self.fd, termios.TCSANOW)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.create_timer(.01, self.read_usb)

    def read_usb(self):
        try:
            data = os.read(self.fd, 16384)
        except BlockingIOError:
            return
        if not data:
            raise ConnectionError('Pixhawk USB disconnected')
        for msg in self.parser.parse_buffer(data) or []:
            if (msg.get_type() == 'WHEEL_DISTANCE' and msg.get_srcComponent() == 1
                    and msg.count == 2):
                self.balance.sample(msg.time_usec/1e6, *msg.distance[:2], time.monotonic())
                self.get_logger().info(f'wheel m/s {self.balance.rates}', throttle_duration_sec=2.)

    def command(self, msg):
        # Preserve frame and timestamp. Only the runtime can enable motion.
        t = msg.twist
        t.linear.x, t.angular.z = self.balance.command(t.linear.x, t.angular.z, time.monotonic())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Filter()
    try:
        rclpy.spin(node)
    finally:
        os.close(node.fd)
        node.destroy_node()
        rclpy.try_shutdown()
