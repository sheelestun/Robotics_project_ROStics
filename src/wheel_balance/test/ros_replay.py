"""Standalone, isolated ROS + USB parser smoke test on a pseudo-terminal."""
import os
import pty
import time
from unittest.mock import patch

import rclpy
from geometry_msgs.msg import TwistStamped
from wheel_balance.node import Filter, mav


def main():
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    rclpy.init(args=['--ros-args', '-p', 'track_m:=0.165', '-r',
                     '__ns:=/balance_replay', '-r', 'raw_cmd:=test_input',
                     '-r', 'balanced_cmd:=test_output'])
    real_open = os.open

    def redirect(path, flags, *args):
        if str(path).startswith('/dev/serial/by-id/'):
            return real_open(port, flags)
        return real_open(path, flags, *args)

    with patch('wheel_balance.node.os.open', redirect), patch('os.path.realpath', return_value='/dev/ttyACM99'):
        node = Filter()
    pub = node.create_publisher(TwistStamped, 'test_input', 1)
    results = []
    node.create_subscription(TwistStamped, 'test_output', results.append, 1)
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)

    def spin(duration):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    spin(.4)
    for i, (left, right) in enumerate([(0., 0.), (0., 0.), (.010, .006), (.020, .012)]):
        packet = mav.MAVLink_wheel_distance_message(1000000+100000*i, 2,
                                                    [left, right]+[0.]*14)
        os.write(master, packet.pack(encoder))
        spin(.05)
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = .1
        pub.publish(msg)
        spin(.05)
    assert len(results) == 4 and results[0].twist.linear.x == 0.
    assert results[-1].header == msg.header
    assert results[-1].twist.angular.z < 0.
    print('corrected', results[-1].twist)
    spin(.8)
    pub.publish(msg)
    spin(.1)
    assert len(results) == 5 and results[-1].twist == TwistStamped().twist
    print('stale -> stop OK')
    node.destroy_node()
    os.close(node.fd)
    os.close(master)
    os.close(slave)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
