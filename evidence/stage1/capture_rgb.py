import argparse
from pathlib import Path
from time import monotonic

from cv_bridge import CvBridge
from PIL import Image
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image as RosImage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--topic', default='/color/image')
    parser.add_argument('--frames', type=int, default=3)
    args = parser.parse_args()
    if args.frames < 2:
        parser.error('--frames must be at least 2')

    bridge = CvBridge()
    clocks = []
    stamps = []
    args.output.mkdir(parents=True, exist_ok=True)

    def on_clock(msg):
        stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
        if len(clocks) < 2 and (not clocks or stamp > clocks[-1]):
            clocks.append(stamp)

    def on_image(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if len(stamps) >= args.frames or (stamps and stamp - stamps[-1] < 150_000_000):
            return
        stamps.append(stamp)
        path = args.output / f'{len(stamps):02d}.png'
        Image.fromarray(bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')).save(path)
        print(f'{path}: {msg.width}x{msg.height} {msg.encoding}, sim_stamp_ns={stamp}')

    rclpy.init()
    node = rclpy.create_node('autorace_stage1_capture')
    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    node.create_subscription(RosImage, args.topic, on_image, qos_profile_sensor_data)
    try:
        deadline = monotonic() + 15
        while (len(stamps) < args.frames or len(clocks) < 2) and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if len(stamps) != args.frames or len(clocks) != 2:
            raise SystemExit('Timed out waiting for fresh RGB frames and advancing /clock')
        print(f'/clock sim_ns: {clocks[0]} -> {clocks[1]}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
