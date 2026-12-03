"""Record a separate route replay from the lane controller's ROS debug image."""
import argparse
from pathlib import Path
from time import monotonic

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Recorder(Node):
    def __init__(self, path, title):
        super().__init__('stage4_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.path = path
        self.title = title
        self.bridge = CvBridge()
        self.writer = None
        self.count = 0
        self.source_count = 0
        self.previous_frame = None
        self.start_stamp = None
        self.last_moving = None
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Image, '/lane_controller/debug_image', self.on_image, qos_profile_sensor_data)

    def on_command(self, command):
        if command.twist.linear.x > 0.0:
            self.last_moving = monotonic()

    def on_image(self, image):
        if self.last_moving is None:
            return
        stamp = image.header.stamp.sec + image.header.stamp.nanosec / 1e9
        if self.start_stamp is None:
            self.start_stamp = stamp
        elapsed = stamp - self.start_stamp
        index = round(elapsed * 15)
        if index < self.count:
            return
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        if self.writer is None:
            self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*'avc1'), 15, (image.width, image.height))
            if not self.writer.isOpened():
                raise RuntimeError('OpenCV could not open the H.264 MP4 writer')
        cv2.rectangle(frame, (0, 40), (365, 75), (20, 24, 30), -1)
        cv2.putText(frame, f'{self.title}   {elapsed:.1f} s sim',
                    (8, 63), cv2.FONT_HERSHEY_SIMPLEX, 0.69, (245, 245, 245), 1, cv2.LINE_AA)
        # Repeat the preceding image over missing samples to preserve simulation time.
        while self.previous_frame is not None and self.count < index:
            self.writer.write(self.previous_frame)
            self.count += 1
        self.writer.write(frame)
        self.count += 1
        self.source_count += 1
        self.previous_frame = frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video', type=Path)
    parser.add_argument('--title', default='AutoRace 2026')
    args = parser.parse_args()
    args.video.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    recorder = Recorder(args.video, args.title)
    try:
        deadline = monotonic() + 75
        while monotonic() < deadline:
            rclpy.spin_once(recorder, timeout_sec=0.1)
            if recorder.last_moving is not None and monotonic() - recorder.last_moving > 1.0:
                break
        if recorder.source_count < 30:
            raise RuntimeError(f'Only {recorder.source_count} distinct frames were recorded')
        print(f'{args.video}: {recorder.source_count} source frames, '
              f'{recorder.count} output frames at 15 fps')
    finally:
        if recorder.writer is not None:
            recorder.writer.release()
        recorder.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
