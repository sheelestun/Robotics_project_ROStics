"""Run a fresh Gazebo trial. Only this test process has referee and ground-truth access."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import json
from math import atan2, cos, dist, hypot
import os
from pathlib import Path
import random
import signal
import subprocess
from time import monotonic

import cv2
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from referee_console.sim_track_control import GATE_POSE, set_gate, set_layout, set_light
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage


class Trial(Node):
    def __init__(self, folder):
        super().__init__('trial_observer', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.folder = folder
        self.pose = self.cmd = self.velocity = self.frame = None
        self.state = ''
        self.info = {}
        self.rows = []
        self.light = 'red'
        self.gate = None
        self.bridge = CvBridge()
        self.frame_time = -1.0
        self.images = []
        self.last_log = -5
        self.create_subscription(TFMessage, '/trial/poses', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/trial/world_poses', self.on_world_pose, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)
        self.create_subscription(DiagnosticArray, '/race/status', self.on_status, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        # The world publishes the robocar model first and its three link poses next.
        if len(msg.transforms) != 4:
            return
        transform = msg.transforms[0].transform
        p, q = transform.translation, transform.rotation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = p.x, p.y, yaw

    def on_world_pose(self, msg):
        # Some bridge versions leave the child frame names empty.
        for entry in msg.transforms:
            p = entry.transform.translation
            if dist((p.x, p.y, p.z), GATE_POSE) < 0.0001:
                self.gate = 'open' if abs(entry.transform.rotation.x) > 0.5 else 'closed'
                return

    def on_odom(self, msg):
        self.velocity = msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def on_command(self, msg):
        self.cmd = msg.twist.linear.x, msg.twist.angular.z

    def on_status(self, msg):
        status = msg.status[0]
        self.state = status.message
        self.info = {entry.key: entry.value for entry in status.values}

    def on_image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.frame_time >= 0.095:
            self.frame_time = t
            self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            ok, data = cv2.imencode('.jpg', self.frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                self.images.append((t, data))

    def ready(self):
        return (self.now() > 0 and self.pose is not None and self.cmd is not None
                and self.velocity is not None and self.frame is not None
                and self.gate is not None and self.state)

    def sample(self):
        t = self.now()
        if not self.ready() or (self.rows and t - self.rows[-1]['t'] < 0.019):
            return
        x, y, yaw = self.pose
        row = dict(t=t, x=x, y=y, yaw=yaw, v=self.velocity[0], w=self.velocity[1],
                   cmd_v=self.cmd[0], cmd_w=self.cmd[1], light=self.light, gate=self.gate,
                   state=self.state, reason=self.info['reason'], first=self.info['first'],
                   free=self.info['free'], est_x=float(self.info['x']), est_y=float(self.info['y']),
                   est_yaw=float(self.info['yaw']))
        if t - self.last_log >= 2.0 or not self.rows or self.rows[-1]['state'] != self.state:
            if self.state == 'WAIT_GREEN':
                led = self.frame[188:196, 194:208].astype('int16')
                b, g, r = cv2.split(led)
                print('signal', self.light, int((g - r).max()),
                      int(((g > 180) & (g - r > 48) & (g - b > 15)).sum()))
            print(f"sample {t:.2f} {self.state} {x:.3f} {y:.3f} {yaw:.3f} "
                  f"estimate {row['est_x']:.3f} {row['est_y']:.3f} "
                  f"drive {self.cmd[0]:.3f} {self.cmd[1]:.3f} {row['reason']}", flush=True)
            self.last_log = t
        self.rows.append(row)

    def spin_until(self, predicate, budget=90):
        deadline = monotonic() + budget
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.sample()
            if predicate():
                return
        raise TimeoutError(f'No progress, {self.now()=}, {self.pose=}, {self.info=}, {self.cmd=}')

    def wait(self, seconds):
        end = self.now() + seconds
        self.spin_until(lambda: self.now() >= end)

    def change(self, action, *args):
        # Keep collecting pose samples during the referee's blocking services.
        with ThreadPoolExecutor(max_workers=1) as pool:
            future = pool.submit(action, *args)
            self.spin_until(future.done)
            future.result()

    def open_gate(self):
        for attempt in range(2):
            try:
                self.change(set_gate, 'open')
            except RuntimeError as err:
                if 'Service call timed out' not in str(err):
                    raise
                if self.gate != 'open':
                    if attempt == 0:
                        continue
                    raise
                print('Gazebo pose confirms the gate opened after the service reply timed out')
            self.spin_until(lambda: self.gate == 'open', budget=5)
            return

    def run(self, first, occupied, rng, factor):
        self.spin_until(self.ready, 120)
        if self.state != 'WAIT_GREEN' or hypot(self.pose[0] + 1.42, self.pose[1] + 1.74) > 0.025:
            raise RuntimeError(f'Unexpected start {self.state} {self.pose}')
        if factor is not None:
            reply = subprocess.check_output([
                'gz', 'service', '-s', '/world/autorace_2026/set_physics',
                '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '5000', '-r', f'real_time_factor: {factor}',
            ], text=True)
            if 'data: true' not in reply:
                raise RuntimeError(reply)
            print('Gazebo wall-clock pacing factor', factor)
        self.change(set_layout, first, occupied)
        self.rows.clear()
        self.wait(rng.uniform(1, 3))
        self.change(set_light, 'yellow')
        self.light = 'yellow'
        self.wait(rng.uniform(2, 4))
        self.change(set_light, 'green')
        self.light = 'green'
        start = self.now()
        hold = None
        last_motion = start
        previous = self.pose
        while self.now() - start < 240:
            self.wait(0.05)
            x, y, yaw = self.pose
            if (hypot(x - previous[0], y - previous[1]) > 0.01
                    or abs(yaw - previous[2]) > 0.05):
                previous = self.pose
                last_motion = self.now()
            if self.now() - last_motion > 12:
                raise RuntimeError(f'Stalled at {self.pose}, {self.state}, {self.info}')
            front = x + 0.066 * cos(yaw)
            waiting = (-0.625 <= front <= -0.24 and abs(y + 0.88) < 0.18
                       and cos(yaw) < -0.9 and abs(self.velocity[0]) < 0.008
                       and abs(self.velocity[1]) < 0.025)
            if not waiting:
                hold = None
            elif hold is None:
                hold = self.now()
            elif self.gate == 'closed' and self.now() - hold >= 3.5:
                self.open_gate()
            if self.state == 'DONE':
                self.wait(1.5)
                return
        raise TimeoutError('240 simulated seconds elapsed')

    def save(self):
        if self.rows:
            with (self.folder / 'trajectory.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=self.rows[0])
                writer.writeheader()
                writer.writerows(self.rows)
        frames = self.folder / 'camera'
        frames.mkdir(exist_ok=True)
        for t, data in self.images:
            (frames / f'{t:.6f}.jpg').write_bytes(data.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', choices=('left', 'right'))
    parser.add_argument('--occupied', choices=('left', 'right'))
    parser.add_argument('--seed', type=int)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--real-time-factor', type=float,
                        help='Pace rendering on slow CPUs. All timing uses the simulated clock.')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rng = random.Random(args.seed)
    first = args.first or rng.choice(('left', 'right'))
    occupied = args.occupied or rng.choice(('left', 'right'))
    layout = dict(first=first, occupied=occupied, seed=args.seed)
    print('Referee draw', layout, flush=True)
    (args.output / 'layout.json').write_text(json.dumps(layout, indent=2) + '\n')
    os.environ['GZ_PARTITION'] = f'trial-{os.getpid()}'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.setdefault('ROS_DOMAIN_ID', str(40 + os.getpid() % 50))
    run = ['ros2', 'launch', 'lane_controller', 'autorace.launch.py']
    if not args.gui:
        run.append('gz_args:=-r -s --headless-rendering autorace_2026.sdf')
    topic = '/world/autorace_2026/dynamic_pose/info'
    world_topic = '/world/autorace_2026/pose/info'
    bridge = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
              topic + '@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
              world_topic + '@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
              '--ros-args', '-r', topic + ':=/trial/poses',
              '-r', world_topic + ':=/trial/world_poses']
    rclpy.init()
    trial = Trial(args.output)
    processes = []
    try:
        for command in (run, bridge):
            processes.append(subprocess.Popen(command, start_new_session=True))
        trial.run(first, occupied, rng, args.real_time_factor)
    finally:
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        trial.save()
        trial.destroy_node()
        rclpy.try_shutdown()
        for process in processes:
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


if __name__ == '__main__':
    main()
