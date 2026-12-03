from argparse import ArgumentParser
from math import atan2, cos, sin
from subprocess import check_output
from time import monotonic

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

from lane_controller.node import LaneController


def set_pose(x, y, yaw):
    result = check_output([
        'gz', 'service', '-s', '/world/autorace_2026/set_pose/blocking',
        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
        '-r', f"name:'robocar' position:{{x:{x} y:{y} z:0.043}} "
              f"orientation:{{z:{sin(yaw / 2)} w:{cos(yaw / 2)}}}",
    ], text=True)
    if 'data: true' not in result:
        raise RuntimeError(result)


class Monitor(Node):
    def __init__(self):
        super().__init__('stage3_trial', use_global_arguments=False)
        self.t = 0.0
        self.pose = None
        self.cmd = None
        self.status = ''
        self.values = {}
        self.capture_recovery = False
        self.recovery = None
        self.speed = None
        self.relay = False
        self.frames = 0
        self.last_stamp = None
        self.freeze_stamp = False
        self.last_frame = 0.0
        self.last_nonzero = 0.0
        self.last_zero = 0.0
        self.publisher = self.create_publisher(Image, '/stage3/camera', qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self.clock_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.camera_cb, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/stage3/model_poses', self.pose_cb, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/cmd_vel', self.command_cb, 10)
        self.create_subscription(DiagnosticArray, '/lane_controller/status', self.status_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)

    def clock_cb(self, msg):
        self.t = msg.clock.sec + msg.clock.nanosec * 1e-9

    def camera_cb(self, msg):
        if self.relay:
            if self.freeze_stamp:
                msg.header.stamp = self.last_stamp
            else:
                self.last_stamp = msg.header.stamp
            self.publisher.publish(msg)
            self.frames += 1
            self.last_frame = monotonic()

    def pose_cb(self, msg):
        # For this revision and world the first transform is the model;
        # the remaining transforms are link poses relative to the model.
        if len(msg.transforms) != 4:
            return
        transform = msg.transforms[0].transform
        p, q = transform.translation, transform.rotation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = (p.x, p.y, yaw)

    def command_cb(self, msg):
        self.cmd = (msg.twist.linear.x, msg.twist.angular.z)
        if self.cmd != (0.0, 0.0):
            self.last_nonzero = monotonic()
        elif self.last_zero <= self.last_nonzero:
            self.last_zero = monotonic()

    def status_cb(self, msg):
        self.status = msg.status[0].message
        self.values = {v.key: v.value for v in msg.status[0].values}
        if self.capture_recovery and self.recovery is None and self.status == 'ok':
            self.recovery = self.values

    def odom_cb(self, msg):
        self.speed = msg.twist.twist.linear.x

    def row(self):
        x, y, yaw = self.pose or (float('nan'),) * 3
        v, omega = self.cmd or (float('nan'),) * 2
        return (f'{self.t:.3f},{x:.5f},{y:.5f},{yaw:.5f},{self.status},'
                f'{self.values.get("p_error", "")},{v:.6f},{omega:.6f},{self.speed},'
                f'{self.values.get("control_dt_s", "")},{self.values.get("integral_error", "")},'
                f'{self.values.get("derivative_error", "")}')


def main():
    parser = ArgumentParser()
    parser.add_argument('scenario', choices=('route', 'straight', 'lost', 'stale', 'missing'))
    parser.add_argument('--params-file')
    parser.add_argument('--kp', type=float)
    parser.add_argument('--ki', type=float)
    parser.add_argument('--kd', type=float)
    parser.add_argument('--speed', type=float)
    parser.add_argument('--sample-y', type=float)
    parser.add_argument('--x', default=0.70, type=float)
    parser.add_argument('--y', default=-1.74, type=float)
    parser.add_argument('--yaw', default=0.0, type=float)
    parser.add_argument('--check-reset', action='store_true')
    parser.add_argument('--expect-sign', type=int, choices=(-1, 1))
    parser.add_argument('--sim-seconds', default=27.0, type=float)
    args = parser.parse_args()
    if args.check_reset and args.scenario != 'lost':
        parser.error('--check-reset requires the lost scenario')
    set_pose(args.x, args.y, args.yaw)
    ros_args = ['--ros-args']
    if args.params_file:
        ros_args.extend(['--params-file', args.params_file])
    overrides = {
        'use_sim_time': 'true', 'drive_enabled': 'true', 'kp': args.kp, 'ki': args.ki,
        'kd': args.kd, 'linear_speed': args.speed, 'sample_y': args.sample_y,
    }
    for name, value in overrides.items():
        if value is not None:
            ros_args.extend(['-p', f'{name}:={value}'])
    ros_args.extend(['-r', '/camera/image_raw:=/stage3/camera'])
    rclpy.init(args=ros_args)
    monitor = Monitor()
    node = LaneController()
    executor = SingleThreadedExecutor()
    executor.add_node(monitor)
    executor.add_node(node)
    params = ('kp', 'ki', 'kd', 'derivative_tau_s', 'integral_limit', 'linear_speed',
              'max_angular_speed', 'frame_timeout_s', 'sample_y')
    print('# ' + ' '.join(f'{name}={node.get_parameter(name).value}' for name in params), flush=True)

    def wait_for(predicate, seconds=5):
        deadline = monotonic() + seconds
        while not predicate() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        if not predicate():
            raise RuntimeError('Timed out waiting for expected simulator/controller state')

    print('clock,x,y,yaw,status,error,v_cmd,w_cmd,v_odom,frame_dt,integral,derivative', flush=True)
    try:
        wait_for(lambda: monitor.t > 0 and monitor.pose is not None
                 and monitor.cmd == (0.0, 0.0) and monitor.publisher.get_subscription_count() > 0)
        print('# zero_before_first_frame=True', flush=True)
        monitor.relay = True
        wait_for(lambda: monitor.cmd[0] > 0.0 and 'p_error' in monitor.values)
        start = monitor.t
        initial_error = float(monitor.values['p_error'])
        initial_angular = monitor.cmd[1]
        print(monitor.row(), flush=True)
        if args.scenario in ('route', 'straight'):
            next_row = start + 0.2
            guard = monotonic() + max(20.0, args.sim_seconds * 2)
            reached = False
            while monitor.t < start + args.sim_seconds and monotonic() < guard:
                executor.spin_once(timeout_sec=0.05)
                if monitor.t >= next_row:
                    print(monitor.row(), flush=True)
                    next_row = monitor.t + 0.2
                x, y, yaw = monitor.pose
                if args.scenario == 'route' and x > 1.90 and y >= -1.02 and yaw > 1.25:
                    reached = True
                    break
            print(monitor.row(), flush=True)
            if args.scenario == 'route':
                print(f'# reached_exit={reached}', flush=True)
                if not reached:
                    raise RuntimeError('The robot did not reach the route exit')
            else:
                final_error = float(monitor.values['p_error'])
                print(f'# initial_error={initial_error:.5f} final_error={final_error:.5f} '
                      f'initial_angular={initial_angular:.5f}', flush=True)
                if initial_error * initial_angular >= 0 or abs(final_error) >= abs(initial_error):
                    raise RuntimeError('The correction had the wrong sign or did not reduce the error')
                if args.expect_sign is not None and initial_error * args.expect_sign <= 0:
                    raise RuntimeError('The observed error has the wrong sign for this start')
        else:
            wait_for(lambda: monitor.t >= start + 0.8)
            print(monitor.row(), flush=True)
            if args.scenario == 'lost':
                set_pose(1.86, -1.62, 0.60)
                wait_for(lambda: monitor.status == 'yellow_missing' and monitor.cmd == (0.0, 0.0))
            elif args.scenario == 'stale':
                frames = monitor.frames
                monitor.freeze_stamp = True
                wait_for(lambda: monitor.status == 'stale_frame' and monitor.cmd == (0.0, 0.0))
                print(f'# total_frames_after_first_stale={monitor.frames - frames}', flush=True)
                if monitor.frames <= frames:
                    raise RuntimeError('Stale camera frames were not relayed')
            else:
                monitor.relay = False
                last_frame = monitor.last_frame
                frames = monitor.frames
                wait_for(lambda: monitor.cmd == (0.0, 0.0)
                         and monitor.last_zero >= last_frame and monitor.status == 'camera_timeout')
                stop_latency = monitor.last_zero - last_frame
                print(f'# frames={frames} stop_after_last_frame_s={stop_latency:.3f}', flush=True)
                if not 0.0 < stop_latency < 0.40:
                    raise RuntimeError('Watchdog stop was outside the expected wall-time bound')
            print(monitor.row(), flush=True)
            wait_for(lambda: monitor.speed is not None and abs(monitor.speed) < 0.004)
            stopped_pose = monitor.pose
            stopped_at = monitor.t
            wait_for(lambda: monitor.t >= stopped_at + 0.6)
            print(monitor.row(), flush=True)
            delta_x = monitor.pose[0] - stopped_pose[0]
            delta_y = monitor.pose[1] - stopped_pose[1]
            print(f'# rest_delta_x={delta_x:.6f} rest_delta_y={delta_y:.6f}', flush=True)
            if abs(delta_x) > 0.002 or abs(delta_y) > 0.002:
                raise RuntimeError('The robot continued moving after the stop')
            if args.check_reset:
                monitor.capture_recovery = True
                set_pose(args.x, args.y, args.yaw)
                wait_for(lambda: monitor.recovery is not None)
                keys = ('control_dt_s', 'integral_error', 'derivative_error')
                state = {key: float(monitor.recovery[key]) for key in keys}
                print('# recovered ' + ' '.join(f'{key}={value}' for key, value in state.items()), flush=True)
                if any(state.values()):
                    raise RuntimeError('The first usable frame retained controller history')
    finally:
        monitor.relay = False
        executor.remove_node(node)
        node.stop()
        deadline = monotonic() + 0.15
        while monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        executor.shutdown()
        node.destroy_node()
        monitor.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
