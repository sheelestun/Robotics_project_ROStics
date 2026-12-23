"""Course-specific regressions independent of rclpy and the referee."""
from math import pi

import numpy as np
import pytest

from lane_controller.course import angle_error
from lane_controller.observations import Perception, Position, green_light, laser_points, world_points
from lane_controller.race import Race, STOP


def test_start_requires_three_fresh_green_observations():
    # Pixel colours from the separate stationary Gazebo test at the start.
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    rgb[190:193, 199:202] = [21, 95, 49]
    assert not green_light(rgb)
    rgb[190:193, 199:202] = [97, 255, 174]
    rgb[180:183, 199:202] = [255, 97, 97]
    assert not green_light(rgb)
    rgb[180:183, 199:202] = [93, 16, 16]
    obs = Perception()
    race = Race()
    for i in range(2):
        obs.camera(rgb)
        assert race.step(i, (-1.42, -1.74, 0), STOP, obs.scene) == STOP
    obs.camera(rgb)
    assert race.step(2, (-1.42, -1.74, 0), STOP, obs.scene)[0] > 0


def test_sensor_extrinsics_and_front_stop():
    pts = laser_points([.30, np.inf, .50, np.nan, .05], -pi, pi / 2, .06, 12.0)
    np.testing.assert_allclose(pts, [[.17, 0], [-.63, 0]], atol=1e-6)
    np.testing.assert_allclose(world_points(pts, (0, 0, pi / 2)), [[0, .17], [0, -.63]], atol=1e-6)
    obs = Perception()
    obs.scan(pts, (0, 0, 0))
    assert obs.scene.front_blocked and not obs.scene.rear_blocked


@pytest.mark.parametrize('first', ['left', 'right'])
@pytest.mark.parametrize('occupied', ['left', 'right'])
def test_draws_are_independent(first, occupied):
    obs = Perception()
    # Returns measured from the axle at the two fixed calibration poses.
    block_v = .12 if first == 'left' else -.26
    marker_u = .37 if occupied == 'left' else .91
    for _ in range(3):
        obs.scan(np.array([[.54, block_v + d] for d in (-.05, 0, .05)]), (.39, 1.65, pi))
    assert obs.scene.first == first and obs.scene.free is None
    for _ in range(3):
        obs.scan(np.array([[marker_u, .83 + d] for d in (-.07, 0, .07)]), (-1.59, .04, 0))
    assert obs.scene.free == ('right' if occupied == 'left' else 'left')


def test_uncertain_draw_and_lost_gate_never_authorize_movement():
    obs = Perception()
    ambiguous = np.repeat([[.54, .12], [.54, -.26]], 4, axis=0)
    for _ in range(4):
        obs.scan(ambiguous, (.39, 1.65, pi))
    assert obs.scene.first is None
    pose = (-.45, -.88, pi)
    upright = np.array([[.56, -.23], [.57, -.23]])
    for _ in range(4):
        obs.scan(upright, pose)
    assert not obs.scene.gate_open
    obs.scan(np.array([[.56, .10], [.57, .12]]), pose)
    for _ in range(6):
        obs.scan(np.empty((0, 2)), pose)
    assert not obs.scene.gate_open
    for _ in range(3):
        obs.scan(upright, pose)
    assert obs.scene.gate_open


def test_reverse_and_heading_wrap():
    p = Position()
    p.yaw = pi - .01
    p.odometry(0, 0, pi - .01)
    p.yaw = -pi + .01
    p.odometry(.25, 0, -pi + .01)
    assert p.x == pytest.approx(-1.17)
    assert abs(angle_error(-pi + .01, pi - .01) - .02) < 1e-6


def test_dwell_cannot_count_missing_data():
    r = Race()
    r.state = 'BRAKE_HOLD'
    scene = Perception().scene
    for now in (1, 1.7):
        assert r.step(now, (1.3, -1.74, 0), STOP, scene) == STOP
    r.interrupt()
    r.step(3.0, (1.3, -1.74, 0), STOP, scene)
    assert r.state == 'BRAKE_HOLD'
    r.step(4.3, (1.3, -1.74, 0), STOP, scene)
    assert r.state == 'BUMPS_ZIGZAG'
