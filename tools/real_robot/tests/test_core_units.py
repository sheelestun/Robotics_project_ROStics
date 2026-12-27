"""Offline pytest unit tests for pure real-robot control cores (no ROS required)."""
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import obstacle_core as oc
from sprint_brake_core import SprintConfig, compute_station1_metrics, compute_station2_metrics


def test_scan_to_base_lidar_rotated_pi():
    # URDF laser_frame rpy=(0, 0, pi), xyz=(-0.13, 0, 0.1135) -> x_b = -0.13 - r*cos(a), y_b = -r*sin(a)
    p_front = oc.scan_to_base([1.0], math.pi, 0.01, 0.12, 12.0)
    assert abs(p_front[0, 0] - 0.87) < 1e-6 and abs(p_front[0, 1]) < 1e-6
    p_right = oc.scan_to_base([2.0], math.pi / 2, 0.01, 0.12, 12.0)
    assert abs(p_right[0, 1] + 2.0) < 1e-6
    p_left = oc.scan_to_base([2.0], -math.pi / 2, 0.01, 0.12, 12.0)
    assert abs(p_left[0, 1] - 2.0) < 1e-6


def test_box_signed_clearance_body_extents():
    # Body rectangle: center BODY_CX=-0.0735, half-length 0.1395 (nose +0.066, tail -0.213), half-width 0.11025
    nose_pt = np.array([[0.166, 0.0]])
    clr_nose = oc.box_signed_clearance(nose_pt, 0.0, 0.0, 0.0)[0]
    assert abs(clr_nose - 0.10) < 1e-6
    side_pt = np.array([[0.0, 0.21025]])
    clr_side = oc.box_signed_clearance(side_pt, 0.0, 0.0, 0.0)[0]
    assert abs(clr_side - 0.10) < 1e-6
    inside_pt = np.array([[0.0, 0.0]])
    assert abs(oc.box_signed_clearance(inside_pt, 0.0, 0.0, 0.0)[0] - (-0.066)) < 1e-6
    # rotate pose 90 deg CCW: point on +y world is now in front of nose
    rotated = np.array([[0.0, 0.166]])
    assert abs(oc.box_signed_clearance(rotated, 0.0, 0.0, math.pi / 2)[0] - 0.10) < 1e-6


def test_reference_knots_and_boxes_helpers():
    knots = [(0.0, 0.0), (0.3, 0.0), (0.8, 0.3), (1.5, 0.25)]
    sg, ya, ua = oc.build_reference_from_knots(knots, goal_s=1.5, ds=0.01)
    assert abs(sg[0] - 0.0) < 1e-9 and abs(ya[0]) < 1e-9
    assert abs(sg[-1] - 1.5) < 1e-6 and abs(ya[-1] - 0.25) < 1e-6
    assert np.all(np.diff(sg) > 0)
    assert np.all(np.diff(ua) >= -1e-12)
    pts = oc.make_boxes_points(((0.5, 0.7, -0.1, 0.1),))
    assert len(pts) > 10
    assert pts[:, 0].min() >= 0.5 - 1e-9 and pts[:, 0].max() <= 0.7 + 1e-9
    assert pts[:, 1].min() >= -0.1 - 1e-9 and pts[:, 1].max() <= 0.1 + 1e-9


def test_make_avoid_plan_returns_structured_result():
    cloud = np.column_stack([np.linspace(0.8, 1.05, 12), np.zeros(12) + 0.02])
    cfg = oc.ObstacleConfig(mission_goal_s=2.0)
    p = oc.make_avoid_plan(0.0, 0.0, 0.0, cloud, cfg, require_initial_ok=True)
    assert 'plan_ok' in p and 's_grid' in p and 'y_arr' in p
    assert len(p['s_grid']) == len(p['y_arr']) > 2
    assert abs(p['y_arr'][0]) < 1e-9


def _light_samples(bad_cmd=False, bad_move=False):
    rows = []
    for i in range(400):
        t = i * 0.02
        light = 'red' if t < 2.0 else ('yellow' if t < 4.0 else 'green')
        cmd_v = 0.05 if (bad_cmd and t < 3.0) else (0.4 if t >= 4.2 else 0.0)
        if bad_move and t < 4.0:
            d = 0.015 * min(1.0, t / 1.0)
        else:
            d = 0.015 + 0.02 * max(0, int((t - 4.2) / 0.02)) if t >= 4.2 else (0.015 if bad_move else 0.0)
        rows.append({
            't': t, 'x': d, 'y': 0.0, 'cmd_v': cmd_v, 'cmd_w': 0.0,
            'd': d, 'light': light,
        })
    return rows


def test_station1_metrics_red_yellow_green_rules():
    ok = compute_station1_metrics(_light_samples(), t_green_cmd_rel=4.0)
    assert ok['points_light_score_trial'] == 5 and ok['points_light_physical'] == 5
    assert ok['cmd_zero_during_waiting'] is True

    bad_cmd = compute_station1_metrics(_light_samples(bad_cmd=True), t_green_cmd_rel=4.0)
    assert bad_cmd['points_light_score_trial'] == 0 and bad_cmd['points_light_physical'] == 0
    assert bad_cmd['cmd_zero_during_waiting'] is False

    bad_move = compute_station1_metrics(_light_samples(bad_move=True), t_green_cmd_rel=4.0)
    assert bad_move['points_light_physical'] == 0
    assert bad_move['pos_excursion_before_green_m'] > 0.01


def _s2_samples(x_jitter_m=0.0):
    t = np.arange(0.0, 10.0, 0.02)
    out = []
    t_entry = 1.0
    for ti in t:
        if ti < t_entry:
            d = 0.15 * (ti / t_entry)
            v = 0.15
            state = 'APPROACH'
        elif ti < 6.0:
            # 5 s sprint from 0.15 m to 2.70 m (physical accel_s = 5 s < 12 s)
            s = (ti - t_entry) / (6.0 - t_entry)
            d = 0.15 + (2.70 - 0.15) * s
            v = (2.70 - 0.15) / 5.0
            state = 'SPRINT'
        else:
            d = 2.70
            v = 0.0
            state = 'BRAKE_HOLD'
        # entry flag must be d>=first_stvor_d (0.16) and state=='SPRINT'
        if state == 'SPRINT' and d < 0.16:
            d = 0.16
        cmd_v = 0.0 if state == 'BRAKE_HOLD' else 0.5
        x = d + (x_jitter_m * math.sin(2.0 * math.pi * ti) if state == 'BRAKE_HOLD' else 0.0)
        out.append({
            't': float(ti), 'x': float(x), 'y': 0.0, 'yaw': 0.0, 'v': float(v if ti < 6.0 else 0.0),
            'w': 0.0, 'cmd_v': cmd_v, 'cmd_w': 0.0, 'd': float(d), 'v_des': float(v), 'state': state, 'light': 'none',
        })
    return out


def test_station2_metrics_physical_vs_strict_ekf_replay():
    cfg = SprintConfig()
    exact = compute_station2_metrics(_s2_samples(0.0), cfg)
    assert exact['points_braking'] == 4 and exact['points_sprint_bonus'] == 2
    assert exact['points_station2_total'] == 6
    assert exact['sim_replay_ptp3mm']['points_station2_total'] == 6
    assert exact['brake_s'] >= 1.0 and exact['accel_s_from_first_stvor_to_full_stop'] <= 12.0

    # Physically motionless (<1 cm travel), but EKF x wanders by +-5 mm -> score_trial 3 mm ptp replay rejects span
    drift = compute_station2_metrics(_s2_samples(0.005), cfg)
    assert drift['points_station2_total'] == 6
    assert drift['sim_replay_ptp3mm']['points_station2_total'] == 0
