"""Compute green lens box and start_s0 from a fresh pre-arm camera frame for one-button launch.
Refuses (ok=False) if robot is not geometrically on the start straight."""
import json
import sys

import numpy as np

from track_full_core import auto_locate_green_box, FullCourseConfig, green_excess_map


def compute_start_s0(frame_bgr):
    im = frame_bgr.astype(np.float32)
    b, g, r = im[:, :, 0], im[:, :, 1], im[:, :, 2]
    gr = (g[:, 220:420] - r[:, 220:420]).mean(axis=1)
    if len(gr) < 340:
        return None, {'reason': 'frame_shape'}
    gr_top = float(np.median(gr[205:225]))
    gr_bot = float(np.median(gr[315:335]))
    if gr_top < 15.0 or (gr_top - gr_bot) < 14.0:
        return None, {'reason': 'teal_zone_edge_not_in_front', 'gr_top': round(gr_top, 1), 'gr_bot': round(gr_bot, 1)}
    mid = 0.5 * (gr_top + gr_bot)
    v_teal = None
    for v in range(205, 335):
        if gr[v] < mid and gr[v + 2] < mid:
            v1, v2 = gr[v - 1], gr[v]
            frac = (v1 - mid) / max(1e-3, (v1 - v2)) if v2 < v1 else 0.0
            v_teal = (v - 1) + max(0.0, min(1.0, frac))
            break
    if v_teal is None:
        return None, {'reason': 'teal_edge_row_not_found', 'gr_top': round(gr_top, 1), 'gr_bot': round(gr_bot, 1)}
    f, p, h = 200.0, 0.307, 0.1035
    yn = (v_teal - 240.0) / f
    d_cam = h * (1.0 - yn * np.tan(p)) / (yn + np.tan(p))
    d_axle = float(d_cam) + 0.065
    # teal rectangle left edge is x = -1.26 on banner (surface-09); START line x = -1.42 -> offset +0.16 m ahead of START
    start_s0 = 0.16 - d_axle
    info = {'v_teal': round(float(v_teal), 2), 'd_axle_to_teal_edge_m': round(d_axle, 4),
            'start_s0': round(start_s0, 4), 'gr_top': round(gr_top, 1), 'gr_bot': round(gr_bot, 1)}
    if not (-0.35 <= start_s0 <= 0.10):
        return None, {**info, 'reason': 'start_s0_out_of_allowed_band'}
    return round(start_s0, 4), info


def compute_auto_params(frames_bgr):
    if not frames_bgr:
        return {'ok': False, 'reason': 'no_camera_frames'}
    cfg = FullCourseConfig()  # green_box empty -> auto locate from red lens above dark housing
    box, ginfo = auto_locate_green_box(frames_bgr, cfg)
    start_s0, sinfo = compute_start_s0(frames_bgr[-1])
    if box is None:
        return {'ok': False, 'reason': 'green_pole_not_found', 'green_info': ginfo, 'start_info': sinfo}
    gr = green_excess_map(frames_bgr[-1])
    cur_peak = float(np.max(gr[box[1]:box[3], box[0]:box[2]]))
    # green lens must not currently show false ambient excess explosion (>120 means saturated huge area / wrong object)
    if cur_peak > 120.0:
        return {'ok': False, 'reason': 'green_roi_suspiciously_bright_prearm', 'cur_peak': round(cur_peak, 1), 'box': list(box)}
    if start_s0 is None:
        return {'ok': False, 'reason': 'not_on_start_straight', 'green_box': list(box), 'start_info': sinfo, 'cur_peak': round(cur_peak, 2)}
    return {
        'ok': True,
        'green_box': list(box),
        'start_s0': start_s0,
        'start_y0': 0.0,
        'cur_peak_prearm': round(cur_peak, 2),
        'green_info': ginfo,
        'start_info': sinfo,
    }


if __name__ == '__main__':
    import cv2
    for p in sys.argv[1:]:
        fr = cv2.imread(p)
        print(p, json.dumps(compute_auto_params([fr] if fr is not None else []), ensure_ascii=False))
