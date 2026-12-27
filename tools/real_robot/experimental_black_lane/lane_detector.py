#!/usr/bin/env python3
"""Two-row black-pipe lane detector for robocar camera (640x480 MJPG)."""
import cv2
import numpy as np


class RowCfg:
    def __init__(self, sample_y, lx_win, rx_win, exp_l, exp_r, min_wf, max_wf):
        self.sample_y = sample_y
        self.lx_win = lx_win
        self.rx_win = rx_win
        self.exp_l = exp_l
        self.exp_r = exp_r
        self.min_wf = min_wf
        self.max_wf = max_wf


NEAR_CFG = RowCfg(0.52, (0.02, 0.36), (0.64, 0.98), 0.09, 0.85, 0.40, 0.98)
FAR_CFG = RowCfg(0.45, (0.10, 0.40), (0.60, 0.88), 0.214, 0.727, 0.30, 0.75)

DARK_V_MAX = 65
CLOSE_W = 17
SUPPORT_HH_FRAC = 0.015
MIN_SUPPORT = 0.55
MIN_STRIPE_PX = 8
MAX_STRIPE_WF = 0.11
MAX_ROW_STEP_WF = 0.02
MAX_TRACK_JUMP_WF = 0.12


def _runs(row, min_px, max_px):
    edges = np.flatnonzero(np.diff(np.pad(row != 0, (1, 1))))
    return [(int(s), int(e - 1)) for s, e in zip(edges[::2], edges[1::2]) if min_px <= e - s <= max_px]


def _candidates(mask_roi, y_rel, hh, w):
    max_w = max(MIN_STRIPE_PX + 1, round(w * MAX_STRIPE_WF))
    max_step = max(2, round(w * MAX_ROW_STEP_WF))
    y0 = max(0, y_rel - hh)
    y1 = min(mask_roi.shape[0], y_rel + hh + 1)
    band = mask_roi[y0:y1]
    rows_runs = [_runs(line, MIN_STRIPE_PX, max_w) for line in band]
    mid_idx = max(0, min(len(rows_runs) - 1, y_rel - y0))
    out = []
    for (s, e) in rows_runs[mid_idx]:
        anchor = (s + e) // 2
        support = 1
        for seq in (reversed(rows_runs[:mid_idx]), rows_runs[mid_idx + 1:]):
            p = anchor
            for rr in seq:
                if not rr:
                    break
                best = min(rr, key=lambda r: abs((r[0] + r[1]) // 2 - p))
                c = (best[0] + best[1]) // 2
                if abs(c - p) > max_step:
                    break
                support += 1
                p = c
        if support / max(1, len(rows_runs)) >= MIN_SUPPORT:
            out.append(anchor)
    return sorted(out)


def _pick_in_window(cands, win, exp_x, prev_x, w):
    lo, hi = int(win[0] * w), int(win[1] * w)
    inside = [c for c in cands if lo <= c <= hi]
    if not inside:
        return None, 'win_empty'
    ref = prev_x if prev_x is not None else exp_x
    best = min(inside, key=lambda c: abs(c - ref))
    if prev_x is not None and abs(best - prev_x) > w * MAX_TRACK_JUMP_WF:
        return None, 'jump'
    return best, 'ok'


def detect_row(mask_roi, h, w, rcfg, prev_l=None, prev_r=None):
    y = int(h * rcfg.sample_y)
    hh = max(1, round(h * SUPPORT_HH_FRAC))
    top = int(h * 0.36)
    y_rel = y - top
    cands = _candidates(mask_roi, y_rel, hh, w)
    lx, lreason = _pick_in_window(cands, rcfg.lx_win, rcfg.exp_l * w, prev_l, w)
    rx, rreason = _pick_in_window(cands, rcfg.rx_win, rcfg.exp_r * w, prev_r, w)
    center = None
    wf = None
    reason = 'ok'
    if lx is None or rx is None:
        reason = f'l:{lreason}|r:{rreason}'
    else:
        wf = (rx - lx) / w
        if not (rcfg.min_wf <= wf <= rcfg.max_wf):
            reason = f'width_out({wf:.2f})'
            lx = rx = None
        else:
            center = (lx + rx) / 2.0
    return {
        'reason': reason,
        'y': y,
        'left': lx,
        'right': rx,
        'center': center,
        'wf': wf,
    }


class LaneDetector:
    def __init__(self):
        self.prev = {
            'nl': None, 'nr': None, 'fl': None, 'fr': None,
        }

    def process(self, bgr):
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        dark = cv2.inRange(hsv, (0, 0, 0), (179, 255, DARK_V_MAX))
        top, bot = int(h * 0.36), int(h * 0.68)
        roi = cv2.morphologyEx(dark[top:bot], cv2.MORPH_CLOSE, np.ones((3, CLOSE_W), np.uint8))

        near = detect_row(roi, h, w, NEAR_CFG, self.prev['nl'], self.prev['nr'])
        far = detect_row(roi, h, w, FAR_CFG, self.prev['fl'], self.prev['fr'])

        if near['left'] is not None:
            self.prev['nl'], self.prev['nr'] = near['left'], near['right']
        if far['left'] is not None:
            self.prev['fl'], self.prev['fr'] = far['left'], far['right']

        target_x = 0.5 * w
        e_lat = (near['center'] - target_x) / (0.5 * w) if near['center'] is not None else None
        e_ang = (far['center'] - near['center']) / (0.5 * w) if (far['center'] is not None and near['center'] is not None) else None

        return {
            'near': near,
            'far': far,
            'e_lat': e_lat,
            'e_ang': e_ang,
            'both_ok': near['center'] is not None and far['center'] is not None,
            'top': top,
            'bot': bot,
        }


def draw_diag(bgr, det, extra=''):
    h, w = bgr.shape[:2]
    vis = bgr.copy()
    cv2.rectangle(vis, (0, det['top']), (w, det['bot']), (200, 80, 255), 1)
    cv2.line(vis, (w // 2, det['top']), (w // 2, det['bot']), (160, 160, 160), 1)
    for row, col_l, col_r, col_c in ((det['near'], (0, 255, 255), (255, 255, 255), (0, 255, 0)),
                                     (det['far'], (0, 200, 255), (200, 200, 255), (0, 200, 200))):
        y = row['y']
        cv2.line(vis, (0, y), (w, y), (255, 220, 0), 1)
        if row['left'] is not None:
            cv2.circle(vis, (int(row['left']), y), 6, col_l, -1)
        if row['right'] is not None:
            cv2.circle(vis, (int(row['right']), y), 6, col_r, -1)
        if row['center'] is not None:
            cv2.circle(vis, (int(round(row['center'])), y), 6, col_c, -1)
    el = f"{det['e_lat']:+.3f}" if det['e_lat'] is not None else 'NA'
    ea = f"{det['e_ang']:+.3f}" if det['e_ang'] is not None else 'NA'
    cv2.putText(vis, f"el={el} ea={ea} {extra}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    return vis
