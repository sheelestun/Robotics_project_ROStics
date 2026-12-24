"""Render the actual front camera and the independent Gazebo position on one timeline."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from banner import overview, pixels
from score_trial import Trace


STATES = {
    'WAIT_GREEN': 'Ожидание зелёного', 'SPRINT': 'Разгон', 'BRAKE_HOLD': 'Остановка в зоне',
    'BUMPS_ZIGZAG': 'Неровности и зигзаг', 'ROADWORKS': 'Объезд блоков',
    'APPROACH_BAY': 'Подход к парковке', 'TURN_IN': 'Поворот к клетке',
    'PARK_IN': 'Въезд передом', 'PARK_HOLD': 'Стоянка', 'REVERSE': 'Выезд задним ходом',
    'TURN_OUT': 'Возврат на полосу', 'TO_GATE': 'Подход к шлагбауму',
    'WAIT_GATE': 'Ожидание подъёма', 'FINISH': 'Финишная шпилька', 'DONE': 'Финиш',
}
LIGHT = {'red': (58, 65, 244), 'yellow': (30, 196, 254), 'green': (134, 218, 26)}
SIDE = {'left': 'слева', 'right': 'справа'}
INK, WHITE, MUTED, MINT = (28, 22, 16), (247, 247, 237), (194, 179, 159), (192, 230, 76)
FPS = 15


@lru_cache(maxsize=24)
def font(size, bold):
    weight = '-Bold' if bold else ''
    return ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/DejaVuSans{weight}.ttf', size)


def label(frame, xy, text, size, color=WHITE, bold=False):
    # Only update the label's rectangle, not the entire video frame.
    face = font(size, bold)
    left, top, right, bottom = face.getbbox(text, anchor='lt')
    x, y = xy
    region = frame[y:y + bottom + 2, x:x + right - left + 2]
    canvas = Image.fromarray(region)
    ImageDraw.Draw(canvas).text((-left, 0), text, fill=color, font=face, anchor='lt')
    region[:] = np.asarray(canvas)


def base_frame(draw):
    frame = np.full((810, 1440, 3), INK, np.uint8)
    label(frame, (32, 27), 'AutoRace 2026', 34, bold=True)
    label(frame, (365, 37), 'Gazebo  /  robocar', 20, MUTED)
    cv2.line(frame, (32, 87), (1408, 87), (69, 61, 52), 1)
    label(frame, (768, 115), 'Бортовая камера', 22, MUTED)
    board = overview()
    for cy in (-.47, .21):
        for x in np.linspace(1.79, 2.41, 7, endpoint=False):
            a, b = pixels([(x, cy + .0375), (x + .057, cy - .0375)])
            cv2.rectangle(board, a, b, (39, 191, 251), -1)
    sign = -1 if draw['first'] == 'left' else 1
    for x in (-.19, -.68, -1.17):
        y = 1.72 + sign * .188
        lo, hi = pixels([(x - .0425, y + .09), (x + .0425, y - .09)])
        cv2.rectangle(board, lo, hi, (28, 96, 235), -1)
        cv2.rectangle(board, lo, hi, (36, 44, 75), 4)
        sign *= -1
    x = -1.22 if draw['occupied'] == 'left' else -.68
    lo, hi = pixels([(x - .06, .96), (x + .06, .78)])
    cv2.rectangle(board, lo, hi, (128, 226, 59), -1)
    cv2.rectangle(board, lo, hi, INK, 4)
    frame[112:754, 32:742] = cv2.resize(board, (710, 642), interpolation=cv2.INTER_AREA)
    free = 'слева' if draw['occupied'] == 'right' else 'справа'
    label(frame, (32, 770), f"Первый блок {SIDE[draw['first']]}. Свободная клетка {free}.", 18, MUTED)
    return frame


def screen(points):
    return np.rint(pixels(points) * [710 / 2601, 642 / 2351] + [32, 112]).astype(np.int32)


def render(folder):
    trace = Trace(folder)
    report = json.loads((folder / 'score.json').read_text())
    base = base_frame(trace.draw)
    files = sorted((folder / 'camera').glob('*.jpg'), key=lambda p: float(p.stem))
    stamps = np.array([float(path.stem) for path in files])
    green = trace.time(trace.light == 'green')
    path = screen(np.column_stack((trace.x, trace.y)))
    chassis = np.stack([screen(trace.point(dx, dy)) for dx, dy in
                        ((.066, .11), (.066, -.11), (-.213, -.11), (-.213, .11))], axis=1)
    mast, flag = screen([(-1.02, -.65), (-1.02, -.985)])
    light = screen([(-.605, -1.321)])[0]
    command = [
        'ffmpeg', '-nostdin', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
        '-s', '1440x810', '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264', '-threads', '3',
        '-preset', 'veryfast', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
        str(folder / 'run.mp4'),
    ]
    if not len(files) or not np.isfinite(green):
        raise ValueError('Missing camera or start signal')
    t0 = max(trace.t[0], stamps[0])
    timeline = np.arange(t0, trace.t[-1], 1 / FPS)
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        for t in timeline:
            i = max(0, np.searchsorted(trace.t, t, side='right') - 1)
            k = max(0, np.searchsorted(stamps, t, side='right') - 1)
            frame = base.copy()
            state = trace.rows[i]['state']
            frame[155:635, 768:1408] = cv2.imread(str(files[k]))
            cv2.polylines(frame, [path[:i+1]], False, (48, 34, 20), 6, cv2.LINE_AA)
            cv2.polylines(frame, [path[:i+1]], False, MINT, 3, cv2.LINE_AA)
            cv2.circle(frame, light, 9, INK, -1, cv2.LINE_AA)
            cv2.circle(frame, light, 6, LIGHT[trace.light[i]], -1, cv2.LINE_AA)
            cv2.circle(frame, mast, 4, INK, -1)
            if not trace.open[i]:
                cv2.line(frame, mast, flag, WHITE, 5, cv2.LINE_AA)
                cv2.line(frame, mast, flag, LIGHT['red'], 2, cv2.LINE_AA)
            cv2.fillConvexPoly(frame, chassis[i], WHITE, cv2.LINE_AA)
            cv2.polylines(frame, [chassis[i]], True, INK, 2, cv2.LINE_AA)
            cv2.line(frame, chassis[i, 0], chassis[i, 1], (52, 127, 254), 4, cv2.LINE_AA)
            elapsed = max(0, t - green)
            if report['lap_s'] is not None:
                elapsed = min(elapsed, report['lap_s'])
            label(frame, (768, 30), STATES.get(state, state), 28, bold=True)
            label(frame, (768, 671), 'Время круга', 18, MUTED)
            label(frame, (1000, 671), 'Скорость', 18, MUTED)
            label(frame, (1220, 671), 'Шлагбаум', 18, MUTED)
            label(frame, (768, 706), f'{elapsed:.2f} с', 28, MINT, True)
            label(frame, (1000, 706), f'{trace.v[i]:.2f} м/с', 26, WHITE, True)
            label(frame, (1220, 706), 'открыт' if trace.open[i] else 'закрыт', 26, WHITE, True)
            label(frame, (768, 770), 'Время симуляции  ·  траектория ведущей оси', 18, MUTED)
            if state == 'DONE' and report['verified']:
                label(frame, (1240, 29), '50 / 50', 32, MINT, True)
            encoder.stdin.write(frame.tobytes())
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError('Video encoding failed')
    cv2.imwrite(str(folder / 'finish.png'), frame)
    print(f'Rendered {len(timeline)} frames from {len(stamps)} camera images at {FPS} fps')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    render(parser.parse_args().folder)
