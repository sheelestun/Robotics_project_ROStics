"""Rasterise the final AutoRace 2026 meshes for the independent judge and video."""
from pathlib import Path

import cv2
import numpy as np


MESHES = Path(__file__).resolve().parents[1] / 'src/my_robot/robot_bringup/worlds/autorace_2026/meshes'
SCALE = 500  # pixels per metre
WIDTH, HEIGHT = 2601, 2351


def pixels(xy):
    return np.rint(np.asarray(xy) * [SCALE, -SCALE] + [1300, 1175]).astype(np.int32)


def surface(layer):
    mesh = (MESHES / f'surface-{layer:02d}.stl').read_bytes()
    count = int.from_bytes(mesh[80:84], 'little')
    if len(mesh) != 84 + 50 * count:
        raise ValueError(f'Expected binary STL for layer {layer}')
    triangles = np.ndarray((count, 3, 3), dtype='<f4', buffer=mesh,
                           offset=96, strides=(50, 12, 4))
    return pixels(triangles[:, :, :2])


def draw_layer(canvas, layer, color):
    for triangle in surface(layer):
        cv2.fillConvexPoly(canvas, triangle, color)


def wheel_clearance(points):
    # The background starts 26 mm outside the far edge of the road tapes.
    # Measure to it, then remove this dark border. Parking is an open cut-out.
    mask = np.ones((HEIGHT, WIDTH), dtype=np.uint8)
    draw_layer(mask, 8, 0)
    distance = cv2.distanceTransform(mask, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    u, v = pixels(points).T
    inside = (u >= 0) & (v >= 0) & (u < WIDTH) & (v < HEIGHT)
    margin = np.full(len(points), -0.026)
    margin[inside] = distance[v[inside], u[inside]] / SCALE - 0.026
    return margin


def overview():
    board = np.full((HEIGHT, WIDTH, 3), (207, 220, 223), dtype=np.uint8)
    colors = {1: (56, 49, 39), 7: (139, 91, 39), 9: (98, 111, 21), 14: (50, 86, 108),
              2: (233, 245, 249), 3: (29, 185, 251), 10: (252, 240, 218)}
    for index, color in colors.items():
        draw_layer(board, index, color)
    return board
