"""Measure the corner clearance of the sampled route against the asphalt STL."""
import argparse
import csv
from math import cos, sin
from pathlib import Path

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', type=Path, nargs='+')
    parser.add_argument(
        '--mesh', type=Path,
        default=Path('src/my_robot/robot_bringup/worlds/autorace_2026/meshes/surface-01.stl'),
    )
    args = parser.parse_args()
    mesh = args.mesh.read_bytes()
    face_count = int.from_bytes(mesh[80:84], 'little')
    if len(mesh) != 84 + 50 * face_count:
        parser.error('Expected a binary STL')
    triangles = np.ndarray(
        (face_count, 3, 3), dtype='<f4', buffer=mesh, offset=96, strides=(50, 12, 4)
    )[:, :, :2]
    scale = 1000  # one pixel per millimetre
    origin = 25 - np.floor(triangles.min(axis=(0, 1)) * scale)
    width, height = np.ceil(triangles.max(axis=(0, 1)) * scale + origin + 26).astype(int)

    def pixels(points):
        return np.rint(points * scale + origin).astype(np.int32)

    mask = np.zeros((height, width), dtype=np.uint8)
    for triangle in pixels(triangles):
        cv2.fillConvexPoly(mask, triangle, 255)
    distance = cv2.distanceTransform(mask, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    # Envelope relative to the front axle from the pinned robocar Xacro.
    corners = np.array([[-0.214, -0.111], [-0.214, 0.111], [0.067, -0.111], [0.067, 0.111]])
    for route in args.route:
        clearances = []
        with route.open() as stream:
            for row in csv.DictReader(line for line in stream if not line.startswith('#')):
                x, y, yaw = map(float, (row['x'], row['y'], row['yaw']))
                rotation = np.array([[cos(yaw), sin(yaw)], [-sin(yaw), cos(yaw)]])
                current = pixels(corners @ rotation + [x, y])
                for px, py in current:
                    clearance = distance[py, px] if 0 <= px < width and 0 <= py < height else 0
                    clearances.append(float(clearance))

        if not clearances:
            parser.error(f'There are no data rows in {route}')
        minimum = min(clearances)
        prefix = f'{route.stem}: ' if len(args.route) > 1 else ''
        print(f'{prefix}Poses: {len(clearances) // 4}, minimum corner clearance: {minimum:.1f} mm')
        if minimum <= 0:
            raise SystemExit(f'A sampled corner leaves the asphalt mesh: {route}')


if __name__ == '__main__':
    main()
