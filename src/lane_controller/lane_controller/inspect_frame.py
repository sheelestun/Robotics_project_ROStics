import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2

from .detector import detect_lane
from .visualization import render_debug


def main() -> None:
    parser = argparse.ArgumentParser(description='Evaluate lane detection on one RGB image.')
    parser.add_argument('image', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='Path for the debug PNG')
    args = parser.parse_args()
    bgr = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
    if bgr is None:
        parser.error(f'Cannot read image: {args.image}')
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    detection = detect_lane(rgb)
    debug = cv2.cvtColor(render_debug(rgb, detection), cv2.COLOR_RGB2BGR)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(args.output), debug):
        parser.error(f'Cannot save image: {args.output}')
    estimate = detection.estimate
    print(json.dumps({'valid': estimate.valid, **asdict(estimate)}))


if __name__ == '__main__':
    main()
