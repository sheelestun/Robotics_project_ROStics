from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class DetectorConfig:
    roi_y_min: float = 0.42
    roi_y_max: float = 0.72
    sample_y: float = 0.53
    target_x: float = 0.50
    yellow_hsv_min: tuple[int, int, int] = (14, 110, 100)
    yellow_hsv_max: tuple[int, int, int] = (42, 255, 255)
    white_hsv_min: tuple[int, int, int] = (0, 0, 185)
    white_hsv_max: tuple[int, int, int] = (179, 55, 255)
    support_half_height: float = 0.02
    min_support: float = 0.60
    max_stripe_width: float = 0.12
    max_row_step: float = 0.025
    min_lane_width: float = 0.18
    max_lane_width: float = 0.90

    def __post_init__(self) -> None:
        if not 0.0 <= self.roi_y_min < self.sample_y < self.roi_y_max <= 1.0:
            raise ValueError('Expected roi_y_min < sample_y < roi_y_max within [0, 1]')
        if not 0.0 < self.target_x < 1.0:
            raise ValueError('target_x must be within (0, 1)')
        if not 0.0 < self.support_half_height <= min(
            self.sample_y - self.roi_y_min, self.roi_y_max - self.sample_y
        ):
            raise ValueError('The support window must fit inside the ROI')
        if not 0.0 < self.min_support <= 1.0:
            raise ValueError('min_support must be within (0, 1]')
        if not 0.0 < self.max_stripe_width <= 0.5 or not 0.0 < self.max_row_step <= 0.5:
            raise ValueError('Stripe width and row step limits must be within (0, 0.5]')
        if not 0.0 < self.min_lane_width < self.max_lane_width <= 1.0:
            raise ValueError('Expected 0 < min_lane_width < max_lane_width <= 1')
        for color, low, high in (
            ('yellow', self.yellow_hsv_min, self.yellow_hsv_max),
            ('white', self.white_hsv_min, self.white_hsv_max),
        ):
            if len(low) != 3 or len(high) != 3 or not all(
                0 <= a <= b <= limit for a, b, limit in zip(low, high, (179, 255, 255))
            ):
                raise ValueError(f'Invalid {color} HSV interval')


@dataclass(frozen=True)
class LaneEstimate:
    reason: str
    sample_y: int
    target_x: int
    yellow_x: int | None
    white_x: int | None
    center_x: float | None

    @property
    def valid(self) -> bool:
        return self.center_x is not None


@dataclass(frozen=True)
class Detection:
    estimate: LaneEstimate
    roi_top: int
    roi_bottom: int
    yellow_mask: np.ndarray
    white_mask: np.ndarray


def _stripe_centers(row: np.ndarray, max_width: int) -> list[int]:
    edges = np.flatnonzero(np.diff(np.pad(row != 0, (1, 1))))
    return [
        int((start + end - 1) // 2)
        for start, end in zip(edges[::2], edges[1::2])
        if 2 <= end - start <= max_width
    ]


def _boundary(
    mask: np.ndarray, row: int, half_height: int, config: DetectorConfig, *, left: bool
) -> int | None:
    width = mask.shape[1]
    split = width // 2
    max_width = max(2, round(width * config.max_stripe_width))
    max_step = max(1, round(width * config.max_row_step))
    centers = [
        [x for x in _stripe_centers(line, max_width) if (x < split) == left]
        for line in mask[row - half_height:row + half_height + 1]
    ]

    candidates = centers[half_height]
    if not candidates:
        return None
    anchor = candidates[0] if left else candidates[-1]
    support = 1
    for rows in (reversed(centers[:half_height]), centers[half_height + 1:]):
        previous = anchor
        for row_candidates in rows:
            if not row_candidates:
                break
            closest = min(row_candidates, key=lambda x: abs(x - previous))
            if abs(closest - previous) > max_step:
                break
            support += 1
            previous = closest

    return anchor if support / len(centers) >= config.min_support else None


def detect_lane(rgb: np.ndarray, config: DetectorConfig = DetectorConfig()) -> Detection:
    """Estimate the lane at one image row from an H×W×3 uint8 RGB frame."""
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 8:
        raise ValueError('Expected an RGB uint8 image of at least 8×8 pixels')

    height, width = rgb.shape[:2]
    top = int(height * config.roi_y_min)
    y = int(height * config.sample_y)
    bottom = max(y + 1, int(height * config.roi_y_max))
    target = int(width * config.target_x)
    hsv = cv2.cvtColor(rgb[top:bottom], cv2.COLOR_RGB2HSV)
    yellow = cv2.inRange(hsv, config.yellow_hsv_min, config.yellow_hsv_max)
    white = cv2.inRange(hsv, config.white_hsv_min, config.white_hsv_max)
    half_height = min(round(height * config.support_half_height), y - top, bottom - 1 - y)
    left = _boundary(yellow, y - top, half_height, config, left=True)
    right = _boundary(white, y - top, half_height, config, left=False)

    center = None
    if left is None and right is None:
        reason = 'boundaries_missing'
    elif left is None:
        reason = 'yellow_missing'
    elif right is None:
        reason = 'white_missing'
    elif not config.min_lane_width <= (right - left) / width <= config.max_lane_width:
        reason = 'implausible_width'
    else:
        center = (left + right) / 2
        reason = 'ok'

    return Detection(LaneEstimate(reason, y, target, left, right, center), top, bottom, yellow, white)
