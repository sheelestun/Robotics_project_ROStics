from pathlib import Path

import cv2
import numpy as np
import pytest

from lane_controller.detector import DetectorConfig, detect_lane
from lane_controller.visualization import render_debug


FRAMES = Path(__file__).resolve().parents[3] / 'evidence/stage1/autorace2026'


@pytest.mark.parametrize(
    ('folder', 'yellow_range', 'white_range'),
    [('straight', (125, 140), (490, 515)), ('turn-inner', (105, 130), (520, 545))],
)
def test_real_lane_stays_between_marked_boundaries(folder, yellow_range, white_range):
    paths = sorted((FRAMES / folder).glob('*.png'))
    assert len(paths) == 3
    for path in paths:
        rgb = cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)
        estimate = detect_lane(rgb).estimate

        assert estimate.valid
        assert yellow_range[0] <= estimate.yellow_x <= yellow_range[1]
        assert white_range[0] <= estimate.white_x <= white_range[1]
        assert estimate.center_x == (estimate.yellow_x + estimate.white_x) / 2


@pytest.mark.parametrize('folder', ['turn', 'parking'])
def test_real_frames_without_yellow_boundary_have_no_center(folder):
    paths = sorted((FRAMES / folder).glob('*.png'))
    assert len(paths) == 3
    for path in paths:
        rgb = cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)
        estimate = detect_lane(rgb).estimate

        assert not estimate.valid
        assert estimate.reason == 'yellow_missing'
        assert estimate.white_x is not None


def test_transverse_mark_and_missing_boundary_do_not_form_lane():
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[:, 65:72] = (255, 215, 0)
    rgb[124:128, 170:290] = (255, 255, 255)

    detection = detect_lane(rgb)

    assert detection.estimate.reason == 'white_missing'
    assert detection.estimate.yellow_x == 68
    assert not detection.estimate.valid
    assert render_debug(rgb, detection).shape == (480, 640, 3)


def test_only_one_row_of_a_matching_color_is_not_enough():
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[int(0.53 * 240), 65:72] = (255, 215, 0)
    rgb[:, 245:252] = (255, 255, 255)

    assert detect_lane(rgb).estimate.reason == 'yellow_missing'


def test_invalid_roi_and_hsv_ranges():
    with pytest.raises(ValueError, match='roi_y_min'):
        DetectorConfig(sample_y=0.9)
    with pytest.raises(ValueError, match='yellow HSV'):
        DetectorConfig(yellow_hsv_max=(180, 255, 255))
