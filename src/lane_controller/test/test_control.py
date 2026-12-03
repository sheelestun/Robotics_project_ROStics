import pytest

from lane_controller.control import DriveConfig, fresh_frame, p_command


@pytest.mark.parametrize(('center', 'angular'), [(400, -0.625), (240, 0.625), (320, 0.0), (600, -0.8)])
def test_p_direction_and_limit(center, angular):
    error, linear, actual_angular = p_command(center, 320, 640, DriveConfig())
    assert error == (center - 320) / 320
    assert linear == 0.10
    assert actual_angular == angular


@pytest.mark.parametrize(
    ('stamp', 'now', 'wall_age', 'valid'),
    [
        (1_000_000_000, 1_100_000_000, 50_000_000, True),
        (0, 0, 0, False),
        (1_000_000_000, 990_000_000, 0, False),
        (1_000_000_000, 1_250_000_000, 0, False),
        (1_000_000_000, 1_000_000_000, 250_000_000, False),
    ],
)
def test_frame_freshness(stamp, now, wall_age, valid):
    assert fresh_frame(stamp, now, wall_age, 0.25) is valid
