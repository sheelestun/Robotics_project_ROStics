import pytest

from lane_controller.control import DriveConfig, PIDController, p_command


def test_p_equivalence_at_irregular_intervals():
    controller = PIDController()
    config = DriveConfig()
    for center, stamp in ((360, 1_000), (420, 50_001_000), (290, 190_001_000), (560, 220_001_000)):
        sample = controller.update(center, 320, 640, stamp, config)
        assert (sample.error, sample.linear, sample.angular) == p_command(center, 320, 640, config)


def test_pd_uses_camera_interval_and_start_has_no_derivative():
    controller = PIDController()
    config = DriveConfig(kd=0.1, derivative_tau_s=0.1)
    first = controller.update(320, 320, 640, 1_000_000_000, config)
    second = controller.update(352, 320, 640, 1_200_000_000, config)
    duplicate = controller.update(352, 320, 640, 1_200_000_000, config)
    assert first.derivative == 0
    assert second.dt == pytest.approx(0.2)
    assert second.derivative == pytest.approx(1 / 3)
    assert second.angular == pytest.approx(-0.25 - 0.1 / 3)
    assert duplicate.dt == 0 and duplicate.derivative == second.derivative


def test_integral_cannot_accumulate_when_limited_in_same_direction():
    controller = PIDController()
    config = DriveConfig(ki=0.5)
    controller.update(480, 320, 640, 1_000_000_000, config)
    limited = controller.update(480, 320, 640, 1_100_000_000, config)
    recovered = controller.update(352, 320, 640, 1_200_000_000, config)

    assert limited.angular == -0.8
    assert limited.integral == 0
    assert recovered.integral == pytest.approx(0.01)
    assert recovered.angular == pytest.approx(-0.255)


def test_integral_bound_and_reset():
    controller = PIDController()
    config = DriveConfig(ki=1.0, kd=0.2, integral_limit=0.01)
    controller.update(340, 320, 640, 1_000_000_000, config)
    second = controller.update(360, 320, 640, 1_100_000_000, config)
    assert second.integral == pytest.approx(0.01)
    assert second.derivative > 0

    controller.reset()
    resumed = controller.update(360, 320, 640, 1_150_000_000, config)
    assert resumed.dt == resumed.integral == resumed.derivative == 0
    new_clock = controller.update(360, 320, 640, 100_000_000, config)
    assert new_clock.dt == new_clock.integral == new_clock.derivative == 0


@pytest.mark.parametrize('bad', [{'ki': -0.1}, {'kd': float('nan')}, {'integral_limit': float('inf')}])
def test_bad_cfg_rejected(bad):
    with pytest.raises(ValueError):
        DriveConfig(**bad)
