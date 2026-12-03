from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class DriveConfig:
    kp: float = 2.5
    linear_speed: float = 0.10
    max_angular_speed: float = 0.8
    frame_timeout_s: float = 0.25
    ki: float = 0.0
    kd: float = 0.0
    derivative_tau_s: float = 0.12
    integral_limit: float = 0.8

    def __post_init__(self) -> None:
        if not isfinite(self.kp) or self.kp <= 0.0:
            raise ValueError('kp must be finite and positive')
        for name in ('ki', 'kd', 'derivative_tau_s', 'integral_limit'):
            value = getattr(self, name)
            if not isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if not 0.0 < self.linear_speed <= 0.40:
            raise ValueError('linear_speed must be within (0, 0.40]')
        if not 0.0 < self.max_angular_speed <= 1.25:
            raise ValueError('max_angular_speed must be within (0, 1.25]')
        if not isfinite(self.frame_timeout_s) or self.frame_timeout_s <= 0.05:
            raise ValueError('frame_timeout_s must be finite and greater than 0.05')


def _clamp(value: float, limit: float) -> float:
    return min(limit, max(-limit, value))


def _normalized_error(center_x: float, target_x: int, width: int) -> float:
    return (center_x - target_x) / (width / 2)


def p_command(center_x: float, target_x: int, width: int, config: DriveConfig) -> tuple[float, float, float]:
    """Return normalized error, forward speed and ROS yaw rate for a valid lane."""
    error = _normalized_error(center_x, target_x, width)
    angular = _clamp(-config.kp * error, config.max_angular_speed)
    return error, config.linear_speed, angular


@dataclass(frozen=True)
class ControlSample:
    error: float
    linear: float
    angular: float
    dt: float
    integral: float
    derivative: float


class PIDController:
    """Discrete control using camera stamps in one time scale."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._stamp_ns: int | None = None
        self._error = 0.0
        self._integral = 0.0
        self._derivative = 0.0

    def update(
        self, center_x: float, target_x: int, width: int, stamp_ns: int, config: DriveConfig,
    ) -> ControlSample:
        error = _normalized_error(center_x, target_x, width)
        p_angle = -config.kp * error
        dt = 0.0 if self._stamp_ns is None else (stamp_ns - self._stamp_ns) / 1e9
        if dt < 0.0 or dt >= config.frame_timeout_s:
            self.reset()
            dt = 0.0

        if dt > 0.0:
            raw_derivative = (error - self._error) / dt
            alpha = dt / (config.derivative_tau_s + dt)
            self._derivative += alpha * (raw_derivative - self._derivative)
            if config.ki > 0.0:
                candidate = _clamp(self._integral + error * dt, config.integral_limit)
                output = p_angle - config.ki * candidate - config.kd * self._derivative
                delta = -config.ki * (candidate - self._integral)
                if abs(output) <= config.max_angular_speed or output * delta <= 0.0:
                    self._integral = candidate

        if self._stamp_ns != stamp_ns:
            self._stamp_ns = stamp_ns
            self._error = error
        angular = _clamp(
            p_angle - config.ki * self._integral - config.kd * self._derivative,
            config.max_angular_speed,
        )
        return ControlSample(error, config.linear_speed, angular, dt, self._integral, self._derivative)


def fresh_frame(stamp_ns: int, ros_now_ns: int, wall_age_ns: int, timeout_s: float) -> bool:
    """Check capture age in ROS time and delivery age in monotonic time."""
    timeout_ns = timeout_s * 1_000_000_000
    return stamp_ns > 0 and 0 <= ros_now_ns - stamp_ns < timeout_ns and 0 <= wall_age_ns < timeout_ns
