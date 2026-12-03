from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class DriveConfig:
    kp: float = 2.5
    linear_speed: float = 0.10
    max_angular_speed: float = 0.8
    frame_timeout_s: float = 0.25

    def __post_init__(self) -> None:
        if not isfinite(self.kp) or self.kp <= 0.0:
            raise ValueError('kp must be finite and positive')
        if not 0.0 < self.linear_speed <= 0.40:
            raise ValueError('linear_speed must be within (0, 0.40]')
        if not 0.0 < self.max_angular_speed <= 1.25:
            raise ValueError('max_angular_speed must be within (0, 1.25]')
        if not isfinite(self.frame_timeout_s) or self.frame_timeout_s <= 0.05:
            raise ValueError('frame_timeout_s must be finite and greater than 0.05')


def p_command(center_x: float, target_x: int, width: int, config: DriveConfig) -> tuple[float, float, float]:
    """Return normalized error, forward speed and ROS yaw rate for a valid lane."""
    error = (center_x - target_x) / (width / 2)
    limit = config.max_angular_speed
    angular = min(limit, max(-limit, -config.kp * error))
    return error, config.linear_speed, angular


def fresh_frame(stamp_ns: int, ros_now_ns: int, wall_age_ns: int, timeout_s: float) -> bool:
    """Check capture age in ROS time and delivery age in monotonic time."""
    timeout_ns = timeout_s * 1_000_000_000
    return stamp_ns > 0 and 0 <= ros_now_ns - stamp_ns < timeout_ns and 0 <= wall_age_ns < timeout_ns
