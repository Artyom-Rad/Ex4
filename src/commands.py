"""The command that every part of the program uses to drive a car."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

import config


@dataclass(frozen=True)
class Command:
    """Steering from 0 to 100 (50 is straight) and speed from 0 to 100."""

    steering: float
    speed: float

    def __post_init__(self):
        if math.isnan(self.steering) or math.isnan(self.speed):
            raise ValueError("steering and speed must be numbers")
        steering = min(max(self.steering, config.STEERING_MIN), config.STEERING_MAX)
        speed = min(max(self.speed, config.SPEED_STOP), config.SPEED_MAX)
        object.__setattr__(self, "steering", steering)
        object.__setattr__(self, "speed", speed)


STOP = Command(config.STEERING_CENTER, config.SPEED_STOP)


def steering_from_degrees(degrees: float) -> float:
    """Convert an angle, positive to the right, to the steering scale."""
    return config.STEERING_CENTER + degrees / config.DEGREES_PER_STEERING_UNIT


def degrees_from_steering(steering: float) -> float:
    return (steering - config.STEERING_CENTER) * config.DEGREES_PER_STEERING_UNIT


def tightest_radius(is_left: bool, real_speed: float = 0.0) -> float:
    """Radius of a turn with full steering, to the middle of the rear axle, in cm.

    It was measured to the middle of the car, which is half a wheelbase further ahead and
    drives a slightly larger circle.
    """
    measured = config.TURNING_RADII_LEFT if is_left else config.TURNING_RADII_RIGHT
    speeds, radii = zip(*measured)
    radius = float(np.interp(real_speed, speeds, radii))
    return math.sqrt(radius ** 2 - (config.WHEELBASE / 2) ** 2)


def largest_wheel_degrees(is_left: bool) -> float:
    """The largest angle of the front wheels, from the slowest measured turn."""
    return math.degrees(math.atan(config.WHEELBASE / tightest_radius(is_left)))
