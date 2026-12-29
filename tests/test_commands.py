import dataclasses
import math

import pytest

import config
from commands import (STOP, Command, degrees_from_steering, largest_wheel_degrees,
                      steering_from_degrees)


@pytest.mark.parametrize("steering, degrees", [(25, -45.0), (50, 0.0), (75, 45.0)])
def test_steering_scale(steering, degrees):
    assert degrees_from_steering(steering) == pytest.approx(degrees)
    assert steering_from_degrees(degrees) == pytest.approx(steering)


def test_largest_wheel_angles_of_the_measured_car():
    # Radius 16 and 11.5 to the middle of the car, so 15.87 and 11.32 to the rear axle.
    assert largest_wheel_degrees(is_left=True) == pytest.approx(14.1, abs=0.05)
    assert largest_wheel_degrees(is_left=False) == pytest.approx(19.5, abs=0.05)


@pytest.mark.parametrize("given, expected", [
    (-1000.0, 0.0), (-0.1, 0.0), (0.0, 0.0), (37.5, 37.5),
    (100.0, 100.0), (100.1, 100.0),
])
def test_command_is_limited_to_the_scale(given, expected):
    command = Command(given, given)
    assert command.steering == expected
    assert command.speed == expected


def test_large_angle_still_gives_a_legal_command():
    assert Command(steering_from_degrees(180.0), 50).steering == config.STEERING_MAX
    assert Command(steering_from_degrees(-180.0), 50).steering == config.STEERING_MIN


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_value_that_is_not_finite_is_refused(bad):
    with pytest.raises(ValueError):
        Command(bad, 50.0)
    with pytest.raises(ValueError):
        Command(50.0, bad)


@pytest.mark.parametrize("steering, speed", [(None, 50), (50, "fast")])
def test_wrong_type_is_rejected(steering, speed):
    with pytest.raises(TypeError):
        Command(steering, speed)


def test_stop_is_straight_with_zero_speed():
    assert STOP == Command(50, 0)


def test_command_cannot_be_changed():
    with pytest.raises(dataclasses.FrozenInstanceError):
        STOP.speed = 10
