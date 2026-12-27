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
    (100.0, 100.0), (100.1, 100.0), (math.inf, 100.0), (-math.inf, 0.0),
])
def test_command_is_limited_to_the_scale(given, expected):
    command = Command(given, given)
    assert command.steering == expected
    assert command.speed == expected


def test_large_angle_still_gives_a_legal_command():
    assert Command(steering_from_degrees(180.0), 50).steering == config.STEERING_MAX
    assert Command(steering_from_degrees(-180.0), 50).steering == config.STEERING_MIN


@pytest.mark.parametrize("steering, speed", [(math.nan, 50.0), (50.0, math.nan)])
def test_not_a_number_never_becomes_part_of_a_command(steering, speed):
    try:
        command = Command(steering, speed)
    except ValueError:
        return  # rejecting the value is also acceptable
    assert 0.0 <= command.steering <= 100.0
    assert 0.0 <= command.speed <= 100.0


@pytest.mark.parametrize("steering, speed", [(None, 50), (50, "fast")])
def test_wrong_type_is_rejected(steering, speed):
    with pytest.raises(TypeError):
        Command(steering, speed)


def test_stop_is_straight_with_zero_speed():
    assert STOP == Command(50, 0)


def test_command_cannot_be_changed():
    with pytest.raises(dataclasses.FrozenInstanceError):
        STOP.speed = 10
