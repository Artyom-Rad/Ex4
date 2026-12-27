"""How the car moves. Used by the simulator, and to estimate where the car is.

The car follows the bicycle model: each axle is treated as one wheel in its
middle. A fast car slides a little, so its turns get wider, as measured. No flipping.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

import config
from commands import (STOP, Command, degrees_from_steering, largest_wheel_degrees,
                      speed_kept_in_turn, tightest_radius)


@dataclass(frozen=True)
class CarState:
    """Position of the middle of the rear axle, heading in radians and speed."""

    position_x: float
    position_y: float
    heading: float
    speed: float = 0.0

    def to_board(self, points) -> np.ndarray:
        """Convert (forward, right) points around the rear axle to board points."""
        forward, right = np.asarray(points, dtype=float).T
        cosine, sine = math.cos(self.heading), math.sin(self.heading)
        return np.column_stack([
            self.position_x + forward * cosine - right * sine,
            self.position_y + forward * sine + right * cosine,
        ])

    def to_car(self, points) -> np.ndarray:
        """Convert board points to (forward, right) points. The inverse of to_board."""
        offsets = np.asarray(points, dtype=float) - (self.position_x, self.position_y)
        cosine, sine = math.cos(self.heading), math.sin(self.heading)
        return np.column_stack([
            offsets[:, 0] * cosine + offsets[:, 1] * sine,
            offsets[:, 1] * cosine - offsets[:, 0] * sine,
        ])

    def wheel_points(self) -> np.ndarray:
        """Outer edges of the four wheels on the board."""
        half_front = config.FRONT_TRACK_WIDTH / 2
        half_rear = config.REAR_TRACK_WIDTH / 2
        return self.to_board([
            (config.WHEELBASE, -half_front), (config.WHEELBASE, half_front),
            (0.0, -half_rear), (0.0, half_rear),
        ])


def wheel_angle(steering: float) -> float:
    """Front wheel angle in radians, limited to the turning radius of each side."""
    requested = degrees_from_steering(steering)
    limited = min(max(requested, -largest_wheel_degrees(True)), largest_wheel_degrees(False))
    return math.radians(limited)


def real_speed(speed_command: float) -> float:
    """Speed in cm per second that the car reaches with a speed command."""
    return float(np.interp(speed_command, *zip(*config.REAL_SPEEDS)))


def next_speed(speed, target_speed, duration: float):
    """The speed after a short time. The car brakes faster than it speeds up."""
    response_time = np.where(target_speed > speed, config.SPEED_UP_TIME, config.SLOW_DOWN_TIME)
    return target_speed + (speed - target_speed) * np.exp(-duration / response_time)


def turn_per_cm(steering: float, speed: float) -> float:
    """Change of heading in radians for each cm, positive to the right."""
    angle = wheel_angle(steering)
    is_left = angle < 0
    # A turn with less than full steering gets wider by the same factor as a full one.
    grip = tightest_radius(is_left) / tightest_radius(is_left, speed)
    return grip * math.tan(angle) / config.WHEELBASE


def move_car(state: CarState, command: Command, duration: float) -> CarState:
    """State of the car after driving with one command for a short time."""
    angle = wheel_angle(command.steering)
    share = angle / math.radians(largest_wheel_degrees(angle < 0))
    target_speed = real_speed(command.speed) * float(speed_kept_in_turn(share))
    speed = float(next_speed(state.speed, target_speed, duration))
    turn = turn_per_cm(command.steering, speed) * speed * duration
    middle_heading = state.heading + turn / 2
    return CarState(
        state.position_x + speed * duration * math.cos(middle_heading),
        state.position_y + speed * duration * math.sin(middle_heading),
        state.heading + turn,
        speed,
    )


class MotionEstimate:
    """Estimates the movement of the car from the commands that were sent to it.

    The car reports nothing back, so small errors add up. That is good enough for
    the short time between taking a frame and reacting to it.
    """

    def __init__(self):
        self.state = CarState(0.0, 0.0, 0.0)
        self._time = None
        self._command = STOP
        self._waiting = deque()  # commands that have not reached the car yet
        self._history = deque(maxlen=config.MOTION_HISTORY_LENGTH)

    def add_command(self, sent_at: float, command: Command) -> None:
        self._waiting.append((sent_at + config.COMMAND_DELAY, command))

    def advance_to(self, end_time: float) -> CarState:
        """The estimated state at a time that is not before the last call."""
        if self._time is None:
            self._time = end_time
        while self._time < end_time:
            while self._waiting and self._waiting[0][0] <= self._time:
                self._command = self._waiting.popleft()[1]
            step = min(config.SIMULATION_STEP, end_time - self._time)
            self.state = move_car(self.state, self._command, step)
            self._time += step
            self._history.append((self._time, self.state))
        return self.state

    def state_at(self, past_time: float) -> CarState:
        """The estimated state at an earlier time, or the oldest one still known."""
        for moment, state in reversed(self._history):
            if moment <= past_time:
                return state
        return self._history[0][1] if self._history else self.state
