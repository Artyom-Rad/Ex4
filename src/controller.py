"""Decides steering and speed from what the camera sees.

The controller is in one of four states:

FOLLOW        the dashed line is visible: steer along it.
FINISH_TURN   the line was lost in a turn: follow the part that was seen before,
              and when it is used up, keep the steering a little longer.
ALIGN         only border lines are visible: steer to the center between them.
STOPPED       nothing to follow: stop.

A frame is old when it arrives, and a command needs time to reach the car. So
every point is first moved to where it will be when the command takes effect.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional

import numpy as np

import config
from car_model import CarState, MotionEstimate
from commands import STOP, Command, largest_wheel_degrees, steering_from_degrees
from detection import Detection
from laps import LapTracker


class DrivingState(Enum):
    FOLLOW = "follow"
    FINISH_TURN = "finish turn"
    ALIGN = "align"
    STOPPED = "stopped"


@dataclass(frozen=True)
class RememberedLine:
    """The dashed line as it was last seen, in the coordinates of the estimate."""

    points: np.ndarray
    is_turn: bool
    seen_at: float


class Controller:
    def __init__(self, turn_speed: float = config.TURN_SPEED,
                 straight_speed: float = config.STRAIGHT_SPEED):
        self.state = DrivingState.STOPPED
        self.lap_tracker = LapTracker()
        self._turn_speed = turn_speed
        self._straight_speed = straight_speed
        self._motion = MotionEstimate()
        self._steering = config.STEERING_CENTER
        self._last_turn_side = 1.0  # 1 is right. The first turn of a clockwise lap.
        self._remembered = None
        self._straight_frames = 0
        self._last_time = None
        self._last_captured_at = None
        self._any_line_seen_at = None

    def decide(self, detection: Detection, captured_at: float, now: float) -> Command:
        """The command for a frame that was taken at one time and is handled now."""
        elapsed = 0.0 if self._last_time is None else now - self._last_time
        self._add_stop_after_gap(now)
        self._last_time, self._last_captured_at = now, captured_at
        self.lap_tracker.update(now, self._motion.advance_to(now))
        seen_from = self._motion.state_at(captured_at)
        drive_from = self._motion.advance_to(now + config.COMMAND_DELAY)

        if detection.sees_dashed_line or detection.sees_borders or self._any_line_seen_at is None:
            self._any_line_seen_at = captured_at
        self.state = self._next_state(detection, captured_at, drive_from)
        if self.state is DrivingState.FOLLOW:
            self._steer_to(*self._follow(detection, captured_at, seen_from, drive_from), elapsed)
        elif self.state is DrivingState.FINISH_TURN:
            line = self._remembered_line_ahead(captured_at, drive_from)
            if line is not None:
                self._steer_to(*_slope_and_offset(line), elapsed)
        elif self.state is DrivingState.ALIGN:
            self._steer_to(*self._align(detection, seen_from, drive_from), elapsed)
        # A stopping car keeps its steering too, so that it does not roll out of a turn.
        command = Command(self._steering, self._choose_speed(detection))
        self._motion.add_command(now, command)
        return command

    def _add_stop_after_gap(self, now: float) -> None:
        """The pipeline stops the car when the newest frame gets too old."""
        if self._last_time is not None:
            stop_time = max(self._last_time, self._last_captured_at + config.FRESHNESS_WINDOW)
            if now > stop_time:
                self._motion.add_command(stop_time, STOP)

    def _choose_speed(self, detection: Detection) -> float:
        is_straight = self.state is DrivingState.FOLLOW and _is_straight_ahead(detection)
        if is_straight and self._remembers_turn_ahead():
            self.lap_tracker.note_memory_use()
            is_straight = False
        self._straight_frames = self._straight_frames + 1 if is_straight else 0
        if self.state is DrivingState.STOPPED:
            return config.SPEED_STOP
        if self._straight_frames >= config.STRAIGHT_FRAMES_MIN:
            return self._straight_speed
        return self._turn_speed

    def _remembers_turn_ahead(self) -> bool:
        """From the second lap on, the track memory can also ask to slow down."""
        distance = self.lap_tracker.distance_to_remembered_turn()
        return distance is not None and distance < config.BRAKING_DISTANCE

    def _next_state(self, detection: Detection, captured_at: float,
                    drive_from: CarState) -> DrivingState:
        if detection.reaches_dashed_line:
            return DrivingState.FOLLOW
        if captured_at - self._any_line_seen_at > config.BLIND_TURN_TIME:
            return DrivingState.STOPPED
        was_on_line = self.state in (DrivingState.FOLLOW, DrivingState.FINISH_TURN)
        # The car can also turn by the borders alone, before it ever saw the dashed line.
        lost_in_turn = (was_on_line and self._remembered is not None
                        and self._remembered.is_turn)
        if lost_in_turn and self._remembered_line_ahead(captured_at, drive_from) is not None:
            return DrivingState.FINISH_TURN
        if (lost_in_turn and self._is_steering()
                and captured_at - self._remembered.seen_at <= config.BLIND_TURN_TIME):
            # In a wide turn the dashes leave the picture at the side. The borders that
            # are still visible belong to the outside of the turn, so keep turning.
            return DrivingState.FINISH_TURN
        if detection.sees_borders:
            return DrivingState.ALIGN
        if detection.sees_dashed_line:
            return DrivingState.FOLLOW  # the line is far away, but there is nothing else
        if self._is_steering() and self.state is not DrivingState.STOPPED:
            return DrivingState.FINISH_TURN
        return DrivingState.STOPPED

    def _is_steering(self) -> bool:
        return abs(self._steering - config.STEERING_CENTER) > config.IN_TURN_STEERING

    def _remembered_line_ahead(self, captured_at: float,
                               drive_from: CarState) -> Optional[np.ndarray]:
        """The remembered line as seen from the car now, or None if it is used up."""
        if (self._remembered is None
                or captured_at - self._remembered.seen_at > config.FINISH_TURN_TIME):
            return None
        line = drive_from.to_car(self._remembered.points)
        # Without the part that the car has passed.
        line = line[np.argmin(np.linalg.norm(line, axis=1)):]
        return line if np.linalg.norm(line[-1]) > config.CENTER_DISTANCE else None

    def _follow(self, detection: Detection, captured_at: float,
                seen_from: CarState, drive_from: CarState):
        line = detection.yellow_line
        is_turn = self._is_steering() or _bend(detection) > config.TURN_ANGLE
        self._remembered = RememberedLine(seen_from.to_board(line), is_turn, captured_at)
        orange, blue = _move([detection.orange, detection.blue], seen_from, drive_from)
        centers = _move([place.center for place in detection.lane] or line, seen_from, drive_from)
        return _direction_degrees(blue - orange), _point_ahead(centers)[1], _early_turn(centers)

    def _align(self, detection: Detection, seen_from: CarState, drive_from: CarState):
        if not detection.lane or (len(detection.lane) == 1 and detection.border_ahead is not None):
            # A border blocks the way, and a single picture does not tell on which
            # side the lane continues. Most likely it is the side of the last turn.
            return self._last_turn_side * config.BLOCKED_SLOPE, 0.0, 0.0
        centers = [place.center for place in detection.lane]
        return _slope_and_offset(_move(centers, seen_from, drive_from))

    def _steer_to(self, slope: float, offset: float, early_turn: float, elapsed: float) -> None:
        """Move the steering toward the steering formula, or into a left turn that cannot wait."""
        angle = config.SLOPE_GAIN * slope + config.CENTER_GAIN * offset
        if early_turn < 0:
            angle = min(angle, early_turn)  # left is negative, so this is the stronger one
        target = min(max(steering_from_degrees(angle), config.STEERING_MIN), config.STEERING_MAX)
        weight = 1.0 - math.exp(-elapsed / config.STEERING_SMOOTHING)
        self._steering += (target - self._steering) * weight
        if self._is_steering():
            self._last_turn_side = math.copysign(1.0, self._steering - config.STEERING_CENTER)


def _move(points, seen_from: CarState, drive_from: CarState) -> np.ndarray:
    """Points seen from one car position, as they look from another one."""
    return drive_from.to_car(seen_from.to_board(points))


def _direction_degrees(vector: np.ndarray) -> float:
    """Angle of a (forward, right) vector from straight ahead, positive to the right."""
    return math.degrees(math.atan2(vector[1], vector[0]))


def _index_ahead(line: np.ndarray) -> int:
    """Index of the line point that is closest to the control distance."""
    distances = np.linalg.norm(line, axis=1)
    return int(np.argmin(np.abs(distances - config.CENTER_DISTANCE)))


def _point_ahead(line: np.ndarray) -> np.ndarray:
    return line[_index_ahead(line)]


def _early_turn(line: np.ndarray) -> float:
    """Wheel angle in degrees for a left turn that has to start now, or 0 if it can wait.

    The circle from the rear axle through a point that is `right` to the side and
    `distance` away has the radius distance ** 2 / (2 * right). If that is about the
    tightest left circle of the car, the point can only be reached by turning now.
    """
    sharpest = 0.0
    for point in line:
        distance = np.linalg.norm(point)
        if config.CENTER_DISTANCE <= distance <= config.EARLY_TURN_DISTANCE:
            curvature = 2 * point[1] / distance ** 2
            angle = math.degrees(math.atan(config.WHEELBASE * curvature))
            sharpest = min(sharpest, angle)  # left is negative
    can_wait = sharpest > -config.EARLY_TURN_SHARE * largest_wheel_degrees(is_left=True)
    return 0.0 if can_wait else sharpest


def _slope_and_offset(line: np.ndarray):
    """Direction of a line at the control distance, how far to the right it is there,
    and the angle for an early turn."""
    index = _index_ahead(line)
    if len(line) == 1:
        return 0.0, line[index, 1], _early_turn(line)
    start = min(index, len(line) - 2)
    return (_direction_degrees(line[start + 1] - line[start]), line[index, 1],
            _early_turn(line))


def _bend(detection: Detection) -> float:
    """The strongest turn of the visible line away from straight ahead, in degrees."""
    # Measured from dash to dash, because one short dash can be drawn at an odd angle.
    middles = [dash.middle for dash in detection.dashes]
    return max((abs(_direction_degrees(step)) for step in np.diff(middles, axis=0)), default=0.0)


def _is_straight_ahead(detection: Detection) -> bool:
    """True if the track is seen up to the braking distance and does not bend."""
    return (detection.yellow_line[-1, 0] >= config.BRAKING_DISTANCE
            and _bend(detection) < config.TURN_ANGLE)
