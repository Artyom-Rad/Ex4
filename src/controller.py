"""Decides steering and speed from what the camera sees.

The planner finds the steering. The controller is in one of four states, which
decide if the car may drive and how fast:

FOLLOW        the dashed line is visible.
FINISH_TURN   the line was lost in a turn: drive on by the remembered lines.
ALIGN         only border lines are visible: drive between them.
STOPPED       nothing to follow: stop.

A frame is old when it arrives, and a command needs time to reach the car. So the
plan starts where the car will be when the command takes effect.
"""

from __future__ import annotations

import math
from enum import Enum

import numpy as np

import config
from camera_motion import CameraMotion
from car_model import CarState, MotionEstimate
from commands import STOP, Command
from detection import Detection
from laps import LapTracker
from local_map import LocalMap
from planner import Planner


class DrivingState(Enum):
    FOLLOW = "follow"
    FINISH_TURN = "finish turn"
    ALIGN = "align"
    STOPPED = "stopped"


class Controller:
    def __init__(self, turn_speed: float = config.TURN_SPEED,
                 straight_speed: float = config.STRAIGHT_SPEED,
                 map_memory: float = config.MAP_MEMORY):
        self.state = DrivingState.STOPPED
        self.lap_tracker = LapTracker()
        self._turn_speed = turn_speed
        self._straight_speed = straight_speed
        self._motion = MotionEstimate()
        self._camera_motion = CameraMotion()
        self._steering = config.STEERING_CENTER
        self._map = LocalMap(map_memory)
        self._planner = Planner()
        self._is_line_in_turn = False  # when the dashed line was last seen
        self._line_seen_at = -math.inf
        self._straight_frames = 0
        self._last_time = None
        self._last_captured_at = None
        self._any_line_seen_at = -math.inf

    def decide(self, detection: Detection, captured_at: float, now: float) -> Command:
        """The command for a frame that was taken at one time and is handled now."""
        self._add_stop_after_gap(now)
        self._last_time, self._last_captured_at = now, captured_at
        self._motion.advance_to(now)
        self._correct_motion(detection, captured_at)
        self.lap_tracker.update(now, self._motion.state_at(now))
        seen_from = self._motion.state_at(captured_at)
        drive_from = self._motion.advance_to(now + config.COMMAND_DELAY)

        if detection.sees_dashed_line or detection.sees_borders:
            self._any_line_seen_at = captured_at
        is_turning = self._is_turning(now, drive_from)
        self.state = self._next_state(detection, captured_at, is_turning)
        if self.state is DrivingState.FOLLOW:
            self._is_line_in_turn = is_turning or _bend(detection) > config.TURN_ANGLE
            self._line_seen_at = captured_at
        self._map.add(detection, seen_from, captured_at,
                      uses_lane=self.state is DrivingState.ALIGN)
        speed = self._choose_speed(detection)
        # A stopping car keeps its steering, so that it does not roll out of a turn.
        if self.state is not DrivingState.STOPPED:
            self._steering = self._planner.plan(self._map, drive_from, speed,
                                                self._motion.speed_factor)
        command = Command(self._steering, speed)
        self._motion.add_command(now, command)
        return command

    def _correct_motion(self, detection: Detection, captured_at: float) -> None:
        """Replace the estimated movement up to this frame by what the camera saw."""
        measured = self._camera_motion.add(detection.room, detection.motion_points,
                                           captured_at, self._motion.state_at(captured_at).speed)
        if measured is not None:
            self._motion.correct(measured)

    def _add_stop_after_gap(self, now: float) -> None:
        """The pipeline stops the car when the newest frame gets too old."""
        if self._last_time is not None:
            stop_time = max(self._last_time, self._last_captured_at + config.FRESHNESS_WINDOW)
            if now > stop_time:
                self._motion.add_command(stop_time, STOP)

    def _choose_speed(self, detection: Detection) -> float:
        is_straight = detection.reaches_dashed_line and _is_straight_ahead(detection)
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

    def _is_turning(self, now: float, drive_from: CarState) -> bool:
        earlier = self._motion.state_at(now - config.TURNING_WINDOW)
        change = math.degrees(abs(drive_from.heading - earlier.heading))
        return change > config.TURNING_DEGREES

    def _next_state(self, detection: Detection, captured_at: float,
                    is_turning: bool) -> DrivingState:
        if detection.reaches_dashed_line:
            return DrivingState.FOLLOW
        if captured_at - self._any_line_seen_at > config.BLIND_TURN_TIME:
            return DrivingState.STOPPED
        was_on_line = self.state in (DrivingState.FOLLOW, DrivingState.FINISH_TURN)
        # The car can also turn by the borders alone, before it ever saw the dashed line.
        if (was_on_line and self._is_line_in_turn
                and captured_at - self._line_seen_at <= config.FINISH_TURN_TIME):
            return DrivingState.FINISH_TURN
        if detection.sees_borders:
            return DrivingState.ALIGN
        if detection.sees_dashed_line:
            return DrivingState.FOLLOW  # the line is far away, but there is nothing else
        if is_turning and self.state is not DrivingState.STOPPED:
            return DrivingState.FINISH_TURN
        return DrivingState.STOPPED


def _direction_degrees(vector: np.ndarray) -> float:
    """Angle of a (forward, right) vector from straight ahead, positive to the right."""
    return math.degrees(math.atan2(vector[1], vector[0]))


def _bend(detection: Detection) -> float:
    """The strongest turn of the visible line away from straight ahead, in degrees."""
    # Measured from dash to dash, because one short dash can be drawn at an odd angle.
    middles = [dash.middle for dash in detection.dashes]
    return max((abs(_direction_degrees(step)) for step in np.diff(middles, axis=0)), default=0.0)


def _is_straight_ahead(detection: Detection) -> bool:
    """True if the track is seen up to the braking distance and does not bend."""
    return (detection.yellow_line[-1, 0] >= config.BRAKING_DISTANCE
            and _bend(detection) < config.TURN_ANGLE)
