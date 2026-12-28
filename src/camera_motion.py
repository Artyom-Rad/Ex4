"""Measures how the car really moved, from the pictures of its own camera.

Turning: when the car turns right, everything above the horizon moves left in the
picture. The room is far away, so driving forward hardly moves it.

Speed: the lines of an earlier frame are moved back by many possible distances. The
distance at which they lie best on the lines of the newest frame was driven.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

import config
from camera_model import CameraModel

PEAK_SIZE = 2  # pixels to each side of the peak that belong to it
DISTANCES = np.arange(0.0, config.MOTION_DISTANCE_MAX, config.MOTION_DISTANCE_STEP)


@dataclass(frozen=True)
class MeasuredMotion:
    """The movement between two frames. The turn is in radians, positive to the right."""

    start_time: float
    end_time: float
    turn: float
    speed: Optional[float] = None  # cm per second, None if the lines do not show it
    speed_time: Optional[float] = None  # the middle of the time over which it was measured


class RoomView:
    """Cuts out the room above the horizon, with the same width for every degree."""

    def __init__(self, camera_model: CameraModel):
        step = 1 / config.ROOM_PIXELS_PER_DEGREE
        sideways, up = np.meshgrid(
            np.arange(-config.ROOM_VIEW_SIDE, config.ROOM_VIEW_SIDE, step),
            np.arange(config.ROOM_VIEW_TOP, config.ROOM_VIEW_BOTTOM, -step))
        pixels = camera_model.pixels_of_directions(
            sideways.ravel(), up.ravel(), config.DETECTION_WIDTH, config.DETECTION_HEIGHT)
        self._columns = pixels[:, 0].reshape(up.shape).astype(np.float32)
        self._rows = pixels[:, 1].reshape(up.shape).astype(np.float32)

    def look(self, small_image: np.ndarray) -> np.ndarray:
        """The room in gray, from a frame of detection size."""
        gray = cv2.cvtColor(small_image, cv2.COLOR_BGR2GRAY)
        return cv2.remap(gray, self._columns, self._rows, cv2.INTER_LINEAR)


def _edges(room: np.ndarray) -> np.ndarray:
    """The room without noise and without slow changes of brightness."""
    room = room.astype(np.float32)
    return (cv2.GaussianBlur(room, (0, 0), config.ROOM_BLUR_FINE)
            - cv2.GaussianBlur(room, (0, 0), config.ROOM_BLUR_COARSE))


def _sideways_shift(before: np.ndarray, after: np.ndarray) -> tuple:
    """How many pixels the picture moved to the right, and how well it matches, 0 to 1.

    This is phase correlation: a shift changes only the phase of the frequencies of a
    picture. With only the phase left, the inverse transform has one peak, at the shift.
    cv2.phaseCorrelate does the same, but a frequency that is almost missing in both
    pictures sometimes ruins its result.
    """
    product = np.conj(np.fft.rfft2(before)) * np.fft.rfft2(after)
    strength = np.abs(product)
    # The small addition keeps frequencies that are almost missing from counting fully.
    weak = config.ROOM_WEAK_FREQUENCY * strength.mean() + np.finfo(np.float32).tiny
    peaks = np.fft.irfft2(product / (strength + weak), before.shape)
    height, width = peaks.shape
    row, column = np.unravel_index(int(np.argmax(peaks)), peaks.shape)
    # The mean position of the pixels around the peak is more exact than one pixel.
    near = np.arange(-PEAK_SIZE, PEAK_SIZE + 1)
    peak = np.maximum(peaks[np.ix_((row + near) % height, (column + near) % width)], 0.0)
    response = float(peak.sum())
    if response == 0.0:
        return 0.0, 0.0
    shift = column + float((peak.sum(axis=0) * near).sum()) / response
    # A shift to the left appears at the right end.
    return (shift + width / 2) % width - width / 2, min(response, 1.0)


def points_for_motion(lines: np.ndarray) -> np.ndarray:
    """The line pixels that are kept to measure the speed.

    Far lines are blurred, and less exact after the change to a view from above.
    """
    near = lines[lines[:, 0] < config.MOTION_VIEW_FAR]
    return near[::config.MOTION_POINT_STEP].astype(np.float32)


@dataclass(frozen=True)
class _Seen:
    """What is kept of one frame."""

    captured_at: float
    heading: float  # sum of all the measured turns
    lines: np.ndarray


class CameraMotion:
    """Compares each frame with the ones before it. Used by one thread only."""

    def __init__(self):
        self._room = None
        self._room_seen_at = None
        self._window = None  # makes the edges of the room picture fade out
        self._heading = 0.0
        self._frames = deque()  # frames that the newest one can be compared with

    def add(self, room: Optional[np.ndarray], lines: np.ndarray, captured_at: float,
            expected_speed: float) -> Optional[MeasuredMotion]:
        """The movement since the frame before, or None if the room does not show it."""
        previous_room, previous_time = self._room, self._room_seen_at
        self._room = None if room is None else _edges(room)
        self._room_seen_at = captured_at
        turn = None
        # After a longer gap the commands tell more than two pictures.
        if (self._room is not None and previous_room is not None
                and 0 < captured_at - previous_time <= config.MOTION_TIME_MAX):
            turn = self._turn_between(previous_room, self._room, captured_at - previous_time)
        if turn is None:
            self._frames.clear()  # the heading between older frames and new ones is unknown
        else:
            self._heading += turn
        seen = _Seen(captured_at, self._heading, lines)
        speed, speed_time = self._speed_until(seen, expected_speed)
        self._frames.append(seen)
        if turn is None:
            return None
        return MeasuredMotion(previous_time, captured_at, turn, speed, speed_time)

    def _turn_between(self, before: np.ndarray, after: np.ndarray,
                      duration: float) -> Optional[float]:
        if self._window is None:
            self._window = cv2.createHanningWindow(after.shape[::-1], cv2.CV_32F)
        shift, response = _sideways_shift(before * self._window, after * self._window)
        degrees = -shift / config.ROOM_PIXELS_PER_DEGREE
        is_match = (response >= config.ROOM_RESPONSE_MIN
                    and abs(degrees) <= config.TURN_RATE_MAX * duration)
        return math.radians(degrees) if is_match else None

    def _speed_until(self, newest: _Seen, expected_speed: float) -> tuple:
        """Speed and the time it belongs to. Both are None if it cannot be measured."""
        # Over a longer time the distance is larger, and its error matters less.
        while (len(self._frames) > 1
               and newest.captured_at - self._frames[1].captured_at >= config.MOTION_TIME_MIN):
            self._frames.popleft()
        if not self._frames:
            return None, None
        oldest = self._frames[0]
        duration = newest.captured_at - oldest.captured_at
        if not config.MOTION_TIME_MIN <= duration <= config.MOTION_TIME_MAX:
            return None, None
        distance = driven_distance(oldest.lines, newest.lines, newest.heading - oldest.heading,
                                   expected_speed * duration)
        if distance is None:
            return None, None
        return distance / duration, (oldest.captured_at + newest.captured_at) / 2


def driven_distance(before: np.ndarray, after: np.ndarray, turn: float,
                    expected: float) -> Optional[float]:
    """How far the car drove between two views of the same lines, in cm.

    Dashes look the same after one more dash, so among distances that fit about
    equally well, the one closest to the expected distance is chosen.
    """
    if (min(len(before), len(after)) < config.MOTION_POINTS_MIN
            or expected > DISTANCES[-1] - config.MOTION_RANGE_RESERVE):
        return None
    cost, is_known = _cost_of_distances(before, after, turn)
    if not is_known.any():
        return None
    best = int(np.argmin(cost + config.MOTION_SURPRISE_COST * np.abs(DISTANCES - expected)))
    # At the end of the range the best distance may be a larger one that was not tried.
    is_at_end = best == len(cost) - 1 or not is_known[best + 1]
    contrast = np.median(cost[is_known]) - cost[best]
    if (is_at_end or cost[best] > config.MOTION_COST_MAX
            or contrast < config.MOTION_CONTRAST_MIN):
        return None
    return float(DISTANCES[best] + _lowest_point(cost, best) * config.MOTION_DISTANCE_STEP)


def _cost_of_distances(before: np.ndarray, after: np.ndarray, turn: float) -> tuple:
    """The mean error of the lines for each distance, and where there are enough points."""
    to_line = _distance_to_lines(after)
    # The car drove along an arc, so on average in the direction in the middle of the turn.
    forward = before[:, 0] - DISTANCES[:, np.newaxis] * math.cos(turn / 2)
    right = before[:, 1] - DISTANCES[:, np.newaxis] * math.sin(turn / 2)
    moved_forward = forward * math.cos(turn) + right * math.sin(turn)
    moved_right = right * math.cos(turn) - forward * math.sin(turn)
    # Points that have left the picture cannot be compared.
    side = np.minimum(moved_forward * config.MOTION_VIEW_SLOPE - 2.0, config.GROUND_VIEW_SIDE)
    is_visible = (moved_forward > config.MOTION_VIEW_NEAR) & (np.abs(moved_right) < side)
    rows, columns = _picture_position(moved_forward, moved_right)
    height, width = to_line.shape
    errors = to_line[np.clip(rows, 0, height - 1), np.clip(columns, 0, width - 1)]
    # A border along the driving direction looks the same after any distance. Its points
    # tell nothing, and would hide what the dashes tell.
    largest = np.where(is_visible, errors, 0.0).max(axis=0)
    smallest = np.where(is_visible, errors, config.MOTION_ERROR_MAX).min(axis=0)
    is_used = is_visible & (largest - smallest > config.MOTION_ERROR_CHANGE_MIN)
    counts = is_used.sum(axis=1)
    is_known = counts >= config.MOTION_POINTS_MIN
    cost = np.where(is_known, (errors * is_used).sum(axis=1) / np.maximum(counts, 1),
                    config.MOTION_ERROR_MAX)
    return cost, is_known


def _distance_to_lines(lines: np.ndarray) -> np.ndarray:
    """A picture of the ground: for each pixel the distance to the nearest line, in cm."""
    size = (round((config.MOTION_VIEW_FAR + 2 * config.MOTION_VIEW_MARGIN)
                  * config.GROUND_PIXELS_PER_CM),
            round(2 * (config.GROUND_VIEW_SIDE + config.MOTION_VIEW_MARGIN)
                  * config.GROUND_PIXELS_PER_CM))
    picture = np.full(size, 255, np.uint8)
    rows, columns = _picture_position(lines[:, 0], lines[:, 1])
    picture[rows, columns] = 0
    distance = cv2.distanceTransform(picture, cv2.DIST_L2, 3) / config.GROUND_PIXELS_PER_CM
    # One missing line must not outweigh all the others.
    return np.minimum(distance, config.MOTION_ERROR_MAX)


def _picture_position(forward: np.ndarray, right: np.ndarray) -> tuple:
    side = config.GROUND_VIEW_SIDE + config.MOTION_VIEW_MARGIN
    rows = np.round((forward + config.MOTION_VIEW_MARGIN) * config.GROUND_PIXELS_PER_CM)
    columns = np.round((right + side) * config.GROUND_PIXELS_PER_CM)
    return rows.astype(int), columns.astype(int)


def _lowest_point(cost: np.ndarray, best: int) -> float:
    """Where a parabola through the best value and its neighbors is lowest, -0.5 to 0.5."""
    if not 0 < best < len(cost) - 1:
        return 0.0
    before, middle, after = cost[best - 1:best + 2]
    bend = before - 2 * middle + after
    return float(0.5 * (before - after) / bend) if bend > 0 else 0.0
