"""Remembers the lines around the car for a short time.

The camera sees only what is ahead. In a narrow turn the lines beside the car are
already outside the picture, but the wheels can still cross them. So the lines of
the last frames are kept, in the coordinates of the estimated motion.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Optional

import numpy as np

import config
from car_model import CarState
from detection import Detection


class LocalMap:
    def __init__(self, memory: float = config.MAP_MEMORY):
        """memory is in seconds. With 0 the map holds only the newest frame."""
        self._memory = memory
        self._borders = deque()  # (time, points) of each frame
        self._line = np.empty((0, 2))  # the middle of the lane, in driving order
        self._line_seen_at = -math.inf

    def add(self, detection: Detection, seen_from: CarState, captured_at: float,
            uses_lane: bool = True) -> None:
        """Add what one frame shows. seen_from is where the car was at that time.

        uses_lane is False while a turn is finished: the camera then sees mostly the
        outer border, and the middle of the lane cannot be trusted.
        """
        while self._borders and captured_at - self._borders[0][0] >= self._memory:
            self._borders.popleft()
        if captured_at - self._line_seen_at >= self._memory:
            self._line = np.empty((0, 2))
        if len(detection.border_points):
            points = detection.border_points[::config.MAP_POINT_STEP]
            self._borders.append((captured_at, seen_from.to_board(points)))

        # A line that is still far away is used only if there is nothing else.
        if detection.reaches_dashed_line or (detection.dashes and not detection.sees_borders):
            ends = [end for dash in detection.dashes for end in (dash.near, dash.far)]
            seen = seen_from.to_board(ends)
        elif detection.lane and uses_lane:
            # Without dashes the middle between the borders takes their place.
            seen = seen_from.to_board([place.center for place in detection.lane])
        else:
            return
        self._line = _replace_part(self._line, seen) if len(self._line) > 1 else seen
        self._line_seen_at = captured_at

    def borders_from(self, car: CarState) -> np.ndarray:
        """All remembered border points, as (forward, right) from the car."""
        if not self._borders:
            return np.empty((0, 2))
        return car.to_car(np.vstack([points for moment, points in self._borders]))

    def line_from(self, car: CarState) -> Optional[np.ndarray]:
        """The line ahead of the car with a point for each cm, or None if it is unknown.

        Behind its last point the line goes on with the same bend, because the
        camera often sees only the beginning of a turn. The part that is far behind
        the car is forgotten here.
        """
        line = _evenly_spaced(self._line)
        if len(line) < config.MAP_LINE_POINTS_MIN:
            return None
        from_car = car.to_car(line)
        nearest = int(np.argmin(np.linalg.norm(from_car, axis=1)))
        if nearest > config.MAP_LINE_BEHIND:
            self._line = line[nearest - config.MAP_LINE_BEHIND:]
        return np.vstack([from_car[max(0, nearest - 2):], _continuation(from_car)])


def _replace_part(line: np.ndarray, seen: np.ndarray) -> np.ndarray:
    """The remembered line, with the new points in place of the part they cover."""
    first = int(np.argmin(np.linalg.norm(line - seen[0], axis=1)))
    to_end = np.linalg.norm(line - seen[-1], axis=1)
    last = int(np.argmin(to_end))
    # The rest is kept only if the new points really end on the old line.
    joins = last >= first and to_end[last] < config.MAP_JOIN_DISTANCE
    rest = line[last + 1:] if joins else np.empty((0, 2))
    return np.vstack([line[:first], seen, rest])


def _evenly_spaced(line: np.ndarray) -> np.ndarray:
    """The same line with a point for each cm."""
    if len(line) < 2:
        return line
    steps = np.linalg.norm(np.diff(line, axis=0), axis=1)
    # Points that are almost the same would give the line a wild direction.
    is_new = np.append(True, steps > 0.2)
    line = line[is_new]
    distances = np.append(0.0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1)))
    wanted = np.arange(0.0, distances[-1], 1.0)
    return np.column_stack([np.interp(wanted, distances, line[:, axis]) for axis in (0, 1)])


def _continuation(line: np.ndarray) -> np.ndarray:
    """Points that continue an evenly spaced line with the bend of its last part."""
    steps = np.diff(line, axis=0)
    headings = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
    count = min(config.MAP_BEND_LENGTH, len(headings) - 1)
    limit = 1 / config.MAP_BEND_RADIUS_MIN
    bend = np.clip((headings[-1] - headings[-1 - count]) / count, -limit, limit)
    ahead = headings[-3:].mean() + bend * np.arange(1, config.MAP_CONTINUATION + 1)
    return line[-1] + np.cumsum(np.column_stack([np.cos(ahead), np.sin(ahead)]), axis=0)
