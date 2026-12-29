"""Remembers the lines around the car for a short time.

The camera sees only what is ahead. In a narrow turn the lines beside the car are
already outside the picture, but the wheels can still cross them. So the lines of
the last frames are kept, in the coordinates of the estimated motion.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Optional

import cv2
import numpy as np

import config
from car_model import CarState
from detection import Detection


CAR_MIDDLE = np.array([config.WHEELBASE / 2, 0.0])


class LocalMap:
    def __init__(self, memory: float = config.MAP_MEMORY):
        """memory is in seconds. With 0 the map holds only the newest frame."""
        self._memory = memory
        self._borders = deque()  # (time, points) of each frame
        self._sure_borders = deque()  # the same, only points that were close to the car
        self._line = np.empty((0, 2))  # the middle of the lane, in driving order
        self._line_seen_at = -math.inf

    def forget_old(self, captured_at: float) -> None:
        """Forget what was seen too long before this frame. Also needed before the first use."""
        for borders in (self._borders, self._sure_borders):
            while borders and captured_at - borders[0][0] >= self._memory:
                borders.popleft()
        if captured_at - self._line_seen_at >= self._memory:
            self._line = np.empty((0, 2))

    def without_false_dashes(self, detection: Detection, seen_from: CarState) -> Detection:
        """The detection without dashes that cannot belong to our lane.

        A piece of a border, the edge of the board, or a drawing in its corner can look
        like a dash. The remembered lines show that it lies on a border or behind one.
        """
        borders = _seen_from(seen_from, self._sure_borders)
        if not detection.dashes or not len(borders):
            return detection
        # A dash is reached from the nearest point of the line, or from a car in the lane.
        # From a car on a border nothing lies in between, also not on the wrong side.
        line = seen_from.to_car(self._line) if len(self._line) else self._line
        is_in_lane = (not self.is_outside(seen_from)
                      and _gap(CAR_MIDDLE, borders) >= config.MAP_CAR_TO_BORDER)
        car_in_lane = [CAR_MIDDLE] if is_in_lane or not len(line) else []
        dashes = [dash for dash in detection.dashes
                  if _gap(dash.middle, borders) >= config.MAP_DASH_TO_BORDER
                  and any(not _crosses(start, dash.middle, borders)
                          for start in _nearest(line, dash.middle) + car_in_lane)]
        if len(dashes) == len(detection.dashes):
            return detection
        return detection.with_dashes(dashes)

    def is_outside(self, car: CarState) -> Optional[bool]:
        """True if a remembered border lies between the car and the remembered line.

        None if the line is unknown or too far away to tell.
        """
        borders = _seen_from(car, self._sure_borders)
        if not len(borders) or not len(self._line):
            return None
        line = car.to_car(self._line)
        gaps = np.linalg.norm(line - CAR_MIDDLE, axis=1)
        nearest = int(np.argmin(gaps))
        if gaps[nearest] > config.MAP_LANE_REACH:
            return None
        return _crosses(CAR_MIDDLE, line[nearest], borders)

    def add(self, detection: Detection, seen_from: CarState, captured_at: float,
            uses_lane: bool = True) -> None:
        """Add what one frame shows. seen_from is where the car was at that time.

        uses_lane is False while a turn is finished: the camera then sees mostly the
        outer border, and the middle of the lane cannot be trusted.
        """
        self.forget_old(captured_at)
        if len(detection.border_points):
            points = detection.border_points[::config.MAP_POINT_STEP]
            self._borders.append((captured_at, seen_from.to_board(points)))
            is_close = np.linalg.norm(points, axis=1) < config.MAP_SURE_DISTANCE
            self._sure_borders.append((captured_at, seen_from.to_board(points[is_close])))

        # A line that is still far away is used only if there is nothing else.
        if detection.reaches_dashed_line or (detection.dashes and not detection.sees_borders):
            ends = [end for dash in detection.dashes for end in (dash.near, dash.far)]
            seen = seen_from.to_board(ends)
        elif detection.lane and uses_lane:
            # Without dashes the middle between the borders takes their place.
            centers = self._centers_in_lane(detection, seen_from)
            if not centers:
                return
            seen = seen_from.to_board(centers)
        else:
            return
        self._line = _replace_part(self._line, seen) if len(self._line) > 1 else seen
        self._line_seen_at = captured_at

    def _centers_in_lane(self, detection: Detection, seen_from: CarState) -> list:
        """The middle of the lane, as far as no remembered border lies in between.

        With one visible border, its wrong side can look like the lane.
        """
        centers = [place.center for place in detection.lane]
        borders = _seen_from(seen_from, self._sure_borders)
        if not len(borders) or not len(self._line):
            return centers
        line = seen_from.to_car(self._line)
        before = line[np.argmin(np.linalg.norm(line - centers[0], axis=1))]
        for index, center in enumerate(centers):
            if _crosses(before, center, borders):
                return centers[:index]
            before = center
        return centers

    def borders_from(self, car: CarState) -> np.ndarray:
        """All remembered border points, as (forward, right) from the car."""
        return _seen_from(car, self._borders)

    def line_from(self, car: CarState,
                  borders: Optional[np.ndarray] = None) -> Optional[np.ndarray]:
        """The line ahead of the car with a point for each cm, or None if it is unknown.

        Behind its last point the line goes on with about the same bend and between the
        borders, because the camera often sees only the beginning of a turn. The part
        that is far behind the car is forgotten here. borders can be given if borders_from was
        already called, because it is slow.
        """
        line = _evenly_spaced(self._line)
        if len(line) < config.MAP_LINE_POINTS_MIN:
            return None
        from_car = car.to_car(line)
        nearest = int(np.argmin(np.linalg.norm(from_car, axis=1)))
        if nearest > config.MAP_LINE_BEHIND:
            self._line = line[nearest - config.MAP_LINE_BEHIND:]
        if borders is None:
            borders = self.borders_from(car)
        return np.vstack([from_car[max(0, nearest - 2):], _continuation(from_car, borders)])


def _seen_from(car: CarState, borders: deque) -> np.ndarray:
    if not borders:
        return np.empty((0, 2))
    return car.to_car(np.vstack([points for moment, points in borders]))


def _gap(point: np.ndarray, borders: np.ndarray) -> float:
    """The distance from a point to the nearest border."""
    return float(np.linalg.norm(borders - point, axis=1).min())


def _nearest(line: np.ndarray, point: np.ndarray) -> list:
    """The point of the line that is nearest to a point, or nothing without a line."""
    if not len(line):
        return []
    return [line[np.argmin(np.linalg.norm(line - point, axis=1))]]


def _crosses(start: np.ndarray, end: np.ndarray, borders: np.ndarray) -> bool:
    """True if a border point lies on the way between two points."""
    way = end - start
    shares = np.clip((borders - start) @ way / max(way @ way, 1e-9), 0.0, 1.0)
    gaps = np.linalg.norm(start + shares[:, np.newaxis] * way - borders, axis=1)
    return bool(gaps.min() < config.MAP_CROSSING_DISTANCE)


def _replace_part(line: np.ndarray, seen: np.ndarray) -> np.ndarray:
    """The remembered line, with the new points in place of the part they cover."""
    first = int(np.argmin(np.linalg.norm(line - seen[0], axis=1)))
    to_end = np.linalg.norm(line - seen[-1], axis=1)
    last = int(np.argmin(to_end))
    # The rest is kept only if the new points really end on the old line.
    joins = last >= first and to_end[last] < config.MAP_JOIN_DISTANCE
    rest = line[last + 1:] if joins else np.empty((0, 2))
    if len(rest) and len(seen) > 1 and _turns_away(seen, rest):
        rest = np.empty((0, 2))
    return np.vstack([line[:first], seen, rest])


def _turns_away(seen: np.ndarray, rest: np.ndarray) -> bool:
    """True if the old rest does not go on like the new points.

    A false dash can have bent the old line, and then a true one shows it.
    """
    # One short dash can be drawn at an odd angle, so more points are used if there are any.
    count = config.MAP_REST_POINTS
    ahead = seen[-1] - seen[-count:][0]
    onward = rest[:count][-1] - seen[-1]
    angle = math.atan2(ahead[0] * onward[1] - ahead[1] * onward[0], ahead @ onward)
    return abs(angle) > math.radians(config.MAP_REST_ANGLE)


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


def _continuation(line: np.ndarray, borders: np.ndarray) -> np.ndarray:
    """An arc that continues an evenly spaced line and stays between the borders."""
    steps = np.diff(line, axis=0)
    headings = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
    count = min(config.MAP_BEND_LENGTH, len(headings) - 1)
    limit = 1 / config.MAP_BEND_RADIUS_MIN
    line_bend = np.clip((headings[-1] - headings[-1 - count]) / count, -limit, limit)
    line_heading = headings[-3:].mean()
    if not len(borders):
        return _arcs(line[-1], np.array([line_heading]), np.array([line_bend]))[0]

    bends, turns = np.meshgrid(
        np.append(np.linspace(-limit, limit, config.MAP_ARC_BENDS), line_bend),
        np.linspace(-config.MAP_ARC_TURN, config.MAP_ARC_TURN, config.MAP_ARC_TURNS))
    bends, turns = bends.ravel(), turns.ravel()
    arcs = _arcs(line[-1], line_heading + turns, bends)
    distances = _distance_to_borders(arcs, borders, line[-1])
    # Behind a border there is a lot of free space, but it is not our lane.
    has_crossed = np.logical_or.accumulate(distances < config.MAP_CROSSING_DISTANCE, axis=1)
    too_close = np.maximum(0.0, config.MAP_ARC_CLEARANCE - np.where(has_crossed, 0.0, distances))
    cost = ((too_close ** 2).mean(axis=1)
            + config.MAP_ARC_BEND_WEIGHT * (bends - line_bend) ** 2
            + config.MAP_ARC_TURN_WEIGHT * turns ** 2)
    return arcs[np.argmin(cost)]


def _arcs(start: np.ndarray, headings: np.ndarray, bends: np.ndarray) -> np.ndarray:
    """One arc for each heading and bend, with a point for each cm."""
    ahead = (headings[:, np.newaxis]
             + bends[:, np.newaxis] * np.arange(1, config.MAP_CONTINUATION + 1))
    return start + np.cumsum(np.stack([np.cos(ahead), np.sin(ahead)], axis=2), axis=1)


def _distance_to_borders(points: np.ndarray, borders: np.ndarray, middle: np.ndarray):
    """The distance of each point to the nearest border, looked up in a small picture."""
    half, scale = config.MAP_ARC_VIEW, config.MAP_ARC_PIXELS_PER_CM
    size = 2 * half * scale
    picture = np.full((size, size), 255, np.uint8)
    pixels = np.round((borders - middle + half) * scale).astype(int)
    pixels = pixels[((pixels >= 0) & (pixels < size)).all(axis=1)]
    picture[pixels[:, 1], pixels[:, 0]] = 0
    if not len(pixels):
        return np.full(points.shape[:2], np.inf)
    distances = cv2.distanceTransform(picture, cv2.DIST_L2, 5) / scale
    places = np.round((points - middle + half) * scale).astype(int)
    return distances[places[..., 1], places[..., 0]]
