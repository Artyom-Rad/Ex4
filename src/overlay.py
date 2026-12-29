"""Draws what the program sees and commands on a camera frame."""

from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

import config
from camera_model import CameraModel
from commands import Command
from detection import Detection

YELLOW = (0, 255, 255)
GREEN = (0, 200, 0)
ORANGE = (0, 140, 255)
BLUE = (255, 80, 0)
RED = (0, 0, 255)
LIMIT_COLOR = (255, 0, 255)
LANE_CENTER_COLOR = (255, 255, 0)
BORDER_COLOR = (0, 0, 160)
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)


class Overlay:
    """Draws ground points on a frame. Sizes fit a frame of FRAME_WIDTH and are scaled."""

    def __init__(self, camera_model: CameraModel = CameraModel()):
        self._camera_model = camera_model

    def draw(self, frame_image: np.ndarray, detection: Detection,
             command: Optional[Command] = None) -> np.ndarray:
        """A copy of the frame with the lines, the dots and the command, if there is one."""
        picture = frame_image.copy()
        self._draw_limit_line(picture)
        self._draw_path(picture, detection.yellow_line, YELLOW)
        self._draw_path(picture, np.array([place.center for place in detection.lane]),
                        LANE_CENTER_COLOR)
        for place in detection.lane:
            for border in (place.left_border, place.right_border):
                if border is not None:
                    self._draw_mark(picture, border)
        if detection.sees_dashed_line:
            self._draw_dot(picture, self._first_visible(picture, detection.yellow_line), GREEN)
            self._draw_dot(picture, detection.orange, ORANGE)
            self._draw_dot(picture, detection.blue, BLUE)
        if detection.red is not None:
            self._draw_dot(picture, detection.red, RED)
        if command is not None:
            self._write(picture, 1, f"Steering {command.steering:.0f}   Speed {command.speed:.0f}")
        if not detection.sees_dashed_line:
            self._write(picture, 2, "Dashed line lost")
        return picture

    def _to_pixels(self, picture: np.ndarray, points: np.ndarray) -> np.ndarray:
        height, width = picture.shape[:2]
        pixels = self._camera_model.pixels_of_ground(points, width, height)
        return np.round(pixels).astype(np.int32)

    def _first_visible(self, picture: np.ndarray, line: np.ndarray) -> np.ndarray:
        """The car is below the picture, so its dot moves up to the first visible point."""
        height, width = picture.shape[:2]
        points = line[0] + (line[1] - line[0]) * np.linspace(0, 1, 50)[:, np.newaxis]
        columns, rows = self._to_pixels(picture, points).T
        is_visible = (columns >= 0) & (columns < width) & (rows < height - _size(picture, 5))
        return points[np.argmax(is_visible)] if is_visible.any() else line[1]

    def _draw_path(self, picture: np.ndarray, points: np.ndarray, color) -> None:
        if len(points):
            cv2.polylines(picture, [self._to_pixels(picture, points)], False, color,
                          _size(picture, 2), cv2.LINE_AA)

    def _draw_limit_line(self, picture: np.ndarray) -> None:
        # Many points, because the lens bends a straight line on the ground.
        sides = np.linspace(-config.GROUND_VIEW_SIDE, config.GROUND_VIEW_SIDE, 30)
        points = np.column_stack([np.full(len(sides), config.LOOK_AHEAD_LIMIT), sides])
        self._draw_path(picture, points, LIMIT_COLOR)

    def _draw_mark(self, picture: np.ndarray, point: np.ndarray) -> None:
        center = tuple(self._to_pixels(picture, point)[0].tolist())
        cv2.circle(picture, center, _size(picture, 3), BORDER_COLOR, cv2.FILLED, cv2.LINE_AA)

    def _draw_dot(self, picture: np.ndarray, point: np.ndarray, color) -> None:
        center = tuple(self._to_pixels(picture, point)[0].tolist())
        cv2.circle(picture, center, _size(picture, 6), BLACK, cv2.FILLED, cv2.LINE_AA)
        cv2.circle(picture, center, _size(picture, 5), color, cv2.FILLED, cv2.LINE_AA)

    def _write(self, picture: np.ndarray, line: int, text: str) -> None:
        font, scale = cv2.FONT_HERSHEY_SIMPLEX, 0.6 * picture.shape[1] / config.FRAME_WIDTH
        thickness = _size(picture, 1)
        text_width = cv2.getTextSize(text, font, scale, thickness)[0][0]
        left, bottom = _size(picture, 10), _size(picture, 26 * line)
        margin = _size(picture, 6)
        cv2.rectangle(picture, (left - margin, bottom - 3 * margin),
                      (left + text_width + margin, bottom + margin), BLACK, cv2.FILLED)
        cv2.putText(picture, text, (left, bottom), font, scale, WHITE, thickness, cv2.LINE_AA)


def _size(picture: np.ndarray, pixels: int) -> int:
    """Scale a size that fits a normal frame to the width of this picture."""
    return max(1, round(pixels * picture.shape[1] / config.FRAME_WIDTH))
