"""The boards, in centimeters.

The geometry files in tracks/ were traced from the board pictures in
Race Ex4.docx. Board 5 and the printed one were traced from photos of the
real boards. The x axis runs along the long side and the y axis points down,
as in an image. All curves are closed and ordered clockwise.
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

import config

TRACKS_FOLDER = Path(__file__).parent / "tracks"
SUBPIXEL_BITS = 4  # OpenCV draws with fractions of a pixel in this precision


class Track:
    """The dashed line and the two border lines of one board."""

    def __init__(self, geometry: dict):
        self.name = geometry["name"]
        self.board_color = geometry["board_color"]
        # Most boards have the size of the document. The long white one has its own.
        self.length, self.width = geometry.get("size", (config.BOARD_LENGTH, config.BOARD_WIDTH))
        self.center = np.array(geometry["center"])
        self.inner_border = np.array(geometry["inner"])
        self.outer_border = np.array(geometry["outer"])
        self.dashes = geometry["dashes"]  # start and end, as distance along center
        self.start_line = geometry["start_line"]  # its two ends, or None
        self.marks = [np.array(mark) for mark in geometry.get("marks", [])]  # pen strokes
        closed_center = np.vstack([self.center, self.center[:1]])
        segment_lengths = np.linalg.norm(np.diff(closed_center, axis=0), axis=1)
        self._closed_center = closed_center
        self._distances = np.concatenate([[0.0], np.cumsum(segment_lengths)])

    @property
    def lap_length(self) -> float:
        """Length of the dashed line around the board, in cm."""
        return float(self._distances[-1])

    def points_at(self, distances) -> np.ndarray:
        """Points on the dashed line at the given distances from its start."""
        wrapped = np.mod(distances, self.lap_length)
        return np.column_stack([
            np.interp(wrapped, self._distances, self._closed_center[:, 0]),
            np.interp(wrapped, self._distances, self._closed_center[:, 1]),
        ])

    def heading_at(self, distance: float) -> float:
        """Clockwise driving direction in radians. Zero points along x."""
        behind, ahead = self.points_at([distance - 0.5, distance + 0.5])
        return float(np.arctan2(ahead[1] - behind[1], ahead[0] - behind[0]))

    def distance_of(self, position) -> float:
        """Distance along the dashed line of its point nearest to position."""
        offsets = np.linalg.norm(self.center - position, axis=1)
        return float(self._distances[np.argmin(offsets)])

    def contains(self, points) -> bool:
        """True if every point is in the lane, up to the middle of the lines."""
        outer = self.outer_border.astype(np.float32)
        inner = self.inner_border.astype(np.float32)
        return all(
            cv2.pointPolygonTest(outer, (float(across), float(down)), False) >= 0
            and cv2.pointPolygonTest(inner, (float(across), float(down)), False) <= 0
            for across, down in points
        )

    def draw(self) -> np.ndarray:
        """Picture of the board from above."""
        size = (
            int(self.width * config.BOARD_PIXELS_PER_CM),
            int(self.length * config.BOARD_PIXELS_PER_CM),
            3,
        )
        board = np.full(size, config.BOARD_COLORS[self.board_color], np.uint8)
        _draw_line(board, self.inner_border, closed=True)
        _draw_line(board, self.outer_border, closed=True)
        for start, end in self.dashes:
            # Round line ends add half a line width on each side of the dash.
            margin = config.LINE_WIDTH / 2
            distances = np.linspace(start + margin, end - margin, 20)
            _draw_line(board, self.points_at(distances), closed=False)
        for mark in self.marks:
            _draw_line(board, mark, closed=False)
        if self.start_line is not None:
            _draw_start_line(board, *np.array(self.start_line))
        return board


def _draw_line(board: np.ndarray, points: np.ndarray, closed: bool) -> None:
    """Draw a line of LINE_WIDTH through points in cm."""
    # The center of pixel 0 is half a pixel away from the edge of the board.
    pixels = (points * config.BOARD_PIXELS_PER_CM - 0.5) * 2 ** SUBPIXEL_BITS
    thickness = round(config.LINE_WIDTH * config.BOARD_PIXELS_PER_CM)
    cv2.polylines(board, [np.round(pixels).astype(np.int32)], closed, config.LINE_COLOR,
                  thickness, cv2.LINE_AA, SUBPIXEL_BITS)


def _draw_start_line(board: np.ndarray, start: np.ndarray, end: np.ndarray) -> None:
    """A strip of squares drawn with a thin pen, every second one hatched."""
    length = np.linalg.norm(end - start)
    along = (end - start) / length
    across = np.array([-along[1], along[0]]) * config.START_LINE_WIDTH / 2
    for index in range(int(length / config.START_LINE_WIDTH)):
        near = start + along * index * config.START_LINE_WIDTH
        far = near + along * config.START_LINE_WIDTH
        corners = np.array([near - across, far - across, far + across, near + across])
        pixels = np.round(corners * config.BOARD_PIXELS_PER_CM).astype(np.int32)
        cv2.polylines(board, [pixels], True, config.START_LINE_COLOR, 2, cv2.LINE_AA)
        if index % 2:
            for first, second in ((0, 2), (1, 3)):
                cv2.line(board, tuple(pixels[first].tolist()), tuple(pixels[second].tolist()),
                         config.START_LINE_COLOR, 2, cv2.LINE_AA)


def available_tracks() -> list[str]:
    return sorted(path.stem.replace("board_", "") for path in TRACKS_FOLDER.glob("board_*.json"))


def load_track(name: str) -> Track:
    path = TRACKS_FOLDER / f"board_{name}.json"
    return Track(json.loads(path.read_text(encoding="utf-8")))
