"""Simulated car, camera and board. It replaces the real car for the program."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import replace

import cv2
import numpy as np

import config
from camera_model import CameraModel
from car_model import CarState, move_car
from commands import STOP, Command
from frames import Frame
from track import Track

NOISE_MARGIN = 64  # how far the noise picture can move between frames


class SimulatedCamera:
    """Draws what the camera on the car sees.

    The board is flat and the camera is fixed to the car, so every pixel always
    shows the same ground point relative to the car. These points are calculated
    once. For each frame they are moved to the position of the car.
    """

    def __init__(self, track: Track, camera_model: CameraModel = CameraModel()):
        self._board = track.draw()
        self._random = np.random.default_rng(config.NOISE_SEED)
        # Drawing random numbers for each frame is slow. One larger noise
        # picture is made here, and each frame uses a random part of it.
        size = (config.FRAME_HEIGHT + NOISE_MARGIN, config.FRAME_WIDTH + NOISE_MARGIN)
        gray_noise = self._random.normal(0.0, config.IMAGE_NOISE, size).round().astype(np.int16)
        self._noise = cv2.merge([gray_noise] * 3)

        ground_forward, ground_right, is_wall = camera_model.ground_seen_by_pixels(
            config.FRAME_WIDTH * config.CAMERA_SUPERSAMPLING,
            config.FRAME_HEIGHT * config.CAMERA_SUPERSAMPLING,
            config.VIEW_DISTANCE,
        )
        # Rows that show only wall never change, so they are left out.
        first_ground_row = int(np.argmin(is_wall.all(axis=1)))
        first_ground_row -= first_ground_row % config.CAMERA_SUPERSAMPLING
        self._ground_forward = ground_forward[first_ground_row:].astype(np.float32)
        self._ground_right = ground_right[first_ground_row:].astype(np.float32)
        self._is_wall = is_wall[first_ground_row:]
        self._wall_rows = first_ground_row // config.CAMERA_SUPERSAMPLING

    def render(self, state: CarState) -> np.ndarray:
        # The center of pixel 0 is half a pixel away from the edge of the board.
        scale = config.BOARD_PIXELS_PER_CM
        cosine, sine = math.cos(state.heading) * scale, math.sin(state.heading) * scale
        board_x = cv2.addWeighted(self._ground_forward, cosine, self._ground_right, -sine,
                                  state.position_x * scale - 0.5)
        board_y = cv2.addWeighted(self._ground_forward, sine, self._ground_right, cosine,
                                  state.position_y * scale - 0.5)
        large_ground = cv2.remap(self._board, board_x, board_y, cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=config.FLOOR_COLOR)
        large_ground[self._is_wall] = config.WALL_COLOR

        image = np.full((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), config.WALL_COLOR, np.uint8)
        ground_size = (config.FRAME_WIDTH, config.FRAME_HEIGHT - self._wall_rows)
        image[self._wall_rows:] = cv2.resize(large_ground, ground_size,
                                             interpolation=cv2.INTER_AREA)
        return self._add_noise(image)

    def _add_noise(self, image: np.ndarray) -> np.ndarray:
        top, left = self._random.integers(0, NOISE_MARGIN, 2)
        noise = self._noise[top:top + config.FRAME_HEIGHT, left:left + config.FRAME_WIDTH]
        return cv2.add(image, noise, dtype=cv2.CV_8U)


class Simulator:
    """A car on a board: a source of frames and a receiver of commands."""

    def __init__(self, track: Track, start_distance: float = 0.0, clock=time.perf_counter):
        self.track = track
        self.left_lane_count = 0
        self.lap_count = 0  # only laps in which the car stayed in the lane
        self._lap_progress = 0.0
        self._lap_is_clean = True
        self._track_distance = start_distance
        start_x, start_y = track.points_at([start_distance])[0]
        self._state = CarState(start_x, start_y, track.heading_at(start_distance))
        self._camera = SimulatedCamera(track)
        self._clock = clock
        self._time = clock()
        self._next_frame_time = self._time
        self._frame_count = 0
        self._was_in_lane = True
        self._command = STOP
        self._sent_commands = deque()
        self._frames_on_the_way = deque()
        self._lock = threading.Lock()

    @property
    def state(self) -> CarState:
        return self._state

    def send(self, command: Command) -> None:
        """Accept a command. The car reacts to it after the command delay."""
        with self._lock:
            self._sent_commands.append((self._clock() + config.COMMAND_DELAY, command))

    def stop(self) -> None:
        self.send(STOP)

    def read(self) -> Frame:
        """Wait for the next frame to arrive over the simulated video link."""
        while True:
            now = self._clock()
            if self._frames_on_the_way:
                oldest = self._frames_on_the_way[0]
                if now >= oldest.captured_at + config.VIDEO_DELAY:
                    self._frames_on_the_way.popleft()
                    return replace(oldest, received_at=now)
            if now >= self._next_frame_time:
                self._take_frame(now)
            else:
                time.sleep(min(config.SIMULATION_STEP, self._next_frame_time - now))

    def _take_frame(self, now: float) -> None:
        self.advance_to(now)
        # A late frame moves the schedule, so that frames never pile up.
        interval = 1 / config.FRAME_RATE
        self._next_frame_time = max(self._next_frame_time + interval, now)
        self._frame_count += 1
        image = self.take_picture()
        # The time of arrival is filled in when the frame arrives.
        self._frames_on_the_way.append(Frame(self._frame_count, image, now, now))

    def take_picture(self) -> np.ndarray:
        """What the camera sees at the current position of the car."""
        return self._camera.render(self._state)

    def advance_to(self, end_time: float) -> None:
        """Drive the car up to the given time in small steps."""
        while self._time < end_time:
            step = min(config.SIMULATION_STEP, end_time - self._time)
            self._apply_due_commands()
            self._state = move_car(self._state, self._command, step)
            self._time += step
            in_lane = self.track.contains(self._state.wheel_points())
            if self._was_in_lane and not in_lane:
                self.left_lane_count += 1
            self._was_in_lane = in_lane
            self._count_laps(in_lane)

    def _count_laps(self, in_lane: bool) -> None:
        """A lap ends where it began. Driving backward takes progress away."""
        position = (self._state.position_x, self._state.position_y)
        distance = self.track.distance_of(position)
        half_lap = self.track.lap_length / 2
        step = (distance - self._track_distance + half_lap) % self.track.lap_length - half_lap
        self._track_distance = distance
        self._lap_progress += step
        self._lap_is_clean = self._lap_is_clean and in_lane
        if self._lap_progress >= self.track.lap_length:
            self.lap_count += self._lap_is_clean
            self._lap_progress -= self.track.lap_length
            self._lap_is_clean = True

    def _apply_due_commands(self) -> None:
        with self._lock:
            while self._sent_commands and self._sent_commands[0][0] <= self._time:
                self._command = self._sent_commands.popleft()[1]


def draw_car_on_board(board: np.ndarray, state: CarState) -> np.ndarray:
    """Copy of the board picture with the outline of the car."""
    rear = (config.WHEELBASE - config.CAR_LENGTH) / 2
    front = rear + config.CAR_LENGTH
    half_width = config.CAR_BODY_WIDTH / 2
    corners = state.to_board([
        (rear, -half_width), (front, -half_width), (front, half_width), (rear, half_width),
    ])
    picture = board.copy()
    pixels = np.round(corners * config.BOARD_PIXELS_PER_CM).astype(np.int32)
    cv2.fillPoly(picture, [pixels], (0, 200, 255))
    cv2.line(picture, tuple(pixels[1].tolist()), tuple(pixels[2].tolist()), (0, 0, 255), 8)
    return picture
