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
ROOM_MARGIN = 90.0  # degrees that the room picture goes on at both ends


def draw_room() -> np.ndarray:
    """The walls all around the board, unrolled to a picture. A column is a direction.

    It shows random boxes, as furniture and pictures. The program measures how the car
    turns by them, and a plain wall would show nothing.
    """
    random = np.random.default_rng(config.NOISE_SEED)
    scale = config.ROOM_PICTURE_PIXELS_PER_DEGREE
    height, width = round(90 * scale), round((360 + 2 * ROOM_MARGIN) * scale)
    room = np.full((height, width, 3), config.WALL_COLOR, np.uint8)
    for _box in range(config.ROOM_BOX_COUNT):
        left, bottom = random.uniform(0, 360), random.uniform(0, 40)
        box_width, box_height = random.uniform(2, 20, 2)
        color = np.clip(random.normal(config.WALL_COLOR, config.ROOM_CONTRAST), 0, 255).tolist()
        # Row 0 is the horizon. The directions in the margins are shown twice.
        for start in (left - 360 + ROOM_MARGIN, left + ROOM_MARGIN, left + 360 + ROOM_MARGIN):
            corners = np.array([(start, bottom), (start + box_width, bottom + box_height)])
            first, second = np.round(corners * scale).astype(int).tolist()
            cv2.rectangle(room, first, second, color, -1)
    return room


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

        self._room = draw_room()
        self._room_center = (track.length / 2, track.width / 2)
        # The room is drawn in the size of the frame, and only down to the last wall pixel.
        self._room_rows = math.ceil((np.flatnonzero(is_wall.any(axis=1))[-1] + 1)
                                    / config.CAMERA_SUPERSAMPLING)
        sideways, up = camera_model.directions_of_pixels(config.FRAME_WIDTH, config.FRAME_HEIGHT)
        scale = config.ROOM_PICTURE_PIXELS_PER_DEGREE
        sideways, up = sideways[:self._room_rows], np.maximum(up[:self._room_rows], 0.0)
        self._room_columns = ((sideways + ROOM_MARGIN) * scale).astype(np.float32)
        self._room_picture_rows = (up * scale).astype(np.float32)
        # How much the direction of a wall point changes for each cm beside the middle.
        change = math.degrees(1 / config.ROOM_DISTANCE) * scale
        self._room_change_right = (-np.cos(np.radians(sideways)) * change).astype(np.float32)
        self._room_change_forward = (np.sin(np.radians(sideways)) * change).astype(np.float32)

    def render(self, state: CarState) -> np.ndarray:
        """The picture for one position of the car: the board, the floor and the walls."""
        # The center of pixel 0 is half a pixel away from the edge of the board.
        scale = config.BOARD_PIXELS_PER_CM
        cosine, sine = math.cos(state.heading) * scale, math.sin(state.heading) * scale
        board_x = cv2.addWeighted(self._ground_forward, cosine, self._ground_right, -sine,
                                  state.position_x * scale - 0.5)
        board_y = cv2.addWeighted(self._ground_forward, sine, self._ground_right, cosine,
                                  state.position_y * scale - 0.5)
        large_ground = cv2.remap(self._board, board_x, board_y, cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=config.FLOOR_COLOR)
        room = self._look_at_room(state)
        # The rows that show both ground and wall have the larger size of the ground.
        size = config.CAMERA_SUPERSAMPLING
        large_room = room[self._wall_rows:].repeat(size, axis=0).repeat(size, axis=1)
        mixed_rows = slice(0, len(large_room))
        is_wall = self._is_wall[mixed_rows]
        large_ground[mixed_rows][is_wall] = large_room[is_wall]

        image = np.empty((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), np.uint8)
        image[:self._wall_rows] = room[:self._wall_rows]
        ground_size = (config.FRAME_WIDTH, config.FRAME_HEIGHT - self._wall_rows)
        image[self._wall_rows:] = cv2.resize(large_ground, ground_size,
                                             interpolation=cv2.INTER_AREA)
        return self._add_noise(image)

    def _look_at_room(self, state: CarState) -> np.ndarray:
        """The upper part of the picture. The walls are a circle around the board."""
        # Beside the middle of the room, the camera sees a wall point in another direction.
        middle_forward, middle_right = state.to_car([self._room_center])[0]
        columns = cv2.addWeighted(self._room_change_forward, middle_forward,
                                  self._room_change_right, middle_right,
                                  math.degrees(state.heading) % 360
                                  * config.ROOM_PICTURE_PIXELS_PER_DEGREE)
        return cv2.remap(self._room, cv2.add(columns, self._room_columns),
                         self._room_picture_rows, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_REPLICATE)

    def _add_noise(self, image: np.ndarray) -> np.ndarray:
        """Add a random part of the noise picture, see __init__."""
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
        self._is_stopped = False  # after stop() the drive is over
        self._frames_on_the_way = deque()
        self._lock = threading.Lock()

    @property
    def state(self) -> CarState:
        return self._state

    def send(self, command: Command) -> None:
        """Accept a command. The car reacts to it after the command delay."""
        if not isinstance(command, Command):
            raise TypeError(f"expected a Command, got {command!r}")
        with self._lock:
            if not self._is_stopped:
                self._sent_commands.append((self._clock() + config.COMMAND_DELAY, command))

    def stop(self) -> None:
        """End the drive. Commands that are sent after this are ignored."""
        with self._lock:
            # In one step, so that no command of another thread can follow the stop.
            self._sent_commands.append((self._clock() + config.COMMAND_DELAY, STOP))
            self._is_stopped = True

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
        """Take a picture and send it on its way. read() hands it out after VIDEO_DELAY."""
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
        """Use the commands that have reached the car. The newest of them stays in force."""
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
