import math

import numpy as np
import pytest

import config
from camera_model import CameraModel
from camera_motion import CameraMotion, MeasuredMotion, RoomView, driven_distance
from car_model import CarState, move_car, real_speed
from commands import Command
from controller import Controller
from detection import LineDetector
from simulator import SimulatedCamera
from track import load_track

FRAME_TIME = 1 / config.FRAME_RATE
SPEED = 20
NO_LINES = np.empty((0, 2))
ROOM_SIZE = (config.DETECTION_WIDTH, config.DETECTION_HEIGHT)


@pytest.fixture(scope="module")
def track():
    return load_track("1")


@pytest.fixture(scope="module")
def detector():
    return LineDetector()


def start_state(track, steering):
    """At distance 10 of board 1, already at the speed that belongs to the steering."""
    position_x, position_y = track.points_at([10])[0]
    speed = real_speed(SPEED) * {0: config.FULL_TURN_SPEED_LEFT,
                                 100: config.FULL_TURN_SPEED_RIGHT}.get(steering, 1.0)
    return CarState(position_x, position_y, track.heading_at(10), speed)


@pytest.fixture(scope="module")
def drives(track, detector):
    """Frames of a short drive for each steering, drawn once: (state, detection)."""
    cache = {}

    def get(steering, pictures_before=0):
        """pictures_before changes which noise the frames get."""
        key = steering, pictures_before
        if key not in cache:
            camera = SimulatedCamera(track)
            for _picture in range(pictures_before):
                camera.render(start_state(track, steering))
            state, frames = start_state(track, steering), []
            for _frame in range(16):
                frames.append((state, detector.detect(camera.render(state))))
                for _step in range(3):
                    state = move_car(state, Command(steering, SPEED), FRAME_TIME / 3)
            cache[key] = frames
        return cache[key]

    return get


def measure(frames, expected_factor=1.0):
    motion = CameraMotion()
    return [motion.add(detection.room, detection.motion_points, number * FRAME_TIME,
                       expected_factor * state.speed)
            for number, (state, detection) in enumerate(frames)]


# --- the whole measurement ------------------------------------------------------

@pytest.mark.parametrize("steering", [0, 25, 50, 75, 100])
def test_measured_turn_is_the_turn_of_the_car(drives, steering):
    frames = drives(steering)
    results = measure(frames)
    assert results[0] is None
    assert all(result is not None for result in results[1:])
    for number, result in enumerate(results[1:], start=1):
        true_turn = frames[number][0].heading - frames[number - 1][0].heading
        assert math.degrees(result.turn - true_turn) == pytest.approx(0.0, abs=0.35)
        assert result.start_time == pytest.approx((number - 1) * FRAME_TIME)
        assert result.end_time == pytest.approx(number * FRAME_TIME)


def test_turn_is_measured_with_other_picture_noise(drives):
    """The same full right turn, with the noise of the 65th picture of the camera and on."""
    results = measure(drives(100, pictures_before=64))
    assert [number for number, result in enumerate(results) if result is None] == [0]


@pytest.mark.parametrize("expected_factor", [0.8, 1.0, 1.2])
def test_measured_speed_in_a_full_right_turn(drives, expected_factor):
    frames = drives(100)
    results = [result for result in measure(frames, expected_factor)
               if result is not None and result.speed is not None]
    assert len(results) >= 5
    for result in results:
        assert result.speed == pytest.approx(frames[0][0].speed, abs=3.0)
        assert result.speed_time < result.end_time
        duration = 2 * (result.end_time - result.speed_time)
        assert config.MOTION_TIME_MIN - 1e-9 <= duration <= config.MOTION_TIME_MAX


# --- no measurement -------------------------------------------------------------

def test_first_frame_gives_no_measurement(drives):
    detection = drives(100)[0][1]
    assert CameraMotion().add(detection.room, detection.motion_points, 0.0, 30.0) is None


def test_missing_room_gives_no_measurement(drives):
    detection = drives(100)[0][1]
    motion = CameraMotion()
    assert motion.add(None, NO_LINES, 0.0, 30.0) is None
    assert motion.add(detection.room, detection.motion_points, FRAME_TIME, 30.0) is None
    assert motion.add(None, NO_LINES, 2 * FRAME_TIME, 30.0) is None


@pytest.mark.parametrize("color", [0, 128, 255])
def test_blank_pictures_give_no_measurement(detector, color):
    blank = detector.detect(np.full((360, 640, 3), color, np.uint8))
    motion = CameraMotion()
    for number in range(3):
        assert motion.add(blank.room, blank.motion_points, number * FRAME_TIME, 30.0) is None


@pytest.mark.parametrize("second_time", [1.0, 0.9])
def test_repeated_or_earlier_time_gives_no_measurement(drives, second_time):
    detection = drives(100)[0][1]
    motion = CameraMotion()
    motion.add(detection.room, detection.motion_points, 1.0, 30.0)
    assert motion.add(detection.room, detection.motion_points, second_time, 30.0) is None


def test_time_gap_gives_no_measurement(drives):
    frames = drives(100)
    motion = CameraMotion()
    motion.add(frames[0][1].room, frames[0][1].motion_points, 0.0, 30.0)
    after = frames[1][1]
    assert motion.add(after.room, after.motion_points, 3.0, 30.0) is None


def test_no_speed_from_frames_before_a_lost_picture(drives):
    frames = drives(100)
    motion = CameraMotion()
    for number, (state, detection) in enumerate(frames[:8]):
        motion.add(detection.room, detection.motion_points, number * FRAME_TIME, state.speed)
    motion.add(None, NO_LINES, 8 * FRAME_TIME, 30.0)
    detection = frames[9][1]
    assert motion.add(detection.room, detection.motion_points, 9 * FRAME_TIME, 30.0) is None
    detection = frames[10][1]
    result = motion.add(detection.room, detection.motion_points, 10 * FRAME_TIME, 30.0)
    assert result is not None and result.speed is None


# --- driven_distance ------------------------------------------------------------

def crosswise_lines():
    """Short lines across the road at uneven distances, as (x, y) board points."""
    return np.array([(x, y) for x in (13.0, 17.5, 24.0)
                     for y in np.arange(-6.0, 6.0, 0.25)])


@pytest.mark.parametrize("distance, turn", [(3.0, 0.0), (5.0, 0.3), (5.0, -0.3), (0.0, 0.0)])
def test_driven_distance_of_moved_lines(distance, turn):
    lines = crosswise_lines()
    after = CarState(distance * math.cos(turn / 2), distance * math.sin(turn / 2), turn)
    found = driven_distance(CarState(0, 0, 0).to_car(lines), after.to_car(lines), turn,
                            distance + 0.5)
    assert found == pytest.approx(distance, abs=0.3)


def test_too_few_points_give_no_distance():
    few = crosswise_lines()[:config.MOTION_POINTS_MIN - 1]
    assert driven_distance(few, crosswise_lines(), 0.0, 3.0) is None
    assert driven_distance(crosswise_lines(), few, 0.0, 3.0) is None
    assert driven_distance(NO_LINES, NO_LINES, 0.0, 3.0) is None


def test_lines_along_the_driving_direction_give_no_distance():
    lines = np.array([(x, y) for x in np.arange(5.0, 28.0, 0.25) for y in (-6.0, 6.0)])
    assert driven_distance(lines, lines, 0.0, 3.0) is None


def test_lines_that_do_not_match_give_no_distance():
    lines = crosswise_lines()
    assert driven_distance(lines, lines + (0.0, 12.0), 0.0, 3.0) is None


# --- the inputs from the detector and the controller ----------------------------

def test_detection_has_the_motion_points_and_the_room(drives):
    detection = drives(100)[0][1]
    assert detection.motion_points.shape[1] == 2
    assert len(detection.motion_points) > config.MOTION_POINTS_MIN
    assert detection.motion_points[:, 0].min() >= config.GROUND_VIEW_NEAR
    assert detection.motion_points[:, 0].max() < config.MOTION_VIEW_FAR
    degrees = (config.ROOM_VIEW_TOP - config.ROOM_VIEW_BOTTOM, 2 * config.ROOM_VIEW_SIDE)
    assert detection.room.shape == tuple(round(size * config.ROOM_PIXELS_PER_DEGREE)
                                         for size in degrees)
    assert detection.room.std() > 1.0


def test_room_view_of_a_plain_picture_is_plain_inside_the_frame():
    image = np.full((ROOM_SIZE[1], ROOM_SIZE[0], 3), 90, np.uint8)
    room = RoomView(CameraModel()).look(image)
    assert room.ndim == 2
    # The middle of the room is inside the frame, only the upper corners may not be.
    assert np.all(room[10:, 40:-40] == 90)


@pytest.mark.parametrize("measured", [None, MeasuredMotion(0.0, 0.1, 0.05)])
def test_controller_feeds_the_measurement_into_the_estimate(drives, monkeypatch, measured):
    controller = Controller()
    added, corrected = [], []
    monkeypatch.setattr(controller._camera_motion, "add",
                        lambda *arguments: added.append(arguments) or measured)
    monkeypatch.setattr(controller._motion, "correct", corrected.append)
    detection = drives(100)[0][1]
    controller.decide(detection, 0.0, config.VIDEO_DELAY)
    room, lines, captured_at, expected_speed = added[0]
    assert room is detection.room and lines is detection.motion_points
    assert captured_at == 0.0 and expected_speed == 0.0
    assert corrected == ([] if measured is None else [measured])
