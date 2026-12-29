import math
from dataclasses import replace

import cv2
import numpy as np
import pytest

import config
from camera_model import CameraModel
from commands import STOP, Command, steering_from_degrees, tightest_radius
from car_model import CarState, move_car, real_speed, wheel_angle
from simulator import SimulatedCamera, Simulator, draw_car_on_board, draw_room
from track import load_track

CRUISE = 40.0
CRUISE_SPEED = real_speed(CRUISE)
STRAIGHT_DISTANCE = 35.0  # on the top straight of board 4


@pytest.fixture(scope="module")
def track():
    return load_track("4")


@pytest.fixture(scope="module")
def camera(track):
    return SimulatedCamera(track)


def car_on_straight(track, turned=0.0):
    position_x, position_y = track.points_at([STRAIGHT_DISTANCE])[0]
    return CarState(position_x, position_y, track.heading_at(STRAIGHT_DISTANCE) + turned)


def drive(state, command, seconds, step=config.SIMULATION_STEP):
    for step_number in range(round(seconds / step)):
        state = move_car(state, command, step)
    return state


def line_column(image):
    """Column of the dark pixels in the lower middle of the picture."""
    gray = image[260:, 170:470].mean(axis=2)
    columns = np.nonzero(gray < 80)[1]
    assert len(columns) > 100
    return float(np.median(columns)) + 170


def test_wheel_points_use_the_car_sizes():
    points = CarState(10.0, 20.0, 0.0).wheel_points()
    expected = [(14.0, 18.5), (14.0, 21.5), (10.0, 18.4), (10.0, 21.6)]
    assert points == pytest.approx(np.array(expected))


def test_to_board_rotates_with_the_heading():
    points = CarState(10.0, 20.0, math.pi / 2).to_board([(1.0, 0.0), (0.0, 1.0)])
    assert points == pytest.approx(np.array([(10.0, 21.0), (9.0, 20.0)]))


def test_straight_stays_straight():
    start = CarState(5.0, 7.0, 0.3, CRUISE_SPEED)
    end = drive(start, Command(50, CRUISE), 1.0)
    assert end.heading == pytest.approx(0.3)
    assert end.position_x == pytest.approx(5.0 + CRUISE_SPEED * math.cos(0.3))
    assert end.position_y == pytest.approx(7.0 + CRUISE_SPEED * math.sin(0.3))


@pytest.mark.parametrize("steering, kept, side", [
    (75, config.FULL_TURN_SPEED_RIGHT, 1),
    (25, config.FULL_TURN_SPEED_LEFT, -1),
])
def test_turn_follows_the_turning_radius(steering, kept, side):
    speed = CRUISE_SPEED * kept  # full steering slows the car down
    radius = tightest_radius(side < 0, speed)
    state = CarState(0.0, 0.0, 0.0, speed)
    for step_number in range(100):
        state = move_car(state, Command(steering, CRUISE), config.SIMULATION_STEP)
        # With y down, the center of a right turn is below a car that drives along x.
        from_center = math.hypot(state.position_x, state.position_y - side * radius)
        assert from_center == pytest.approx(radius, abs=0.01)
    assert state.heading == pytest.approx(side * speed * 1.0 / radius)


def test_wheel_angle_is_limited_on_each_side():
    right = math.atan(config.WHEELBASE / tightest_radius(is_left=False))
    left = math.atan(config.WHEELBASE / tightest_radius(is_left=True))
    assert wheel_angle(100) == pytest.approx(right)
    assert wheel_angle(0) == pytest.approx(-left)
    assert wheel_angle(50) == 0
    assert wheel_angle(55) == pytest.approx(math.radians(9))


def test_speed_approaches_the_target_gradually():
    state = move_car(CarState(0, 0, 0), Command(50, 100), config.SPEED_UP_TIME)
    assert state.speed == pytest.approx(95 * (1 - math.exp(-1)))
    braked = move_car(CarState(0, 0, 0, 95), Command(50, 0), config.SLOW_DOWN_TIME)
    assert braked.speed == pytest.approx(95 * math.exp(-1))
    assert drive(state, Command(50, 100), 4.0).speed == pytest.approx(95, abs=0.01)


def test_new_car_does_not_move_without_a_command(track, fake_clock):
    simulator = Simulator(track, clock=fake_clock)
    start = simulator.state
    simulator.advance_to(1.0)
    assert simulator.state == start


def test_command_takes_effect_only_after_the_delay(track, fake_clock):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    start = simulator.state
    simulator.send(Command(50, CRUISE))
    simulator.advance_to(config.COMMAND_DELAY - 0.005)
    assert simulator.state == start
    simulator.advance_to(config.COMMAND_DELAY + 0.1)
    assert simulator.state.position_x > start.position_x


def test_crossing_a_border_is_counted_once(track, fake_clock):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    simulator.send(Command(50, CRUISE))
    simulator.advance_to(0.5)
    assert simulator.left_lane_count == 0
    simulator.advance_to(3.5)  # far past the right end of the top straight
    assert not track.contains(simulator.state.wheel_points())
    assert simulator.left_lane_count == 1


def test_frames_arrive_in_order_after_the_video_delay(track):
    simulator = Simulator(track)
    frames = [simulator.read() for attempt in range(4)]
    assert [frame.number for frame in frames] == [1, 2, 3, 4]
    for frame in frames:
        assert frame.received_at - frame.captured_at >= config.VIDEO_DELAY
        assert frame.image.shape == (360, 640, 3)


def test_frame_shows_the_position_at_its_capture(track, monkeypatch):
    drawn = []  # (car state, picture) of every frame the camera made
    real_render = SimulatedCamera.render

    def recording_render(camera, state):
        drawn.append((state, real_render(camera, state)))
        return drawn[-1][1]

    monkeypatch.setattr(SimulatedCamera, "render", recording_render)
    simulator = Simulator(track, STRAIGHT_DISTANCE)
    simulator.send(Command(50, CRUISE))
    frames = [simulator.read() for attempt in range(8)]
    for frame in frames:
        assert np.array_equal(frame.image, drawn[frame.number - 1][1])
    first_state, last_state = drawn[0][0], drawn[frames[-1].number - 1][0]
    assert first_state.speed == 0.0
    assert last_state.speed > 0.0
    # The car keeps moving while the picture is on its way.
    assert simulator.state.position_x > last_state.position_x


def test_ground_points_match_a_calculation_by_hand():
    """A ray that points down by some angle meets the ground at height / tan."""
    height, width = 720, 1280
    forward, right, is_wall = CameraModel().ground_seen_by_pixels(width, height, 200.0)
    row, column = round(height * 0.9), width // 2
    # The lens: 5 pixels per degree in the middle, and 320 instead of 275 pixels at 55.
    angles = np.linspace(0, 55, 5000)
    pixels = 5 * angles * (1 + (320 / 275 - 1) * (angles / 55) ** 2) * width / 640
    down_angle = np.interp(row - (height - 1) / 2, pixels, angles) - config.CAMERA_PITCH
    expected = config.CAMERA_FORWARD + config.CAMERA_HEIGHT / np.tan(np.radians(down_angle))
    assert forward[row, column] == pytest.approx(expected, rel=0.01)
    assert right[row, column] == pytest.approx(0.0, abs=0.05)
    assert right[row, 0] < 0 < right[row, -1]


def test_horizon_moves_down_when_the_camera_tilts_up():
    first_ground_rows = []
    for pitch in (0.0, 5.0):
        is_wall = CameraModel(pitch=pitch).ground_seen_by_pixels(1280, 720, 200.0)[2]
        first_ground_rows.append(np.argmin(is_wall[:, is_wall.shape[1] // 2]))
    pixels_per_degree = config.CAMERA_PIXELS_PER_DEGREE * 1280 / config.FRAME_WIDTH
    assert first_ground_rows[1] - first_ground_rows[0] == pytest.approx(
        5 * pixels_per_degree, abs=2)


def test_read_waits_for_the_frame_rate(track):
    simulator = Simulator(track)
    captured = [simulator.read().captured_at for attempt in range(5)]
    assert np.diff(captured).min() > 0
    assert captured[-1] - captured[0] >= 3 / config.FRAME_RATE


def test_frame_size_and_type(track, camera):
    image = camera.render(car_on_straight(track))
    assert image.shape == (360, 640, 3)
    assert image.dtype == np.uint8


def test_dashed_line_is_near_the_center(track, camera):
    column = line_column(camera.render(car_on_straight(track)))
    assert column == pytest.approx(320, abs=25)


def test_car_turned_right_sees_the_line_move_left(track, camera):
    straight = line_column(camera.render(car_on_straight(track)))
    turned = line_column(camera.render(car_on_straight(track, turned=0.15)))
    assert turned < straight - 25


def test_same_seed_and_state_give_the_same_picture(track):
    state = car_on_straight(track)
    first_camera, second_camera = SimulatedCamera(track), SimulatedCamera(track)
    for attempt in range(3):
        assert np.array_equal(first_camera.render(state), second_camera.render(state))


def test_car_is_drawn_on_a_copy_of_the_board(track):
    board = track.draw()
    original = board.copy()
    picture = draw_car_on_board(board, car_on_straight(track))
    column, row = np.round(track.points_at([STRAIGHT_DISTANCE])[0]
                           * config.BOARD_PIXELS_PER_CM).astype(int)
    assert tuple(picture[row, column]) == (0, 200, 255)
    assert np.array_equal(board, original)


def test_stop_command_brings_the_car_to_rest(track, fake_clock):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    simulator.send(Command(50, CRUISE))
    simulator.advance_to(0.5)
    fake_clock.now = 0.5
    simulator.send(STOP)
    simulator.advance_to(2.5)
    assert simulator.state.speed == pytest.approx(0.0, abs=0.01)


# --- FR-017: counting laps ----------------------------------------------------

@pytest.fixture
def tight_turns(monkeypatch):
    """Counting laps needs a clean lap, and the simple driver below does not plan ahead."""
    monkeypatch.setattr(config, "TURNING_RADII_LEFT", ((0.0, 8.0),))
    monkeypatch.setattr(config, "TURNING_RADII_RIGHT", ((0.0, 6.0),))


def drive_along(simulator, clock, progress_goal, side=0.0, direction=1):
    """Steer by the true position toward a point of the dashed line, without a camera.

    Stops after the car went progress_goal cm. A direction of -1 drives against
    the track, and side moves the target to the right of the line.
    """
    track = simulator.track
    previous = track.distance_of((simulator.state.position_x, simulator.state.position_y))
    progress = 0.0
    while progress < progress_goal:
        target_distance = previous + direction * 6
        heading = track.heading_at(target_distance)
        target = track.points_at([target_distance])[0] + side * np.array(
            [-math.sin(heading), math.cos(heading)])
        forward, right = simulator.state.to_car([target])[0]
        angle = math.atan(config.WHEELBASE * 2 * right / (forward ** 2 + right ** 2))
        simulator.send(Command(steering_from_degrees(math.degrees(angle)), 30))
        clock.now += 0.05
        simulator.advance_to(clock.now)
        distance = track.distance_of((simulator.state.position_x, simulator.state.position_y))
        half_lap = track.lap_length / 2
        progress += direction * ((distance - previous + half_lap) % track.lap_length - half_lap)
        previous = distance
        assert clock.now < 120, "the car does not make progress"


def test_clean_laps_are_counted(track, fake_clock, tight_turns):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    drive_along(simulator, fake_clock, track.lap_length - 10)
    assert simulator.lap_count == 0
    drive_along(simulator, fake_clock, 20)
    assert simulator.lap_count == 1
    drive_along(simulator, fake_clock, track.lap_length)
    assert simulator.lap_count == 2
    assert simulator.left_lane_count == 0


def test_lap_outside_the_lane_is_not_counted(track, fake_clock, tight_turns):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    drive_along(simulator, fake_clock, 10, side=12.0)
    assert simulator.left_lane_count >= 1
    drive_along(simulator, fake_clock, track.lap_length)
    assert simulator.lap_count == 0
    # The next lap is clean again.
    drive_along(simulator, fake_clock, track.lap_length)
    assert simulator.lap_count == 1


def test_driving_backward_over_the_start_is_not_a_lap(track, fake_clock, tight_turns):
    simulator = Simulator(track, STRAIGHT_DISTANCE, clock=fake_clock)
    # The car cannot reverse, so it is turned around before it starts.
    simulator._state = replace(simulator.state, heading=simulator.state.heading + math.pi)
    drive_along(simulator, fake_clock, track.lap_length + STRAIGHT_DISTANCE, direction=-1)
    assert simulator.lap_count == 0
    assert simulator.left_lane_count == 0


# --- the room behind the board --------------------------------------------------

def room_state(track, heading=0.0, position_x=None, position_y=None):
    return CarState(track.length / 2 if position_x is None else position_x,
                    track.width / 2 if position_y is None else position_y, heading)


def room_shift(before, after):
    """How many pixels the room in the middle of the picture moved to the right."""
    rows, left, right, reach = slice(40, 160), 240, 400, 80
    template = before[rows, left:right]
    found = cv2.matchTemplate(after[rows, left - reach:right + reach], template,
                              cv2.TM_SQDIFF)
    return int(np.argmin(found[0])) - reach


def test_room_picture_is_seamless_around_the_circle():
    room = draw_room()
    scale = config.ROOM_PICTURE_PIXELS_PER_DEGREE
    turn, both_margins = round(360 * scale), room.shape[1] - round(360 * scale)
    assert both_margins > 0
    assert np.array_equal(room[:, :both_margins], room[:, turn:])
    assert room.std() > 10  # it shows something to measure by


@pytest.mark.parametrize("heading", [0.0, 2.0, -1.0])
def test_room_looks_the_same_after_a_full_circle(track, camera, heading):
    first = camera._look_at_room(room_state(track, heading)).astype(int)
    second = camera._look_at_room(room_state(track, heading + 2 * math.pi)).astype(int)
    assert np.abs(first - second).max() <= 2


def test_room_does_not_jump_where_the_circle_closes(track, camera):
    small = math.radians(0.05)
    first = camera._look_at_room(room_state(track, -small)).astype(int)
    second = camera._look_at_room(room_state(track, small)).astype(int)
    assert np.abs(first - second).mean() < 1.0


@pytest.mark.parametrize("degrees", [4.0, -4.0])
def test_room_moves_against_the_turn(track, camera, degrees):
    before = camera.render(room_state(track))
    after = camera.render(room_state(track, math.radians(degrees)))
    expected = -degrees * config.CAMERA_PIXELS_PER_DEGREE
    assert room_shift(before, after) == pytest.approx(expected, abs=4)


def test_room_has_a_slight_parallax(track, camera):
    middle = camera.render(room_state(track))
    # Heading 0 looks along x, so a larger y is farther to the right.
    beside = camera.render(room_state(track, position_y=track.width / 2 + 20))
    degrees = math.degrees(math.atan(20 / config.ROOM_DISTANCE))
    expected = -degrees * config.CAMERA_PIXELS_PER_DEGREE
    assert room_shift(middle, beside) == pytest.approx(expected, abs=4)
    one_cm = camera.render(room_state(track, position_y=track.width / 2 + 1))
    assert abs(room_shift(middle, one_cm)) <= 2


def test_commands_after_a_stop_are_ignored():
    now = [0.0]
    simulator = Simulator(load_track("4"), clock=lambda: now[0])
    simulator.send(Command(50, 20))
    simulator.advance_to(0.5)
    assert simulator.state.speed > 10
    now[0] = 0.5
    simulator.stop()
    simulator.send(Command(50, 20))
    simulator.advance_to(2.0)
    assert simulator.state.speed < 0.1
