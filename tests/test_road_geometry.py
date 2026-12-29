"""STD category 2: sizes of the boards, the lane and the car, and leaving the lane."""

import math

import cv2
import numpy as np
import pytest

import config
from car_model import CarState
from commands import Command
from std_tools import BOARDS, FakeTimeSimulator
from track import load_track

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module", params=BOARDS)
def track(request):
    return load_track(request.param)


def distance_to(border, points):
    line = border.astype(np.float32)
    return np.array([abs(cv2.pointPolygonTest(line, (float(across), float(down)), True))
                     for across, down in points])


def placed(track, distance, to_right=0.0):
    """The car on the dashed line, moved sideways."""
    heading = track.heading_at(distance)
    position_x, position_y = track.points_at([distance])[0]
    return CarState(position_x - to_right * math.sin(heading),
                    position_y + to_right * math.cos(heading), heading)


def headings_along(track):
    distances = np.arange(0.0, track.lap_length, 1.0)
    return distances, np.array([track.heading_at(distance) for distance in distances])


@pytest.mark.parametrize("board, size", [
    ("1", (100, 70)), ("2", (100, 70)), ("4", (100, 70)), ("5", (100, 70)),
    ("printed", (100, 70)), ("white", (160, 60))])
def test_board_size_and_lap_length(board, size):
    """TC-GEO-001: Boards have the written size, and a lap is about 2.7 to 3.3 m."""
    track = load_track(board)
    assert (track.length, track.width) == size
    assert 260 < track.lap_length < 330


def test_lines_are_valid_and_clockwise(track):
    """TC-GEO-002: All three lines are finite, on the board and ordered clockwise."""
    for line in (track.center, track.inner_border, track.outer_border):
        assert np.isfinite(line).all()
        assert line.min() >= 0
        assert (line.max(axis=0) <= (track.length, track.width)).all()
        # With y down, a clockwise line has a positive oriented area.
        across, down = line.T
        assert np.sum(across * np.roll(down, -1) - np.roll(across, -1) * down) > 0


def test_lane_width(track):
    """TC-GEO-003: The lane is 10 to 23 cm wide everywhere, between the line middles."""
    points = track.points_at(np.arange(0.0, track.lap_length, 1.0))
    widths = distance_to(track.inner_border, points) + distance_to(track.outer_border, points)
    assert widths.min() >= 10.0
    assert widths.max() <= 23.0


def test_car_fits_in_the_lane(track):
    """TC-GEO-004: On the dashed line, each side has at least 2 cm between wheel and border."""
    points = track.points_at(np.arange(0.0, track.lap_length, 1.0))
    half_car = max(config.FRONT_TRACK_WIDTH, config.REAR_TRACK_WIDTH, config.CAR_BODY_WIDTH) / 2
    for border in (track.inner_border, track.outer_border):
        assert distance_to(border, points).min() - half_car >= 2.0


def test_curvature_is_bounded(track):
    """TC-GEO-005: The dashed line closes after 360 degrees and never bends below 7 cm."""
    _distances, headings = headings_along(track)
    steps = np.diff(np.append(headings, headings[0]))
    steps = (steps + math.pi) % (2 * math.pi) - math.pi
    assert steps.sum() == pytest.approx(2 * math.pi, abs=1e-6)
    window = 12  # cm, so that the wiggles of the drawing do not count
    change = np.convolve(np.concatenate([steps, steps[:window - 1]]), np.ones(window), "valid")
    assert window / np.abs(change).max() >= 7.0


def test_inside_and_outside_are_told_apart(track):
    """TC-GEO-006: The dashed line is in the lane. Points 1 cm beyond a border are not."""
    for point in track.points_at(np.arange(0.0, track.lap_length, 2.0)):
        assert track.contains([point])
    # The lines are clockwise, so beyond the outer one is to the left, and beyond the
    # inner one to the right.
    for border, side in ((track.outer_border, -1), (track.inner_border, 1)):
        along = np.roll(border, -4, axis=0) - np.roll(border, 4, axis=0)
        along /= np.linalg.norm(along, axis=1)[:, np.newaxis]
        beyond = border + side * np.column_stack([-along[:, 1], along[:, 0]])
        assert not any(track.contains([point]) for point in beyond[::8])


@pytest.mark.parametrize("side", [-1, 1])
def test_departure_is_found_at_the_border(side):
    """TC-GEO-007: The lane counts as left when a wheel edge passes the middle of the line."""
    track, distance = load_track("4"), 35.0  # on the top straight
    offsets = np.arange(0.0, 9.0, 0.02)
    first_outside = next(offset for offset in offsets if not track.contains(
        placed(track, distance, side * offset).wheel_points()))
    wheels = placed(track, distance, side * first_outside).wheel_points()
    border = track.outer_border if side < 0 else track.inner_border
    assert distance_to(border, wheels).min() <= 0.03


def test_every_departure_is_counted_once():
    """TC-GEO-008: Two trips over the border are two departures, whatever their length."""
    simulator = FakeTimeSimulator(load_track("4"), 35.0)
    inside, outside = simulator.state, placed(simulator.track, 35.0, 9.0)
    for state in (inside, outside, outside, inside, outside):
        simulator._state = state
        simulator.run_to(simulator.manual_time.now + 0.1)
    assert simulator.left_lane_count == 2


def test_car_that_drives_off_the_board_gets_no_lap(track):
    """TC-GEO-009: Straight ahead off the board is one departure, and never a lap."""
    simulator = FakeTimeSimulator(track)
    simulator.send(Command(50, 60))
    simulator.run_to(5.0)
    assert simulator.state.position_x > track.length  # there is no wall that stops it
    assert not track.contains(simulator.state.wheel_points())
    assert simulator.left_lane_count >= 1
    assert simulator.lap_count == 0


def test_spawn_is_on_the_line_and_aligned(track):
    """TC-GEO-010: The car starts on the dashed line, along it and with all wheels inside."""
    for start in (0.0, 0.25 * track.lap_length, 0.5 * track.lap_length, track.lap_length + 10):
        state = FakeTimeSimulator(track, start).state
        on_lap = start % track.lap_length
        ahead = track.points_at([on_lap + 0.5])[0] - track.points_at([on_lap - 0.5])[0]
        assert (state.position_x, state.position_y) == pytest.approx(
            tuple(track.points_at([on_lap])[0]))
        assert state.heading == pytest.approx(math.atan2(ahead[1], ahead[0]))
        assert track.contains(state.wheel_points())
