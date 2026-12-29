"""False dashes, leaving the lane, speed jumps and the continuation of the line."""

from dataclasses import replace

import numpy as np
import pytest

import config
import main
from camera_motion import MeasuredMotion
from car_model import CarState, MotionEstimate
from closed_loop import ClosedLoop
from commands import Command
from controller import Controller, DrivingState
from detection import Dash, Detection, LanePoint
from local_map import LocalMap
from pipeline import Pipeline
from test_pipeline import FakeCar, FakeDetection, FakeSource, detect, drive, ignore, run
from track import load_track

START = CarState(0.0, 0.0, 0.0)
FRAME = 1 / config.FRAME_RATE


def point(forward, right):
    return np.array([forward, right], dtype=float)


def border_at(right, start=0.0, end=16.0):
    """Dense points of a straight border, parallel to the car."""
    return [(forward, right) for forward in np.arange(start, end, 0.2)]


LANE_BORDERS = border_at(-6) + border_at(6)


def make_dash(forward, right):
    return Dash(point(forward - 1, right), point(forward + 1, right))


def detection_of(dashes=(), borders=(), lane=(), lane_by_borders=([], None)):
    """A detection of dashes as (forward, right) middles and of border points."""
    dashes = [make_dash(*middle) for middle in dashes]
    line = np.array([end for dash in dashes for end in (dash.near, dash.far)]).reshape(-1, 2)
    ends = (line[0], dashes[0].near, dashes[0].far) if dashes else (None, None, None)
    return Detection(dashes, line, *ends, None, list(lane), None,
                     np.array(borders, float).reshape(-1, 2),
                     walk_between_borders=lambda: lane_by_borders)


def map_of(detection, seen_from=START):
    local_map = LocalMap()
    local_map.add(detection, seen_from, 0.0)
    return local_map


def lane_map():
    """Borders 6 cm to each side and a dashed line in the middle."""
    return map_of(detection_of(dashes=[(8, 0), (13, 0)], borders=LANE_BORDERS))


def middles(detection):
    return [tuple(dash.middle) for dash in detection.dashes]


# --- LocalMap.without_false_dashes --------------------------------------------

@pytest.mark.parametrize("right", [9.0, -9.0, 6.0, -6.0, 5.0],
                         ids=["behind right", "behind left", "on right", "on left", "too close"])
def test_false_dash_is_removed_and_the_true_one_is_kept(right):
    seen = detection_of(dashes=[(8, 0), (13, right)])
    assert middles(lane_map().without_false_dashes(seen, START)) == [(8, 0)]


@pytest.mark.parametrize("right", [0.0, 3.0, -4.5])
def test_true_dash_in_the_lane_is_kept(right):
    seen = detection_of(dashes=[(10, right)])
    assert lane_map().without_false_dashes(seen, START) is seen


@pytest.mark.parametrize("car_right", [0.0, 5.0, 6.0, 7.0],
                         ids=["in the lane", "close to the border", "on it", "behind it"])
def test_edge_of_the_board_is_removed_wherever_the_car_is(car_right):
    """On 28 December the edge of the board looked like five dashes beside a border."""
    car = CarState(0.0, car_right, 0.0)
    seen = detection_of(dashes=[(6 + 2.5 * number, 9 - car_right) for number in range(5)])
    assert lane_map().without_false_dashes(seen, car).dashes == []


def test_true_dashes_are_kept_for_a_car_on_the_border():
    seen = detection_of(dashes=[(10, -6), (13, -6)])
    assert lane_map().without_false_dashes(seen, CarState(0.0, 6.0, 0.0)) is seen


def test_dash_on_a_border_is_removed_even_from_a_long_chain():
    clear = [(6 + 2.5 * number, 0) for number in range(4)]
    seen = detection_of(dashes=clear + [(14, 6)])
    assert middles(lane_map().without_false_dashes(seen, START)) == clear


def test_without_remembered_borders_nothing_changes():
    seen = detection_of(dashes=[(8, 0), (13, 9)], borders=LANE_BORDERS)
    assert LocalMap().without_false_dashes(seen, START) is seen
    only_line = map_of(detection_of(dashes=[(8, 0), (13, 0)]))
    assert only_line.without_false_dashes(seen, START) is seen


def test_borders_seen_only_from_far_away_remove_nothing():
    far = border_at(6, start=config.MAP_SURE_DISTANCE + 1, end=30)
    local_map = map_of(detection_of(borders=far))
    assert len(local_map.borders_from(START)) > 0
    seen = detection_of(dashes=[(24, 6)])
    assert local_map.without_false_dashes(seen, START) is seen
    # The same border seen from close by does remove the dash.
    close_by = detection_of(borders=border_at(6, start=6, end=15))
    close_map = map_of(close_by, CarState(15.0, 0.0, 0.0))
    assert close_map.without_false_dashes(seen, START).dashes == []


def test_borders_are_used_from_where_the_car_is_now():
    moved = CarState(4.0, 0.0, 0.0)
    seen = detection_of(dashes=[(6, 0), (9, 6)])
    assert middles(lane_map().without_false_dashes(seen, moved)) == [(6, 0)]


def two_lanes():
    """What a detection says with trusted dashes and what it says without them."""
    by_dashes = LanePoint(point(10, 3), None, None)
    by_borders = LanePoint(point(10, 0), point(10, -6), point(10, 6))
    return by_dashes, by_borders, point(16, 0)


@pytest.mark.parametrize("dashes, kept", [([(8, 0), (13, 9)], 1), ([(13, 9)], 0)],
                         ids=["one left", "none left"])
def test_removing_dashes_uses_the_lane_by_borders(dashes, kept):
    by_dashes, by_borders, ahead = two_lanes()
    seen = detection_of(dashes=dashes, lane=[by_dashes], lane_by_borders=([by_borders], ahead))
    result = lane_map().without_false_dashes(seen, START)
    assert len(result.dashes) == kept
    assert result.lane == [by_borders]
    assert result.border_ahead is ahead
    if kept:
        assert result.yellow_line[-1] == pytest.approx((9, 0))
        assert result.blue == pytest.approx((9, 0))
    else:
        assert len(result.yellow_line) == 0
        assert (result.green, result.orange, result.blue, result.red) == (None,) * 4


@pytest.mark.parametrize("bad", [None, "dashes"])
def test_invalid_detection_is_rejected(bad):
    with pytest.raises(AttributeError):
        lane_map().without_false_dashes(bad, START)


# --- LocalMap.is_outside and forget_old ----------------------------------------

@pytest.mark.parametrize("right, expected", [(0.0, False), (3.0, False),
                                             (9.0, True), (-9.0, True)])
def test_is_outside_across_a_border(right, expected):
    assert lane_map().is_outside(CarState(0.0, right, 0.0)) is expected


def test_is_outside_is_unknown_without_a_line_or_borders():
    assert LocalMap().is_outside(START) is None
    assert map_of(detection_of(borders=LANE_BORDERS)).is_outside(START) is None
    assert map_of(detection_of(dashes=[(8, 0), (13, 0)])).is_outside(START) is None


def test_is_outside_is_unknown_far_from_the_line():
    far_behind = CarState(-config.MAP_LANE_REACH - 6, 0.0, 0.0)
    assert lane_map().is_outside(far_behind) is None


def test_forget_old_forgets_after_the_memory_time():
    local_map = lane_map()
    seen = detection_of(dashes=[(13, 9)])
    local_map.forget_old(config.MAP_MEMORY - 0.01)
    assert local_map.is_outside(START) is False
    assert local_map.without_false_dashes(seen, START).dashes == []
    local_map.forget_old(config.MAP_MEMORY)
    assert local_map.is_outside(START) is None
    assert local_map.line_from(START) is None
    assert len(local_map.borders_from(START)) == 0
    assert local_map.without_false_dashes(seen, START) is seen


# --- The continuation in line_from ---------------------------------------------

BEND_START = 18.0
BEND_RADIUS = 12.0
HALF_LANE = 6.0


def bent_path(offset, side):
    """A straight piece and then a quarter circle, offset to the right of the middle."""
    radius = BEND_RADIUS - side * offset
    straight = [(forward, offset) for forward in np.arange(0.0, BEND_START, 0.2)]
    angles = np.arange(0.0, np.pi / 2, 0.2 / radius)
    bend = np.column_stack([BEND_START + radius * np.sin(angles),
                            side * (BEND_RADIUS - radius * np.cos(angles))])
    return np.vstack([straight, bend])


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_line_continues_between_curved_borders(side):
    borders = np.vstack([bent_path(-HALF_LANE, side), bent_path(HALF_LANE, side)])
    dashes = [(forward, 0) for forward in (7, 11, 15)]
    local_map = map_of(detection_of(dashes=dashes, borders=borders))
    continuation = local_map.line_from(START)[-config.MAP_CONTINUATION:]
    gaps = np.linalg.norm(continuation[:, np.newaxis] - borders[np.newaxis], axis=2)
    assert gaps.min() > config.MAP_CROSSING_DISTANCE
    # Every point is near the middle of the bent lane, so no border was crossed.
    middle = bent_path(0.0, side)
    from_middle = np.linalg.norm(continuation[:, np.newaxis] - middle[np.newaxis], axis=2)
    assert from_middle.min(axis=1).max() < HALF_LANE - config.MAP_CROSSING_DISTANCE
    assert continuation[-1, 1] * side > 4


# --- Controller: leaving the lane -----------------------------------------------

@pytest.fixture
def standing_car(monkeypatch):
    """The commands have a speed, but the estimated car stays where it is."""
    monkeypatch.setattr(config, "REAL_SPEEDS", ((0.0, 0.0), (100.0, 0.0)))


# The dashed line is behind a border, seen from a car that is not in that lane.
OUTSIDE = detection_of(dashes=[(8, 10), (13, 10)], borders=border_at(5))
IN_LANE = detection_of(
    dashes=[(8, 0), (13, 0)], borders=LANE_BORDERS,
    lane=[LanePoint(point(10, 0), point(10, -6), point(10, 6))])
PLAIN = detection_of(dashes=[(8, 0), (13, 0)])  # dashes without borders


def show(controller, detection, captured_at):
    return controller.decide(detection, captured_at, captured_at)


def answers(monkeypatch, controller):
    """Lets a test say whether the car seems to be outside."""
    answer = {"outside": False}
    monkeypatch.setattr(controller._map, "is_outside", lambda car: answer["outside"])
    return answer


def test_car_outside_the_lane_stops_after_the_time_limit(standing_car):
    controller = Controller(20, 20)
    # Frame 0 fills the map, so the third frame outside is frame 3.
    since = 3 * FRAME
    for number in range(75):
        moment = number * FRAME
        command = show(controller, OUTSIDE, moment)
        if moment - since < config.OUTSIDE_TIME_MAX - 0.001:
            assert controller.state is DrivingState.FOLLOW, moment
            assert command.speed == 20
        elif moment - since > config.OUTSIDE_TIME_MAX + 0.001:
            assert controller.state is DrivingState.STOPPED, moment
            assert command.speed == 0


def test_it_stays_stopped_after_the_lines_are_forgotten(standing_car):
    controller = Controller(20, 20)
    for number in range(150):
        show(controller, OUTSIDE, number * FRAME)
    assert controller.state is DrivingState.STOPPED


def test_it_drives_again_after_frames_that_look_like_the_lane(standing_car):
    controller = Controller(20, 20)
    for number in range(75):
        show(controller, OUTSIDE, number * FRAME)
    assert IN_LANE.looks_like_lane and not OUTSIDE.looks_like_lane
    states = []
    for number in range(75, 75 + config.SURE_FRAMES):
        command = show(controller, IN_LANE, number * FRAME)
        states.append(controller.state)
    assert states == ([DrivingState.STOPPED] * (config.SURE_FRAMES - 1) + [DrivingState.FOLLOW])
    assert command.speed == 20


def test_lane_frames_have_to_be_in_a_row(standing_car):
    controller = Controller(20, 20)
    for number in range(75):
        show(controller, OUTSIDE, number * FRAME)
    pattern = [IN_LANE] * (config.SURE_FRAMES - 1) + [PLAIN]
    for number, detection in enumerate(pattern * 4, start=75):
        show(controller, detection, number * FRAME)
        assert controller.state is DrivingState.STOPPED


@pytest.mark.parametrize("outside_frames, gives_up",
                         [(1, False), (config.SURE_FRAMES - 1, False), (config.SURE_FRAMES, True)])
def test_one_wrong_frame_does_not_count(monkeypatch, outside_frames, gives_up):
    controller = Controller(20, 20)
    answer = answers(monkeypatch, controller)
    for number in range(90):
        # Some frames outside, and then no way to tell for longer than the limit.
        answer["outside"] = True if number < outside_frames else None
        show(controller, PLAIN, number * FRAME)
    assert (controller.state is DrivingState.STOPPED) == gives_up


def test_a_frame_inside_ends_the_time_outside(monkeypatch):
    controller = Controller(20, 20)
    answer = answers(monkeypatch, controller)
    for number in range(150):
        answer["outside"] = number % 30 != 29
        show(controller, PLAIN, number * FRAME)
        assert controller.state is DrivingState.FOLLOW


def test_long_gap_between_frames_restarts_the_time(monkeypatch):
    controller = Controller(20, 20)
    answer = answers(monkeypatch, controller)
    answer["outside"] = True
    for number in range(31):
        show(controller, PLAIN, number * FRAME)
    again = 1.0 + config.BLIND_TURN_TIME + 0.5  # far more than the limit after the start
    moments = again + FRAME * np.arange(60)
    for moment in moments:
        show(controller, PLAIN, moment)
        if moment - again < config.OUTSIDE_TIME_MAX - 0.001:
            assert controller.state is DrivingState.FOLLOW, moment
    assert controller.state is DrivingState.STOPPED


def test_false_dashes_are_kept_once_the_lane_is_certain(standing_car):
    controller = Controller(20, 20)
    show(controller, detection_of(borders=LANE_BORDERS), 0.0)
    # Looks like the lane, but has one more piece that lies on a remembered border.
    with_piece = replace(IN_LANE, dashes=IN_LANE.dashes + [make_dash(14, 6)])
    counts = []
    for number in range(1, config.SURE_FRAMES + 1):
        show(controller, with_piece, number * FRAME)
        counts.append(len(controller.used_detection.dashes))
    assert counts == [2] * (config.SURE_FRAMES - 1) + [3]


# --- MotionEstimate: jumps of the measured speed --------------------------------

JUMP = 90.0  # far above the 33 cm per second of the command
OTHER_JUMP = 200.0  # not similar to JUMP


def driving_estimate():
    estimate = MotionEstimate()
    estimate.advance_to(0.0)
    estimate.add_command(0.0, Command(config.STEERING_CENTER, 20))
    estimate.advance_to(2.0)
    return estimate


def measure(estimate, number, speed):
    now = 2.0 + 0.05 * number
    estimate.advance_to(now)
    estimate.correct(MeasuredMotion(now - 0.1, now - 0.05, 0.0, speed, now - 0.075))


def test_single_jump_of_the_speed_is_ignored():
    estimate, plain = driving_estimate(), driving_estimate()
    measure(estimate, 1, JUMP)
    measure(plain, 1, None)
    assert estimate.state == plain.state
    assert estimate.speed_factor == 1.0


def test_many_similar_jumps_are_believed():
    estimate = driving_estimate()
    for number in range(config.SPEED_JUMPS_MAX):
        measure(estimate, number, JUMP)
        assert estimate.speed_factor == 1.0
    before = estimate.state.speed
    measure(estimate, config.SPEED_JUMPS_MAX, JUMP)
    assert estimate.speed_factor > 1.0
    assert estimate.state.speed > before + 5


def test_unlike_jumps_are_never_believed():
    estimate = driving_estimate()
    for number in range(5 * config.SPEED_JUMPS_MAX):
        measure(estimate, number, (JUMP, OTHER_JUMP)[number % 2])
    assert estimate.speed_factor == 1.0
    assert estimate.state.speed == pytest.approx(33.0, abs=0.5)


def test_normal_speed_starts_the_count_again():
    estimate = driving_estimate()
    speeds = [JUMP] * config.SPEED_JUMPS_MAX + [33.0] + [JUMP * 2] * config.SPEED_JUMPS_MAX
    for number, speed in enumerate(speeds):
        measure(estimate, number, speed)
    assert estimate.speed_factor == pytest.approx(1.0, abs=0.01)


# --- Closed loop on board 4 -----------------------------------------------------

def test_car_drives_past_the_corners_with_the_scribble():
    track = load_track("4")
    assert track.marks
    loop = ClosedLoop(track).run_to_distance(track.lap_length, 18.0)
    assert loop.distance >= track.lap_length
    assert max(step.wheels_outside for step in loop.steps) <= 2
    assert loop.steps[-1].wheels_outside == 0


def test_dashes_covered_in_the_first_half_turn_of_board_4():
    track = load_track("4")  # its first half turn is from 106 to 133 cm
    count = len(track.dashes)
    track.dashes = [dash for dash in track.dashes if dash[1] < 113.5 or dash[0] > 125.5]
    assert len(track.dashes) < count
    loop = ClosedLoop(track, 85.0).run_to_distance(150, 6.0)
    assert loop.distance >= 150
    assert max(step.wheels_outside for step in loop.steps) <= 2
    assert loop.steps[-1].state is DrivingState.FOLLOW


# --- Pipeline and warm up -------------------------------------------------------

@pytest.mark.parametrize("filters", [True, False])
def test_stored_result_holds_the_used_detection(filters):
    used = []

    def decide(detection, captured_at, now):
        used.append(("filtered", detection.image))
        return drive(detection, captured_at, now)

    source = FakeSource(interval=0.03)
    pipeline = Pipeline(source, detect, decide, FakeCar(), ignore,
                        used_detection=(lambda: used[-1]) if filters else None)
    run(pipeline, source, 0.4)

    assert pipeline.error is None
    decided = [result for result in pipeline.results if result.command is not None]
    assert len(decided) >= 3
    for result in decided:
        expected = (("filtered", result.frame_number) if filters
                    else FakeDetection(result.frame_number))
        assert result.detection == expected


def test_warm_up_runs_without_an_error():
    assert main.warm_up() is None
