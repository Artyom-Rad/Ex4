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


# --- Pieces of a border close to the car --------------------------------------

def dash_between(near, far):
    return Dash(point(*near), point(*far))


def with_pieces(*dashes, borders=()):
    """A detection of dashes with any direction, given as Dash objects."""
    return replace(detection_of(borders=borders), dashes=list(dashes))


def ending_border(end, right=6.0):
    """A map of one straight border that ends about there, without a line."""
    return map_of(detection_of(borders=border_at(right, end=end)))


def last_point(local_map):
    return local_map.borders_from(START)[:, 0].max()


@pytest.mark.parametrize("reverse", [False, True], ids=["near first", "far first"])
def test_long_piece_that_touches_a_border_with_one_end_is_removed(reverse):
    ends = [(10, 5.5), (13, 2.5)]
    piece = dash_between(*(ends[::-1] if reverse else ends))
    assert lane_map().without_false_dashes(with_pieces(piece), START).dashes == []


@pytest.mark.parametrize("right", [6.0, -6.0], ids=["right", "left"])
@pytest.mark.parametrize("reverse", [False, True], ids=["near first", "far first"])
def test_piece_behind_the_end_of_a_border_is_removed(right, reverse):
    ends = [(9, right), (10.5, right)]
    piece = dash_between(*(ends[::-1] if reverse else ends))
    result = ending_border(6, right).without_false_dashes(with_pieces(piece), START)
    assert result.dashes == []


@pytest.mark.parametrize("angle, removed", [(0, True), (60, False)],
                         ids=["onward", "another direction"])
def test_piece_behind_an_end_has_to_go_on_in_its_direction(angle, removed):
    local_map = ending_border(10)
    end = point(last_point(local_map), 6)
    # To the inside of the lane for the other direction, with the same gap.
    way = point(np.cos(np.radians(angle)), -np.sin(np.radians(angle)))
    seen = with_pieces(Dash(end + 2.5 * way, end + 4.0 * way))
    result = local_map.without_false_dashes(seen, START)
    assert (result.dashes == []) == removed


@pytest.mark.parametrize("extra, removed", [(-0.3, True), (0.3, False)],
                         ids=["just within", "too far"])
def test_gap_behind_the_end_of_a_border_is_limited(extra, removed):
    local_map = ending_border(6)
    near = last_point(local_map) + config.MAP_BORDER_GAP_MAX + extra
    seen = with_pieces(dash_between((near, 6), (near + 1.5, 6)))
    result = local_map.without_false_dashes(seen, START)
    assert (result.dashes == []) == removed


def test_chain_of_pieces_is_removed_from_the_one_at_the_border():
    first = dash_between((7, 6), (8.5, 6))
    second = dash_between((12.5, 6), (14, 6))  # too far from the border itself
    local_map = ending_border(6)
    alone = with_pieces(second)
    assert local_map.without_false_dashes(alone, START) is alone
    both = with_pieces(first, second)
    assert local_map.without_false_dashes(both, START).dashes == []


def test_true_dash_on_the_remembered_line_is_kept_near_the_end_of_a_border():
    border = border_at(2, end=6)
    seen = with_pieces(dash_between((8, 2), (10, 2)))
    without_line = map_of(detection_of(borders=border))
    assert without_line.without_false_dashes(seen, START).dashes == []
    with_line = map_of(detection_of(dashes=[(8, 0), (13, 0)], borders=border))
    assert with_line.without_false_dashes(seen, START) is seen


@pytest.mark.parametrize("extra, removed", [(-0.5, True), (0.5, False)],
                         ids=["reached", "not reached"])
def test_only_a_dash_that_is_reached_can_be_a_piece(extra, removed):
    near = np.sqrt((config.REACHED_DISTANCE + extra) ** 2 - 6 ** 2)
    seen = with_pieces(dash_between((near, 6), (near + 1.5, 6)))
    # Behind the end of the border, so only the rule for pieces can remove it.
    result = ending_border(11).without_false_dashes(seen, START)
    assert (result.dashes == []) == removed


def test_removed_piece_is_remembered_as_a_border_and_the_input_is_not_changed():
    local_map = ending_border(6)
    piece = dash_between((9, 6), (10.5, 6))
    seen = with_pieces(piece, borders=border_at(-6, end=3))
    points_before = seen.border_points.copy()

    result = local_map.without_false_dashes(seen, START)

    assert seen.dashes == [piece]
    np.testing.assert_array_equal(seen.border_points, points_before)
    np.testing.assert_array_equal(result.border_points, points_before)
    added = result.border_pieces
    assert added[0] == pytest.approx((9, 6))
    assert added[-1] == pytest.approx((10.5, 6))
    assert np.linalg.norm(np.diff(added, axis=0), axis=1).max() < 0.5
    forward, right = local_map.borders_from(START).T
    assert ((forward >= 9) & (forward <= 10.5) & np.isclose(right, 6)).any()


def test_piece_is_forgotten_together_with_its_border():
    """A true dash that was taken for a piece must not prove itself in every new frame."""
    local_map = ending_border(6)
    seen = with_pieces(dash_between((9, 6), (10.5, 6)))
    for moment in np.arange(FRAME, config.MAP_MEMORY - FRAME, FRAME):
        local_map.forget_old(moment)
        assert local_map.without_false_dashes(seen, START).dashes == []
    local_map.forget_old(config.MAP_MEMORY + 0.01)
    assert local_map.without_false_dashes(seen, START) is seen
    assert len(local_map.borders_from(START)) == 0


@pytest.mark.parametrize("extra, removed", [(-0.2, True), (0.2, False)],
                         ids=["behind the end", "beside it"])
def test_piece_may_lie_only_a_little_to_the_side(extra, removed):
    side = config.MAP_BORDER_SIDE_MAX + extra
    seen = with_pieces(dash_between((9.5, 6 - side), (11.5, 6 - side)))
    result = ending_border(6).without_false_dashes(seen, START)
    assert (result.dashes == []) == removed


def test_long_dash_on_the_remembered_line_is_kept():
    """Its middle is far from the remembered points, but not from the line between them."""
    seen = with_pieces(dash_between((7, 2), (13, 2)))
    border = border_at(2, end=5)
    local_map = map_of(replace(detection_of(borders=border),
                               dashes=[dash_between((7, 2), (13, 2))]))
    assert local_map.without_false_dashes(seen, START) is seen
    without_line = map_of(detection_of(borders=border))
    assert without_line.without_false_dashes(seen, START).dashes == []


# --- The dash length of the board ---------------------------------------------

def learned(local_map, length=4.0, count=config.MAP_DASHES_MIN):
    """The same map, after so many sure dashes of this length."""
    for number in range(count):
        car = CarState(number * config.MAP_LEARN_STEP, 0.0, 0.0)
        local_map.learn_dash_length(with_pieces(dash_between((8, 0), (8 + length, 0))), car)
    return local_map


def row_behind_border(length=3.0, gap=0.5, count=3, right=9.0):
    """A row of dashes on the other side of the right border, as far as borders are sure."""
    starts = [7 + number * (length + gap) for number in range(count)]
    return [dash_between((start, right), (start + length, right)) for start in starts]


def test_piece_longer_than_the_dashes_is_removed_with_all_that_follows():
    """On 29 December a 6.6 cm piece of a border and the one behind it bent the line."""
    too_long = dash_between((7, 0), (13.6, 0))
    behind = dash_between((14.5, 0), (15.5, 0))
    seen = with_pieces(too_long, behind)
    assert lane_map().without_false_dashes(seen, START) is seen  # the length is not known
    assert learned(lane_map()).without_false_dashes(seen, START).dashes == []


@pytest.mark.parametrize("count, removed", [(config.MAP_DASHES_MIN - 1, False),
                                            (config.MAP_DASHES_MIN, True)])
def test_length_is_used_only_after_enough_dashes(count, removed):
    seen = with_pieces(dash_between((7, 0), (13.6, 0)))
    result = learned(lane_map(), count=count).without_false_dashes(seen, START)
    assert (result.dashes == []) == removed


def test_a_little_longer_dash_is_kept():
    length = 4.0 * config.MAP_DASH_TOO_LONG - 0.1
    seen = with_pieces(dash_between((8, 0), (8 + length, 0)))
    assert learned(lane_map()).without_false_dashes(seen, START) is seen


def test_cut_and_far_dashes_do_not_teach_the_length():
    local_map = lane_map()
    cut = Dash(point(8, 0), point(9, 0), is_cut=True)
    far = dash_between((30, 0), (31, 0))
    for number in range(config.MAP_DASHES_MIN):
        car = CarState(number * config.MAP_LEARN_STEP, 0.0, 0.0)
        local_map.learn_dash_length(with_pieces(cut, far), car)
    seen = with_pieces(dash_between((7, 0), (13.6, 0)))
    assert local_map.without_false_dashes(seen, START) is seen


def test_standing_car_does_not_count_the_same_dash_again():
    local_map = lane_map()
    for _number in range(2 * config.MAP_DASHES_MIN):
        local_map.learn_dash_length(with_pieces(dash_between((8, 0), (9, 0))), START)
    seen = with_pieces(dash_between((8, 0), (12, 0)))
    assert local_map.without_false_dashes(seen, START) is seen


def test_long_piece_far_away_is_kept():
    """Far away true dashes run together."""
    seen = with_pieces(dash_between((8, 0), (12, 0)), dash_between((18, 0), (25, 0)))
    assert learned(lane_map()).without_false_dashes(seen, START) is seen


def test_too_long_piece_is_reported_but_not_remembered_as_a_border():
    local_map = learned(lane_map())
    known = len(local_map.borders_from(START))
    seen = with_pieces(dash_between((7, 0), (13.6, 0)))
    assert len(local_map.without_false_dashes(seen, START).border_pieces)
    assert len(local_map.borders_from(START)) == known


# --- A row of dashes behind the border that the car has crossed ----------------

LONG_BORDERS = border_at(-6, end=40) + border_at(6, end=40)


def long_lane_map(borders=()):
    """A lane whose borders go on beside the whole row of dashes."""
    return map_of(detection_of(dashes=[(8, 0), (13, 0)], borders=LONG_BORDERS + list(borders)))


CAR_ACROSS = CarState(0.0, -7.0, 0.0)  # behind the left border at -6


def old_line_map(borders=()):
    """The line that is remembered ends behind another border, so it proves nothing."""
    return map_of(detection_of(dashes=[(8, -14), (13, -14)],
                               borders=border_at(-6, end=40) + list(borders)))


def lane_row(length=3.0, right=7.0, **others):
    """The dashes in the middle of the lane, as a car at CAR_ACROSS sees them."""
    return row_behind_border(length=length, right=right, **others)


def test_row_behind_the_border_that_was_crossed_is_our_line():
    seen = with_pieces(*lane_row())
    assert old_line_map().without_false_dashes(seen, CAR_ACROSS).dashes == []  # length not known
    assert learned(old_line_map()).without_false_dashes(seen, CAR_ACROSS) is seen


def test_row_behind_a_border_is_removed_for_a_car_in_its_lane():
    """The edge of the board can look like a row of dashes with the right length."""
    seen = with_pieces(*row_behind_border())
    assert learned(long_lane_map()).without_false_dashes(seen, START).dashes == []


def test_only_the_part_of_the_row_before_the_next_border_is_used():
    beyond = dash_between((18.5, 15), (21, 15))
    row = lane_row()
    local_map = learned(old_line_map(borders=border_at(4, end=40)))
    result = local_map.without_false_dashes(with_pieces(*row, beyond), CAR_ACROSS)
    assert [tuple(dash.near) for dash in result.dashes] == [tuple(dash.near) for dash in row]


@pytest.mark.parametrize("dashes", [
    lane_row(count=2),
    lane_row(length=1.5),
    lane_row(count=2) + [dash_between((13.5, 7), (19, 7))],
    lane_row(right=1.5),
], ids=["too few", "too short", "with a long piece", "on the border"])
def test_other_rows_behind_a_border_are_removed(dashes):
    seen = with_pieces(*dashes)
    assert learned(old_line_map()).without_false_dashes(seen, CAR_ACROSS).dashes == []


def test_row_behind_two_borders_is_another_part_of_the_track():
    local_map = learned(old_line_map(borders=border_at(-3, end=40)))
    seen = with_pieces(*lane_row())
    assert local_map.without_false_dashes(seen, CAR_ACROSS).dashes == []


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
