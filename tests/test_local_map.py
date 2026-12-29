import math

import numpy as np
import pytest

import config
from car_model import CarState
from detection import Dash, Detection, LanePoint
from local_map import LocalMap, _distance_to_borders, _is_border_piece, _replace_part

START = CarState(0.0, 0.0, 0.0)


def detection_of(dashes=(), lane=(), borders=()):
    """A detection of dashes as (near, far), lane centers and border points."""
    dashes = [Dash(np.array(near, float), np.array(far, float)) for near, far in dashes]
    places = [LanePoint(np.array(center, float), None, None) for center in lane]
    border_points = np.array(borders, float).reshape(-1, 2)
    return Detection(dashes, np.empty((0, 2)), None, None, None, None, places, None,
                     border_points)


def straight_dashes(right, starts=(8, 14, 20, 26)):
    return [((start, right), (start + 2, right)) for start in starts]


def arc(radius, side, lengths):
    """Points of a circle from (8, 0). Side 1 bends to the right and -1 to the left."""
    angles = np.asarray(lengths, float) / radius
    return np.column_stack([8 + radius * np.sin(angles),
                            side * radius * (1 - np.cos(angles))])


def map_of(*detections):
    """A map of frames that were all seen from the start, one after another."""
    local_map = LocalMap()
    for index, detection in enumerate(detections):
        local_map.add(detection, START, 0.04 * index)
    return local_map


def right_of_line_at(line, forward):
    return line[np.argmin(np.abs(line[:, 0] - forward)), 1]


# --- Borders ------------------------------------------------------------------

def test_new_map_knows_nothing():
    local_map = LocalMap()
    assert local_map.borders_from(START).shape == (0, 2)
    assert local_map.line_from(START) is None


def test_only_every_few_border_pixels_are_kept():
    borders = [(forward, 5) for forward in range(30)]
    kept = map_of(detection_of(borders=borders)).borders_from(START)
    assert kept == pytest.approx(np.array(borders[::config.MAP_POINT_STEP], float))


def test_borders_are_forgotten_after_the_memory_time():
    local_map = map_of(detection_of(borders=[(10, 5)]))
    local_map.add(detection_of(), START, config.MAP_MEMORY - 0.01)
    assert len(local_map.borders_from(START)) == 1
    local_map.add(detection_of(), START, config.MAP_MEMORY)
    assert len(local_map.borders_from(START)) == 0


def test_each_frame_of_borders_is_forgotten_at_its_own_time():
    local_map = map_of(detection_of(borders=[(10, 5)]))
    local_map.add(detection_of(borders=[(20, -5)]), START, 1.0)
    local_map.add(detection_of(), START, config.MAP_MEMORY + 0.5)
    assert local_map.borders_from(START) == pytest.approx(np.array([[20.0, -5.0]]))


@pytest.mark.parametrize("car, expected", [
    (CarState(4.0, 0.0, 0.0), (6, 5)),
    (CarState(0.0, 0.0, math.pi / 2), (5, -10)),
], ids=["drove forward", "turned right"])
def test_borders_stay_in_place_while_the_car_moves(car, expected):
    local_map = map_of(detection_of(borders=[(10, 5)]))
    assert local_map.borders_from(car)[0] == pytest.approx(expected)


def test_points_are_placed_by_where_the_car_saw_them_from():
    local_map = LocalMap()
    local_map.add(detection_of(borders=[(10, 0)]), CarState(5.0, 5.0, math.pi / 2), 0.0)
    assert local_map.borders_from(START)[0] == pytest.approx((5, 15))


def test_line_stays_in_place_while_the_car_moves():
    local_map = map_of(detection_of(dashes=straight_dashes(3)))
    line = local_map.line_from(CarState(10.0, 1.0, 0.0))
    assert line[:, 1] == pytest.approx(2.0)
    assert line[0, 0] == pytest.approx(-2.0, abs=1.01)


def test_missing_detection_is_rejected():
    with pytest.raises(AttributeError):
        LocalMap().add(None, START, 0.0)


# --- The line -----------------------------------------------------------------

def test_new_dashes_replace_the_covered_part_and_keep_the_rest():
    local_map = map_of(detection_of(dashes=straight_dashes(0)),
                       detection_of(dashes=straight_dashes(1, starts=(8, 14))))
    line = local_map.line_from(START)
    assert right_of_line_at(line, 12) == pytest.approx(1.0)
    assert right_of_line_at(line, 27) == pytest.approx(0.0)


def test_rest_that_does_not_join_the_new_dashes_is_dropped():
    local_map = map_of(detection_of(dashes=straight_dashes(0)),
                       detection_of(dashes=straight_dashes(5, starts=(8, 14))))
    line = local_map.line_from(START)
    assert line[:, 1] == pytest.approx(5.0)


def test_lane_centers_are_used_when_no_dashed_line_was_seen():
    lane = [(forward, 4) for forward in range(6, 20, 2)]
    line = map_of(detection_of(lane=lane)).line_from(START)
    assert line[:, 1] == pytest.approx(4.0)


@pytest.mark.parametrize("uses_lane, right", [(False, 0.0), (True, 4.0)])
def test_lane_centers_replace_the_dashed_line_only_outside_a_turn(uses_lane, right):
    lane = [(forward, 4) for forward in range(6, 20, 2)]
    local_map = map_of(detection_of(dashes=straight_dashes(0)))
    local_map.add(detection_of(lane=lane), START, 0.04, uses_lane)
    assert right_of_line_at(local_map.line_from(START), 14) == pytest.approx(right)


def test_lane_centers_are_used_after_the_dashed_line_is_forgotten():
    local_map = map_of(detection_of(dashes=straight_dashes(0)))
    lane = [(forward, 4) for forward in range(6, 20, 2)]
    local_map.add(detection_of(lane=lane), START, config.MAP_MEMORY)
    assert local_map.line_from(START)[:, 1] == pytest.approx(4.0)


def test_line_is_forgotten_after_the_memory_time():
    local_map = map_of(detection_of(dashes=straight_dashes(0)))
    local_map.add(detection_of(), START, config.MAP_MEMORY)
    assert local_map.line_from(START) is None


@pytest.mark.parametrize("has_borders, right", [(True, 4.0), (False, 0.0)],
                         ids=["borders are closer", "nothing else"])
def test_far_dashed_line_is_used_only_without_borders(has_borders, right):
    lane = [(forward, 4) for forward in range(6, 20, 2)] if has_borders else []
    detection = detection_of(dashes=straight_dashes(0, starts=(20, 26)), lane=lane)
    assert not detection.reaches_dashed_line
    assert map_of(detection).line_from(START)[:, 1] == pytest.approx(right)


@pytest.mark.parametrize("length, is_known", [(1.0, False), (3.0, False), (3.5, True)])
def test_line_that_is_too_short_gives_none(length, is_known):
    line = map_of(detection_of(dashes=[((8, 0), (8 + length, 0))])).line_from(START)
    assert (line is not None) == is_known


# --- A rest of the old line that turns away -----------------------------------

def bent_line(angle):
    """A point for each cm: 20 cm along x, then 10 cm turned by angle degrees."""
    straight = np.column_stack([np.arange(0.0, 21.0), np.zeros(21)])
    way = np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
    return np.vstack([straight, straight[-1] + np.arange(1.0, 11.0)[:, None] * way])


SEEN = np.column_stack([np.arange(0.0, 21.0, 4.0), np.zeros(6)])


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
@pytest.mark.parametrize("angle", [80.0, config.MAP_REST_ANGLE + 1, 150.0])
def test_rest_that_turns_away_sharply_is_dropped(side, angle):
    assert _replace_part(bent_line(side * angle), SEEN) == pytest.approx(SEEN)


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
@pytest.mark.parametrize("angle", [0.0, 30.0, config.MAP_REST_ANGLE - 1])
def test_rest_that_bends_gently_is_kept(side, angle):
    old = bent_line(side * angle)
    assert _replace_part(old, SEEN) == pytest.approx(np.vstack([SEEN, old[21:]]))


@pytest.mark.parametrize("length", [1, 2])
def test_short_rest_that_turns_away_is_dropped(length):
    old = bent_line(90.0)[:21 + length]
    assert _replace_part(old, SEEN) == pytest.approx(SEEN)


@pytest.mark.parametrize("angle", [30.0, 90.0])
def test_single_seen_point_keeps_the_rest(angle):
    """One point has no direction, so nothing can turn away from it."""
    old = bent_line(angle)
    line = _replace_part(old, old[20:21])
    assert line == pytest.approx(old)


def test_frame_with_a_single_lane_center_does_not_crash():
    local_map = map_of(detection_of(dashes=straight_dashes(2)))
    local_map.add(detection_of(lane=[(14, 2)]), START, 0.04)
    assert local_map.line_from(START)[:, 1] == pytest.approx(2.0)


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_true_dashes_remove_a_false_bend_of_the_line(side):
    local_map = map_of(detection_of(lane=bent_line(side * 90.0)[8:]),
                       detection_of(dashes=straight_dashes(0, starts=(8, 14, 18))))
    line = local_map.line_from(START)
    assert line[:, 1] == pytest.approx(0.0)


def test_one_short_crooked_dash_does_not_drop_a_correct_rest():
    old = np.array([(forward, 0.0) for forward in (14, 16, 18, 20, 22, 23.5, 25, 26.5)])
    seen = np.array([(16.0, 0.0), (18.0, 0.0), (20.0, 0.0), (20.35, 0.7)])
    line = _replace_part(old, seen)
    assert line == pytest.approx(np.vstack([old[:1], seen, old[4:]]))


# --- The continuation and the passed part -------------------------------------

def test_straight_line_is_continued_straight():
    line = map_of(detection_of(dashes=straight_dashes(2))).line_from(START)
    assert line[:, 1] == pytest.approx(2.0)
    # The line was seen up to 28 cm.
    assert line[-1, 0] == pytest.approx(28 + config.MAP_CONTINUATION, abs=1.01)


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_bending_line_keeps_bending(side):
    radius = 20.0
    line = map_of(detection_of(lane=arc(radius, side, range(0, 17)))).line_from(START)
    continuation = line[-config.MAP_CONTINUATION:]
    center = np.array([8.0, side * radius])
    assert np.linalg.norm(continuation - center, axis=1) == pytest.approx(radius, abs=1.0)


def test_continuation_is_not_bent_tighter_than_the_limit():
    line = map_of(detection_of(lane=arc(4.0, 1, range(0, 9)))).line_from(START)
    steps = np.diff(line[-config.MAP_CONTINUATION:], axis=0)
    bends = np.diff(np.unwrap(np.arctan2(steps[:, 1], steps[:, 0])))
    assert bends == pytest.approx(1 / config.MAP_BEND_RADIUS_MIN)


def test_passed_part_of_the_line_is_trimmed():
    local_map = map_of(detection_of(dashes=straight_dashes(0, starts=range(0, 60, 6))))
    ahead = local_map.line_from(CarState(40.0, 0.0, 0.0))
    assert ahead[0, 0] == pytest.approx(-2.0, abs=1.01)
    # Seen from the start again, only the last part behind the car is still there.
    kept = local_map.line_from(START)
    assert kept[0, 0] == pytest.approx(40 - config.MAP_LINE_BEHIND, abs=1.01)


def test_map_without_memory_holds_only_the_newest_frame():
    """Used for recorded videos, where the estimated motion is wrong."""
    local_map = LocalMap(memory=0.0)
    local_map.add(detection_of(dashes=straight_dashes(0), borders=[(10, -6)]), START, 0.0)
    local_map.add(detection_of(dashes=straight_dashes(3), borders=[(10, 6)]), START, 0.04)
    assert local_map.line_from(START)[:, 1] == pytest.approx(3.0)
    assert local_map.borders_from(START)[:, 1] == pytest.approx(6.0)
    local_map.add(detection_of(), START, 0.08)
    assert local_map.line_from(START) is None
    assert len(local_map.borders_from(START)) == 0


def test_single_border_point_does_not_tell_where_the_border_goes_on():
    dash = Dash(np.array([10.0, 3.0]), np.array([12.0, 3.0]))
    assert not _is_border_piece(dash, np.array([(7.0, 3.0)]), np.empty((0, 2)))


def test_borders_outside_the_looked_up_area_are_endlessly_far():
    points = np.zeros((2, 3, 2))
    far_away = np.array([(config.MAP_ARC_VIEW + 5.0, 0.0)])
    assert np.isinf(_distance_to_borders(points, far_away, np.zeros(2))).all()
