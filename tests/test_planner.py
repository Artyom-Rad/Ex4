import numpy as np
import pytest

import config
from car_model import CarState, move_car, real_speed
from commands import Command, degrees_from_steering, largest_wheel_degrees, steering_from_degrees
from detection import Dash, Detection, LanePoint
from local_map import LocalMap
from planner import CHOICES, Planner, _simulate_drives

SPEED = config.TURN_SPEED
MOVING = CarState(0.0, 0.0, 0.0, real_speed(SPEED))
STANDING = CarState(0.0, 0.0, 0.0)


def map_with(line=(), borders=()):
    """A map of one frame, seen from (0, 0), with these line and border points."""
    places = [LanePoint(np.array(center, float), None, None) for center in line]
    detection = Detection([], np.empty((0, 2)), None, None, None, None, places, None,
                          np.array(borders, float).reshape(-1, 2))
    local_map = LocalMap()
    local_map.add(detection, STANDING, 0.0)
    return local_map


def bend(side, radius=14.0):
    """A circle that starts at the car. Side 1 bends to the right and -1 to the left."""
    angles = np.arange(0.0, 24.0, 2.0) / radius
    return np.column_stack([radius * np.sin(angles), side * radius * (1 - np.cos(angles))])


def border_beside(right):
    return [(forward, right) for forward in np.arange(-5.0, 45.0, 0.1)]


def dashed_map(right):
    dashes = [Dash(np.array([start, right], float), np.array([start + 2.0, right], float))
              for start in (8.0, 14.0, 20.0, 26.0)]
    detection = Detection(dashes, np.empty((0, 2)), None, None, None, None, [], None)
    local_map = LocalMap()
    local_map.add(detection, STANDING, 0.0)
    return local_map


def steer(local_map, car=MOVING, speed=SPEED):
    return Planner().plan(local_map, car, speed)


def test_straight_line_between_symmetric_borders_goes_straight():
    local_map = map_with(line=[(forward, 0) for forward in range(4, 30, 2)],
                         borders=border_beside(6.0) + border_beside(-6.0))
    assert steer(local_map) == config.STEERING_CENTER


def test_straight_dashed_line_goes_straight():
    assert steer(dashed_map(0.0)) == config.STEERING_CENTER


def test_no_line_and_no_borders_goes_straight():
    assert steer(LocalMap()) == config.STEERING_CENTER


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_bending_line_is_followed(side):
    assert (steer(map_with(line=bend(side))) - config.STEERING_CENTER) * side > 0


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_close_border_on_one_side_is_steered_away_from(side):
    steering = steer(map_with(borders=border_beside(2.5 * side)))
    assert (steering - config.STEERING_CENTER) * side < 0


@pytest.mark.parametrize("local_map", [
    map_with(line=bend(1, radius=6.0)),
    map_with(line=bend(-1, radius=6.0)),
    map_with(borders=border_beside(2.0)),
    map_with(borders=border_beside(-2.0)),
    map_with(line=[(forward, 30) for forward in range(4, 30, 2)]),
], ids=["tight right", "tight left", "border right", "border left", "line far away"])
@pytest.mark.parametrize("car", [MOVING, STANDING], ids=["moving", "standing"])
def test_steering_stays_in_range_and_inside_the_wheel_angle(local_map, car):
    steering = steer(local_map, car)
    assert config.STEERING_MIN <= steering <= config.STEERING_MAX
    degrees = degrees_from_steering(steering)
    assert -largest_wheel_degrees(is_left=True) - 1e-9 <= degrees
    assert degrees <= largest_wheel_degrees(is_left=False) + 1e-9


def test_standing_car_already_plans_for_the_new_speed():
    """In a tighter bend, because a car that speeds up slowly can turn a little later."""
    assert steer(map_with(line=bend(1, radius=8.0)), STANDING) > config.STEERING_CENTER


def test_standing_car_that_stays_standing_goes_straight():
    """No drive leads anywhere, so there is no reason to turn."""
    assert steer(map_with(line=bend(1)), STANDING, speed=0.0) == config.STEERING_CENTER


def test_turn_is_not_continued_when_nothing_is_known():
    planner = Planner()
    assert planner.plan(map_with(line=bend(1)), MOVING, SPEED) > config.STEERING_CENTER
    assert planner.plan(LocalMap(), MOVING, SPEED) == config.STEERING_CENTER


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_turn_is_finished_although_the_line_leads_elsewhere(side):
    """FR-016: without the dashes the line ahead is only a guess."""
    guess = map_with(line=bend(-side))
    assert (Planner().plan(guess, MOVING, SPEED) - config.STEERING_CENTER) * side <= 0
    steering = Planner().plan(guess, MOVING, SPEED, turn_side=side)
    assert (steering - config.STEERING_CENTER) * side > 0


def test_missing_map_is_rejected():
    with pytest.raises(AttributeError):
        Planner().plan(None, MOVING, SPEED)


# --- The simulated drives -----------------------------------------------------

@pytest.mark.parametrize("start_speed, speed_command", [
    (0.0, 20.0), (real_speed(20.0), 20.0), (real_speed(60.0), 20.0), (0.0, 60.0),
])
@pytest.mark.parametrize("share", [-1.0, 0.0, 1.0], ids=["left", "straight", "right"])
def test_simulated_drive_agrees_with_the_car_model(share, start_speed, speed_command):
    drives = _simulate_drives(start_speed, real_speed(speed_command))
    row = int(np.flatnonzero((CHOICES == share).all(axis=1))[0])
    degrees = share * largest_wheel_degrees(is_left=share < 0)
    command = Command(steering_from_degrees(degrees), speed_command)

    state = CarState(0.0, 0.0, 0.0, start_speed)
    for step in range(drives.forward.shape[1]):
        state = move_car(state, command, config.PLAN_STEP)
        simulated = (drives.forward[row, step], drives.right[row, step], drives.heading[row, step])
        assert simulated == pytest.approx(
            (state.position_x, state.position_y, state.heading), abs=1e-4), step


# --- Leaving a full turn ------------------------------------------------------

def plan_all(*local_maps):
    """The steering side (-1, 0 or 1) of one planner for each map in turn."""
    planner = Planner()
    return [np.sign(planner.plan(local_map, MOVING, SPEED) - config.STEERING_CENTER)
            for local_map in local_maps]


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_one_straight_frame_does_not_interrupt_a_turn(side):
    turn, straight = map_with(line=bend(side)), dashed_map(0.0)
    long_turn = [turn] * config.PLAN_TURN_FRAMES
    assert set(plan_all(*long_turn, straight, turn, straight, turn)) == {side}


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_second_straight_frame_ends_a_turn(side):
    turn, straight = map_with(line=bend(side)), dashed_map(0.0)
    long_turn = [turn] * config.PLAN_TURN_FRAMES
    assert plan_all(*long_turn, straight, straight)[-2:] == [side, 0]


def test_short_correction_ends_at_once():
    assert plan_all(map_with(line=bend(1)), dashed_map(0.0)) == [1, 0]


def test_change_to_the_other_side_is_not_delayed():
    long_turn = [map_with(line=bend(1))] * config.PLAN_TURN_FRAMES
    assert plan_all(*long_turn, map_with(line=bend(-1)))[-1] == -1
