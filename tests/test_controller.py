import math
from dataclasses import replace

import numpy as np
import pytest

import config
from car_model import CarState, move_car, real_speed
from commands import Command
from controller import Controller, DrivingState
from detection import Dash, Detection, LanePoint

def point(forward, right):
    return np.array([forward, right], dtype=float)


def dashed_line(middles, lane=()):
    """A detection of 2 cm dashes around the given (forward, right) middles."""
    dashes = [Dash(point(forward - 1, right), point(forward + 1, right))
              for forward, right in middles]
    line = np.array([end for dash in dashes for end in (dash.near, dash.far)])
    places = [LanePoint(point(*center), None, None) for center in lane]
    return Detection(dashes, line, line[0], dashes[0].near, dashes[0].far, None, places, None)


def only_borders(lane=(), border_ahead=None):
    places = [LanePoint(point(*center), None, None) for center in lane]
    return Detection([], np.empty((0, 2)), None, None, None, None, places, border_ahead)


NOTHING = only_borders()
LONG_STRAIGHT = dashed_line([(8, 0), (18, 0), (28, 0), (38, 0)])
SHORT_STRAIGHT = dashed_line([(8, 0), (14, 0)])
RIGHT_BEND = dashed_line([(8, 0), (13, 1), (17, 5)])
# Borders alone that turn so sharply that the car has to steer at once.
SHARP_RIGHT = only_borders(lane=[(6, 1), (9, 4), (11, 8), (12, 12)])
SHARP_LEFT = only_borders(lane=[(6, -1), (9, -4), (11, -8), (12, -12)])


def first_command(detection, controller=None):
    """The command for one frame. A new car stands, and the plan is for turn speed."""
    controller = controller or Controller()
    return controller.decide(detection, 0.0, 0.0)


def moving_command(detection, controller=None):
    """The command after half a second. A car that just started has time to turn later."""
    return drive(controller or Controller(), detection, 0, round(0.5 * config.FRAME_RATE))


def drive(controller, detection, first_frame, last_frame):
    """Show the same picture in several frames in a row, and give the last command."""
    for frame in range(first_frame, last_frame + 1):
        moment = frame / config.FRAME_RATE
        command = controller.decide(detection, moment, moment)
    return command


# --- FR-012: the steering scale -----------------------------------------------

@pytest.mark.parametrize("detection", [
    only_borders(lane=[(8, 30), (12, 30), (16, 30)]),
    only_borders(lane=[(8, -30), (12, -30), (16, -30)]),
    dashed_line([(8, 0), (8, 20), (8, 40)]),
    dashed_line([(8, 0), (8, -20), (8, -40)]),
], ids=["far right", "far left", "sharp right", "sharp left"])
def test_steering_stays_inside_the_scale(detection):
    steering = first_command(detection).steering
    assert config.STEERING_MIN <= steering <= config.STEERING_MAX


@pytest.mark.parametrize("side", [1, -1], ids=["right", "left"])
def test_positive_steering_is_to_the_right(side):
    detection = only_borders(lane=[(8, 4 * side), (12, 4 * side), (16, 4 * side)])
    assert (moving_command(detection).steering - 50) * side > 0


def test_invalid_input_is_rejected():
    with pytest.raises(AttributeError):
        Controller().decide(None, 0.0, 0.0)
    with pytest.raises(ValueError):
        Command(math.nan, 0)


# --- States -------------------------------------------------------------------

def test_new_controller_is_stopped():
    assert Controller().state is DrivingState.STOPPED


@pytest.mark.parametrize("distance, reached", [(14.9, True), (15.1, False)])
def test_dashed_line_is_reached_only_when_it_is_close(distance, reached):
    detection = dashed_line([(distance + 1, 0)])
    assert detection.reaches_dashed_line == reached
    assert not NOTHING.reaches_dashed_line


def test_far_dashed_line_is_not_followed_yet():
    controller = Controller()
    seen = dashed_line([(20, 0), (26, 0)], lane=[(8, 0), (12, 0)])
    controller.decide(seen, 0.0, 0.0)
    assert controller.state is DrivingState.ALIGN


def test_borders_alone_lead_to_align_at_turn_speed():
    controller = Controller(30, 80)
    detection = only_borders(lane=[(8, 3), (12, 3), (16, 3)])
    command = moving_command(detection, controller)
    assert controller.state is DrivingState.ALIGN
    assert command.steering > 50
    assert command.speed == 30


def test_old_turn_is_not_continued_after_the_lines_are_forgotten():
    controller = Controller()
    assert drive(controller, SHARP_LEFT, 0, 3).steering < 50
    later = 20.0  # the remembered lines are forgotten by then
    command = controller.decide(only_borders(border_ahead=point(16, 0)), later, later)
    assert controller.state is DrivingState.ALIGN
    assert command.steering == 50


def test_nothing_visible_stops_and_keeps_the_steering():
    controller = Controller()
    steering = drive(controller, SHARP_RIGHT, 0, 2).steering
    assert steering > 50
    # Long after the last line, so that the turn is not finished.
    command = controller.decide(NOTHING, 2.0, 2.0)
    assert controller.state is DrivingState.STOPPED
    assert command == Command(steering, 0)


def test_lost_turn_is_finished_only_for_a_limited_time():
    controller = Controller(0, 0)
    controller.decide(RIGHT_BEND, 0.0, 0.0)
    states = []
    for frame in range(1, 40):
        moment = frame * 0.04
        controller.decide(NOTHING, moment, moment)
        states.append((moment, controller.state))
    for moment, state in states:
        expected = (DrivingState.FINISH_TURN if moment <= config.BLIND_TURN_TIME + 1e-9
                    else DrivingState.STOPPED)
        assert state is expected, moment


def test_turn_goes_on_when_the_borders_disappear_too():
    """A turn by the borders alone, without the dashed line ever being seen."""
    controller = Controller()
    drive(controller, SHARP_RIGHT, 0, 14)
    assert controller.state is DrivingState.ALIGN
    seen_at = 14 / config.FRAME_RATE
    controller.decide(NOTHING, seen_at + 0.04, seen_at + 0.04)
    assert controller.state is DrivingState.FINISH_TURN
    after = seen_at + config.BLIND_TURN_TIME + 0.02
    controller.decide(NOTHING, after, after)
    assert controller.state is DrivingState.STOPPED


def test_turn_is_held_while_borders_are_seen_only_for_a_limited_time():
    """In a wide turn the dashes leave the picture, but the outer borders stay."""
    controller = Controller()
    drive(controller, RIGHT_BEND, 0, 2)
    seen_at = 2 / config.FRAME_RATE
    borders = only_borders(lane=[(8, 4), (12, 7)])
    for after in (0.04, 0.2, 0.4, 0.6, 0.8, config.FINISH_TURN_TIME - 0.01):
        controller.decide(borders, seen_at + after, seen_at + after)
        assert controller.state is DrivingState.FINISH_TURN, after
    after = seen_at + config.FINISH_TURN_TIME + 0.02
    controller.decide(borders, after, after)
    assert controller.state is DrivingState.ALIGN


def test_part_of_the_remembered_line_behind_the_car_is_ignored():
    """The line bends right. After driving on, its passed part would point left."""
    controller = Controller(20, 20)
    angles = np.radians(np.arange(0, 100, 10))
    middles = np.column_stack([5 + 15 * np.sin(angles), 15 - 15 * np.cos(angles)])
    for frame in range(11):
        controller.decide(dashed_line(middles), 0.04 * frame, 0.04 * frame)
    commands = [controller.decide(NOTHING, moment, moment) for moment in (0.44, 0.52, 0.6, 0.68)]
    assert controller.state is DrivingState.FINISH_TURN
    # The car may wait before it turns right, but it never steers left.
    assert max(command.steering for command in commands) > 50
    assert min(command.steering for command in commands) >= 50


def test_far_line_is_followed_when_nothing_else_is_seen():
    controller = Controller(30, 80)
    command = controller.decide(dashed_line([(20, 0), (24, 0)]), 0.0, 0.0)
    assert controller.state is DrivingState.FOLLOW
    assert command.speed == 30


def test_speeding_up_starts_again_after_a_stop():
    controller = Controller(30, 80)
    assert speed_after_frames(controller, LONG_STRAIGHT) == 80
    controller.decide(NOTHING, 1.0, 1.0)
    assert controller.state is DrivingState.STOPPED
    assert controller.decide(LONG_STRAIGHT, 1.04, 1.04).speed == 30


def test_lost_straight_line_is_not_finished_like_a_turn():
    controller = Controller(0, 0)
    controller.decide(SHORT_STRAIGHT, 0.0, 0.0)
    controller.decide(NOTHING, 0.04, 0.04)
    assert controller.state is DrivingState.STOPPED


# --- FR-018 and FR-019: speed -------------------------------------------------

def speed_after_frames(controller, detection):
    """The speed command after the same picture was seen in several frames."""
    for moment in np.arange(config.STRAIGHT_FRAMES_MIN) / config.FRAME_RATE:
        command = controller.decide(detection, moment, moment)
    return command.speed


@pytest.mark.parametrize("detection, speed", [
    (LONG_STRAIGHT, 80), (SHORT_STRAIGHT, 30), (RIGHT_BEND, 30),
], ids=["far and straight", "short", "bend"])
def test_speed_depends_on_the_line_ahead(detection, speed):
    assert speed_after_frames(Controller(30, 80), detection) == speed


def test_one_straight_frame_is_not_enough_to_speed_up():
    controller = Controller(30, 80)
    speeds = [controller.decide(LONG_STRAIGHT, moment, moment).speed
              for moment in np.arange(config.STRAIGHT_FRAMES_MIN) / config.FRAME_RATE]
    assert speeds == [30] * (config.STRAIGHT_FRAMES_MIN - 1) + [80]


def test_default_speeds_come_from_config():
    assert speed_after_frames(Controller(), LONG_STRAIGHT) == config.STRAIGHT_SPEED
    assert speed_after_frames(Controller(), RIGHT_BEND) == config.TURN_SPEED


@pytest.mark.parametrize("setting, expected", [(-5.0, 0.0), (250.0, 100.0)])
def test_speed_outside_the_scale_is_limited(setting, expected):
    assert Controller(setting, 80).decide(RIGHT_BEND, 0.0, 0.0).speed == expected


# --- FR-029 -------------------------------------------------------------------

def test_no_frame_for_a_long_time_counts_as_a_stopped_car():
    """The pipeline stops the car then, so the estimate must not drive on."""
    controller = Controller()
    controller.decide(LONG_STRAIGHT, 0.0, 0.0)
    controller.decide(LONG_STRAIGHT, 5.0, 5.0)
    # The car drives at turn speed, and without the stop it would go on for 5 seconds.
    turn_speed = real_speed(config.TURN_SPEED)
    assert controller.lap_tracker.driven_distance < turn_speed * (config.FRESHNESS_WINDOW + 0.3)


def test_turn_without_any_dashed_line_so_far_does_not_crash():
    controller = Controller()
    wall = np.array([(16, right) for right in np.arange(-20, 20, 0.25)])
    blocked = replace(only_borders(border_ahead=point(16, 0)), border_points=wall)
    assert drive(controller, blocked, 0, 9).steering != 50
    drive(controller, NOTHING, 10, 11)
    assert controller.state is DrivingState.FINISH_TURN


# --- FR-015: the dashes end, but the borders are still visible ----------------

def straight_lane_seen_from(car, dashes_end):
    """A straight lane along the x axis of the board, with borders 6 cm to each side."""
    ahead = car.position_x + np.arange(6, 40, 0.25)
    borders = np.vstack([car.to_car(np.column_stack([ahead, np.full(len(ahead), side)]))
                         for side in (-6.0, 6.0)])
    centers = car.to_car([(car.position_x + step, 0.0) for step in range(8, 24, 2)])
    lane = [LanePoint(center, None, None) for center in centers]
    dashes = [Dash(*car.to_car([(start, 0.0), (start + 2, 0.0)]))
              for start in range(0, dashes_end, 4)
              if 6 < start - car.position_x < 25]
    if not dashes:
        return Detection([], np.empty((0, 2)), None, None, None, None, lane, None, borders)
    line = np.array([end for dash in dashes for end in (dash.near, dash.far)])
    return Detection(dashes, line, line[0], dashes[0].near, dashes[0].far, None, lane, None,
                     borders)


@pytest.mark.parametrize("sees_borders", [True, False])
@pytest.mark.parametrize("start", [3.0, -3.0])
def test_car_beside_the_dashed_line_drives_back_to_it(start, sees_borders):
    """It may swing a little to the other side, but it stays closer than it began."""
    controller, car = Controller(20, 20), CarState(0.0, start, 0.0)
    offsets = []
    for frame in range(4 * round(config.FRAME_RATE)):
        moment = frame / config.FRAME_RATE
        detection = straight_lane_seen_from(car, dashes_end=400)
        if not sees_borders:
            detection = replace(detection, lane=[], border_points=np.empty((0, 2)))
        car = move_car(car, controller.decide(detection, moment, moment), 1 / config.FRAME_RATE)
        offsets.append(abs(car.position_y))
    assert min(offsets) < 0.5
    assert max(offsets[round(config.FRAME_RATE):]) < abs(start)


@pytest.mark.parametrize("dashes_end", [30, 40, 60])
def test_car_stays_in_a_visible_lane_after_the_dashes_end(dashes_end):
    """The remembered end of the dashed line must not hold the car back."""
    controller, car = Controller(20, 20), CarState(0.0, 0.0, 0.0)
    offsets = []
    for frame in range(100):
        moment = frame / config.FRAME_RATE
        command = controller.decide(straight_lane_seen_from(car, dashes_end), moment, moment)
        car = move_car(car, command, 1 / config.FRAME_RATE)
        offsets.append(abs(car.position_y))
    assert car.position_x > dashes_end + 10
    # The borders are 6 cm away and a wheel 1.6 cm, so it stays well inside.
    assert max(offsets) < 3.0


@pytest.mark.parametrize("distance, expected", [(config.BRAKING_DISTANCE - 1, 15), (None, 40),
                                                (config.BRAKING_DISTANCE + 1, 40)])
def test_remembered_turn_keeps_the_speed_down_on_a_straight(distance, expected):
    """FR-020: the picture shows a straight, but the first lap knows a turn close ahead."""
    controller, notes = Controller(turn_speed=15, straight_speed=40), []
    controller.lap_tracker.distance_to_remembered_turn = lambda: distance
    controller.lap_tracker.note_memory_use = lambda: notes.append(True)
    straight = dashed_line([(forward, 0) for forward in range(8, 44, 4)])
    assert speed_after_frames(controller, straight) == expected
    assert bool(notes) == (expected == 15)
