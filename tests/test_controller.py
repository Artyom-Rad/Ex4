import math
from dataclasses import replace

import numpy as np
import pytest

import config
from car_model import real_speed
from commands import Command
from controller import Controller, DrivingState, _early_turn
from detection import Dash, Detection, LanePoint

LATER = 10.0  # long enough for the smoothing of the steering to settle


def point(forward, right):
    return np.array([forward, right], dtype=float)


def dashed_line(middles, lane=()):
    """A detection of 2 cm dashes around the given (forward, right) middles."""
    dashes = [Dash(point(forward - 1, right), point(forward + 1, right))
              for forward, right in middles]
    line = np.array([end for dash in dashes for end in (dash.near, dash.far)])
    places = [LanePoint(point(*center), None, None) for center in lane]
    return Detection(dashes, line, line[0], dashes[0].near, dashes[0].far, None, places, None)


def dots(slope_degrees, offset):
    """One dash with a known slope, and one lane point 10 cm ahead."""
    orange = point(8, 0)
    blue = orange + 3 * point(math.cos(math.radians(slope_degrees)),
                              math.sin(math.radians(slope_degrees)))
    lane = [LanePoint(point(config.CENTER_DISTANCE, offset), None, None)]
    return Detection([Dash(orange, blue)], np.array([orange, blue]), orange, orange, blue,
                     None, lane, None)


def only_borders(lane=(), border_ahead=None):
    places = [LanePoint(point(*center), None, None) for center in lane]
    return Detection([], np.empty((0, 2)), None, None, None, None, places, border_ahead)


NOTHING = only_borders()
LONG_STRAIGHT = dashed_line([(8, 0), (18, 0), (28, 0), (38, 0)])
SHORT_STRAIGHT = dashed_line([(8, 0), (14, 0)])
RIGHT_BEND = dashed_line([(8, 0), (13, 1), (17, 5)])


def settled_command(detection, controller=None):
    """The command of a standing car, after the smoothing has settled."""
    controller = controller or Controller(0, 0)
    controller.decide(detection, 0.0, 0.0)
    return controller.decide(detection, LATER, LATER)


# --- FR-013: the steering formula ---------------------------------------------

@pytest.mark.parametrize("slope_degrees, offset, expected", [
    (0.0, 0.0, 50.0),
    (20.0, 0.0, 50 + (0.3 * 20) * 25 / 45),                  # 53.33
    (0.0, 2.0, 50 + (3.0 * 2) * 25 / 45),                    # 53.33
    (-30.0, -3.0, 50 + (0.3 * -30 + 3.0 * -3) * 25 / 45),    # 40
    (45.0, 4.0, 50 + (0.3 * 45 + 3.0 * 4) * 25 / 45),        # 64.17
    (-20.0, 3.0, 50 + (0.3 * -20 + 3.0 * 3) * 25 / 45),      # 51.67
])
def test_steering_equals_the_value_calculated_by_hand(slope_degrees, offset, expected):
    assert (config.SLOPE_GAIN, config.CENTER_GAIN) == (0.3, 3.0)
    command = settled_command(dots(slope_degrees, offset))
    assert command.steering == pytest.approx(expected, abs=0.01)


def test_offset_comes_from_the_line_when_no_border_is_seen():
    detection = dashed_line([(10, 2), (16, 2)])
    # The point of the line closest to 10 cm is 2 cm to the right, and the dash is straight.
    assert settled_command(detection).steering == pytest.approx(50 + 6 * 25 / 45, abs=0.01)


def test_steering_moves_gradually_to_the_new_value():
    controller = Controller(0, 0)
    detection = dots(0, 4)
    target = 50 + 12 * 25 / 45
    assert controller.decide(detection, 0.0, 0.0).steering == 50
    steering = controller.decide(detection, 0.04, 0.04).steering
    weight = 1 - math.exp(-0.04 / config.STEERING_SMOOTHING)
    assert steering == pytest.approx(50 + (target - 50) * weight)


# --- FR-012: the steering scale -----------------------------------------------

@pytest.mark.parametrize("slope_degrees, offset, limit", [(90, 30, 100), (-90, -30, 0)])
def test_steering_is_limited_to_the_scale(slope_degrees, offset, limit):
    assert settled_command(dots(slope_degrees, offset)).steering == limit


def test_positive_steering_is_to_the_right():
    assert settled_command(dots(0, 3)).steering > 50
    assert settled_command(dots(0, -3)).steering < 50


def test_invalid_input_is_rejected():
    with pytest.raises(AttributeError):
        Controller().decide(None, 0.0, 0.0)
    with pytest.raises(ValueError):
        Command(math.nan, 0)


# --- Early left turns ---------------------------------------------------------
# A point needs the wheel angle atan(WHEELBASE * 2 * right / distance ** 2). The share
# is 0.7 of 13.63 degrees, so a left turn starts from 9.54 degrees.


def test_point_that_needs_most_of_the_left_lock_starts_the_turn():
    # distance ** 2 = 15 ** 2 + 6 ** 2 = 261, so atan(48 / 261) = 10.42 degrees.
    line = np.array([point(12, 0), point(15, -6)])
    assert _early_turn(line) == pytest.approx(-math.degrees(math.atan(48 / 261)))


@pytest.mark.parametrize("forward, right", [
    (15, 6),     # the mirrored point to the right
    (8, -4),     # 8.9 cm away, closer than CENTER_DISTANCE, needs 21.8 degrees
    (20, -18),   # 26.9 cm away, farther than EARLY_TURN_DISTANCE, needs 11.3 degrees
    (15, -5),    # atan(40 / 250) = 9.09 degrees, below the share
], ids=["right", "close", "far", "below share"])
def test_point_that_does_not_start_an_early_turn(forward, right):
    assert _early_turn(np.array([point(forward, right)])) == 0.0


def with_lane(detection, *centers):
    """The same detection with other lane points."""
    return replace(detection, lane=[LanePoint(point(*center), None, None) for center in centers])


@pytest.mark.parametrize("detection, degrees", [
    # The formula asks for 0 and the point (15, -6) for 10.42 to the left.
    (with_lane(dots(0, 0), (10, 0), (15, -6)), -math.degrees(math.atan(48 / 261))),
    # The formula asks for 0.3 * -60 = -18, which is stronger and stays.
    (with_lane(dots(-60, 0), (10, 0), (15, -6)), -18.0),
    # A point to the right leaves the formula as it is.
    (with_lane(dots(0, 0), (10, 0), (15, 6)), 0.0),
], ids=["early turn", "formula is stronger", "right"])
def test_early_turn_only_strengthens_a_left_command(detection, degrees):
    command = settled_command(detection)
    assert command.steering == pytest.approx(50 + degrees * 25 / 45, abs=0.01)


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
    controller = Controller(0, 0)
    detection = only_borders(lane=[(8, 2), (12, 2), (16, 2)])
    command = settled_command(detection, controller)
    assert controller.state is DrivingState.ALIGN
    assert command.steering == pytest.approx(50 + 6 * 25 / 45, abs=0.01)
    assert Controller(30, 80).decide(detection, 0.0, 0.0).speed == 30


def test_border_ahead_keeps_turning_to_the_side_of_the_last_turn():
    controller = Controller(0, 0)
    settled_command(dots(-20, -3), controller)
    command = controller.decide(only_borders(border_ahead=point(16, 0)), 20.0, 20.0)
    assert controller.state is DrivingState.ALIGN
    expected = 50 - config.SLOPE_GAIN * config.BLOCKED_SLOPE * 25 / 45
    assert command.steering == pytest.approx(expected, abs=0.01)


def test_nothing_visible_stops_and_keeps_the_steering():
    controller = Controller()
    controller.decide(SHORT_STRAIGHT, 0.0, 0.0)
    steering = controller.decide(dots(0, 1), 0.04, 0.04).steering
    command = controller.decide(NOTHING, 0.08, 0.08)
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
    """The blind time starts when the last line of any kind was seen."""
    controller = Controller(0, 0)
    settled_command(dots(60, 5), controller)
    controller.decide(only_borders(lane=[(8, 4), (12, 7)]), LATER + 2, LATER + 2)
    assert controller.state is DrivingState.ALIGN
    controller.decide(NOTHING, LATER + 2.2, LATER + 2.2)
    assert controller.state is DrivingState.FINISH_TURN
    controller.decide(NOTHING, LATER + 2.8, LATER + 2.8)
    assert controller.state is DrivingState.STOPPED


def test_turn_is_held_while_borders_are_seen_and_the_line_is_used_up():
    """In a wide turn the dashes leave the picture, but the outer borders stay."""
    controller = Controller(0, 0)
    turn = dots(-60, 0)  # the line ends 9.9 cm away, so nothing of it is left to follow
    settled_command(turn, controller)
    seen_at = LATER + 0.04
    held = controller.decide(turn, seen_at, seen_at).steering
    assert held < 50 - config.IN_TURN_STEERING
    borders = only_borders(lane=[(8, 4), (12, 7)])
    for after in (0.04, 0.2, config.BLIND_TURN_TIME - 0.01):
        command = controller.decide(borders, seen_at + after, seen_at + after)
        assert controller.state is DrivingState.FINISH_TURN, after
        assert command.steering == held
    after = seen_at + config.BLIND_TURN_TIME + 0.02
    command = controller.decide(borders, after, after)
    assert controller.state is DrivingState.ALIGN
    assert command.steering > held


def test_part_of_the_remembered_line_behind_the_car_is_ignored():
    """The line bends right. After driving on, its passed part would point left."""
    controller = Controller(100, 100)
    angles = np.radians(np.arange(0, 100, 10))
    middles = np.column_stack([5 + 15 * np.sin(angles), 15 - 15 * np.cos(angles)])
    for frame in range(10):
        controller.decide(dashed_line(middles), 0.04 * frame, 0.04 * frame)
    before = controller.decide(dashed_line(middles), 0.4, 0.4).steering
    commands = [controller.decide(NOTHING, moment, moment) for moment in (0.44, 0.52, 0.6, 0.68)]
    assert controller.state is DrivingState.FINISH_TURN
    assert before > 50
    assert min(command.steering for command in commands) > 50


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


def test_one_lane_point_without_a_blocking_border_gives_a_gentle_command():
    command = settled_command(only_borders(lane=[(10, 1)]))
    assert command.steering == pytest.approx(50 + config.CENTER_GAIN * 25 / 45, abs=0.01)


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
    blocked = only_borders(border_ahead=point(9, 0))
    for frame_index, detection in enumerate([blocked, blocked, blocked, NOTHING, NOTHING]):
        moment = frame_index / config.FRAME_RATE
        controller.decide(detection, moment, moment)
    assert controller.state is DrivingState.FINISH_TURN
