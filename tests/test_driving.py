"""Acceptance criteria of the SRS, checked by driving the simulated car."""

import numpy as np
import pytest

import config
import simulator as simulator_module
from closed_loop import ClosedLoop, gray_picture, true_turns
from controller import DrivingState
from track import load_track

BOARDS = ["1", "2", "4", "white"]
LAP_TIME_LIMIT = 18.0
# The camera sees the straight before the car has left a turn, so it may speed up.
TURN_EXIT = 6.0


def drive_a_lap(board, **speeds):
    """One drive of a full lap and on to the first turn of the second lap."""
    loop = ClosedLoop(load_track(board), **speeds)
    return loop.run_until(
        lambda loop: loop.distance >= loop.track.lap_length
        and loop.controller.lap_tracker.lap_count >= 1
        and loop.steps[-1].remembered_distance is not None,
        LAP_TIME_LIMIT)


@pytest.fixture(scope="module", params=BOARDS)
def lap_drive(request):
    return drive_a_lap(request.param)


# The default speeds are equal, so changing the speed is checked with a faster straight.
FAST_STRAIGHT = 40.0


@pytest.fixture(scope="module", params=BOARDS)
def fast_lap_drive(request):
    return drive_a_lap(request.param, straight_speed=FAST_STRAIGHT)


def commands_in_effect(loop, turn_start):
    """The last step whose command reached the car before the car reached a place."""
    times = [step.captured_at for step in loop.steps]
    distances = [step.distance for step in loop.steps]
    before = [step for step in loop.steps
              if np.interp(step.effect_time, times, distances) < turn_start]
    return before[-1]


def steps_in_turns(loop):
    turns = true_turns(loop.track)
    lap = loop.track.lap_length
    return [step for step in loop.steps
            if any(start <= step.distance % lap <= end - TURN_EXIT
                   for start, end, degrees in turns)]


# --- FR-007, FR-008, FR-014: one lap with the same settings on every board ----

# The rule of FR-008: at most two wheels outside, for up to about one second.
WHEELS_OUTSIDE_MAX = 2
SECONDS_OUTSIDE_MAX = 1.2


def longest_time_outside(steps):
    longest = current = 0
    for step in steps:
        current = current + 1 if step.wheels_outside else 0
        longest = max(longest, current)
    return longest / config.FRAME_RATE


def assert_only_short_exits(loop):
    assert max(step.wheels_outside for step in loop.steps) <= WHEELS_OUTSIDE_MAX
    assert longest_time_outside(loop.steps) <= SECONDS_OUTSIDE_MAX
    assert loop.steps[-1].wheels_outside == 0


def test_full_lap_with_only_short_exits(lap_drive):
    assert_only_short_exits(lap_drive)
    assert lap_drive.distance >= lap_drive.track.lap_length


def test_lap_has_left_and_right_turns(lap_drive):
    directions = {degrees > 0 for start, end, degrees in true_turns(lap_drive.track)}
    # The bend to the left on the long white board is too gentle to count as a turn.
    assert directions == ({True} if lap_drive.track.name == "white" else {True, False})
    assert min(step.steering for step in lap_drive.steps) < config.STEERING_CENTER - 5
    assert max(step.steering for step in lap_drive.steps) > config.STEERING_CENTER + 5


SPEED_UP_ROOM = 10.0  # cm, a few frames at turn speed


# --- FR-012: the steering scale -----------------------------------------------

def test_steering_stays_on_the_scale(lap_drive):
    assert all(0 <= step.steering <= 100 for step in lap_drive.steps)


# --- FR-017: laps -------------------------------------------------------------

def test_tracker_counts_the_lap_from_the_first_turn(lap_drive):
    tracker = lap_drive.controller.lap_tracker
    assert tracker.lap_count == 1
    # The car needs about as long for a lap as the run without the first straight.
    assert 0 < tracker.lap_times[0] < lap_drive.steps[-1].captured_at


# --- FR-018: speed ------------------------------------------------------------

def test_straights_are_faster_than_turns(fast_lap_drive):
    in_turns = steps_in_turns(fast_lap_drive)
    on_straights = [step for step in fast_lap_drive.steps if step not in in_turns]
    assert max(step.speed for step in on_straights) == FAST_STRAIGHT
    assert (np.mean([step.speed for step in on_straights])
            > np.mean([step.speed for step in in_turns]))


def test_speed_drops_before_every_turn(fast_lap_drive):
    too_fast = {}
    for start, end, degrees in true_turns(fast_lap_drive.track):
        step = commands_in_effect(fast_lap_drive, start)
        if step.speed != config.TURN_SPEED:
            too_fast[start] = step.speed
    assert too_fast == {}, f"turn start in cm: speed command when the car got there {too_fast}"


def test_every_turn_is_slower_than_the_straight_before_it(fast_lap_drive):
    """The acceptance criterion of FR-018, turn by turn in the first lap.

    The car speeds up only while the next turn is farther than the braking distance,
    so a straight has to be longer than that by some room for speeding up.
    """
    no_faster_straight = {}
    previous_end = 0.0
    for start, end, degrees in true_turns(fast_lap_drive.track):
        fastest = max(step.speed for step in fast_lap_drive.steps
                      if previous_end <= step.distance < start)
        is_long = start - previous_end > config.BRAKING_DISTANCE + SPEED_UP_ROOM
        if is_long and fastest <= commands_in_effect(fast_lap_drive, start).speed:
            no_faster_straight[start] = start - previous_end
        previous_end = end
    assert no_faster_straight == {}, (
        f"turn start in cm: length of a straight that was never faster {no_faster_straight}")


# --- FR-020: track memory -----------------------------------------------------

def changes_of_side(directions):
    return [side for index, side in enumerate(directions)
            if index == 0 or side != directions[index - 1]]


def test_turns_of_the_first_lap_are_remembered(lap_drive):
    remembered = [turn.direction for turn in lap_drive.controller.lap_tracker.remembered_turns]
    expected = ["right" if degrees > 0 else "left"
                for start, end, degrees in true_turns(lap_drive.track)]
    # Two bends with a very short straight between them may count as one turn, so
    # only the changes of side are compared here.
    assert changes_of_side(remembered) == changes_of_side(expected)


def test_distance_to_a_turn_is_known_only_from_the_second_lap(lap_drive):
    distances = [step.remembered_distance for step in lap_drive.steps]
    first_known = next(index for index, distance in enumerate(distances) if distance is not None)
    first_turn_start = true_turns(lap_drive.track)[0][0]
    # The second lap begins where the first turn comes again.
    assert lap_drive.steps[first_known].distance > lap_drive.track.lap_length
    assert lap_drive.steps[first_known].distance < lap_drive.track.lap_length + first_turn_start + 30
    assert distances[first_known] >= 0


# --- FR-015: recovery by the border lines -------------------------------------

def test_missing_dashes_on_a_straight_are_bridged_by_the_borders():
    track = load_track("4")
    track.dashes = [dash for dash in track.dashes if dash[1] < 10 or dash[0] > 45]
    loop = ClosedLoop(track).run_to_distance(58, 5.0)

    states = [step.state for step in loop.steps]
    assert DrivingState.ALIGN in states
    after_align = states[states.index(DrivingState.ALIGN):]
    assert DrivingState.FOLLOW in after_align
    assert states[-1] is DrivingState.FOLLOW
    assert DrivingState.STOPPED not in states
    assert loop.simulator.left_lane_count == 0


def test_lap_without_any_dashes_stays_in_the_lane():
    track = load_track("2")
    track.dashes = []
    loop = ClosedLoop(track).run_until(
        lambda loop: loop.simulator.lap_count >= 1 or loop.simulator.left_lane_count > 0,
        LAP_TIME_LIMIT)
    reached = f"reached {loop.distance:.0f} of {track.lap_length:.0f} cm"
    assert loop.simulator.left_lane_count == 0, reached
    assert loop.simulator.lap_count == 1, reached


# --- FR-016: the line is lost in a turn ---------------------------------------

BEFORE_HALF_TURN = 85.0  # board 2 turns half a circle from about 106 to 130 cm


def test_dashes_covered_in_the_middle_of_a_turn():
    track = load_track("2")
    track.dashes = [dash for dash in track.dashes if dash[1] < 112 or dash[0] > 124]
    loop = ClosedLoop(track, BEFORE_HALF_TURN).run_to_distance(150, 6.0)
    assert loop.distance >= 150
    assert_only_short_exits(loop)
    assert loop.steps[-1].state is DrivingState.FOLLOW


def gray_from(distance, duration):
    """Replaces the picture for some time, once the car is at a distance."""
    began = []

    def change_image(loop, image):
        captured_at = loop.now
        if not began and loop.distance >= distance:
            began.append(captured_at)
        if began and captured_at - began[0] < duration - 1e-9:
            return gray_picture(image)
        return image

    return change_image, began


def drive_blind(start_distance, blank_at, duration, end_distance, time_limit):
    change_image, began = gray_from(blank_at, duration)
    loop = ClosedLoop(load_track("2"), start_distance, change_image=change_image)
    loop.run_to_distance(end_distance, time_limit)
    assert began, "the car never reached the place where the picture is replaced"
    blind = [step for step in loop.steps if 0 <= step.captured_at - began[0] < duration - 1e-9]
    return loop, began[0], blind


@pytest.mark.parametrize("blank_at", [110.0, 115.0, 120.0])
def test_short_blindness_in_a_turn_finishes_the_turn(blank_at):
    loop, began, blind = drive_blind(BEFORE_HALF_TURN, blank_at, 0.4, 150, 6.0)
    assert blind[0].state is DrivingState.FINISH_TURN
    assert blind[0].speed == config.TURN_SPEED
    assert_only_short_exits(loop)
    assert loop.distance >= 150
    assert loop.steps[-1].state is DrivingState.FOLLOW


def test_long_blindness_in_a_turn_stops_the_car():
    loop, began, blind = drive_blind(BEFORE_HALF_TURN, 115.0, 100.0, 1000, 4.0)
    late = [step for step in blind if step.captured_at - began > config.FINISH_TURN_TIME]
    assert len(late) > 10
    assert all(step.speed == 0 and step.state is DrivingState.STOPPED for step in late)
    first_stop = next(index for index, step in enumerate(blind) if step.speed == 0)
    assert all(step.speed == 0 for step in blind[first_stop:])
    assert loop.simulator.state.speed == pytest.approx(0.0, abs=0.1)


# --- FR-029: nothing to see on a straight -------------------------------------

def test_no_lines_on_a_straight_stops_at_once_and_drives_again():
    loop, began, blind = drive_blind(0.0, 15.0, 0.6, 45, 5.0)
    assert [step.speed for step in blind] == [0] * len(blind)
    assert all(step.state is DrivingState.STOPPED for step in blind)
    after = [step for step in loop.steps if step.captured_at >= began + 0.6]
    assert after and all(step.speed > 0 for step in after)
    assert loop.distance >= 45
    assert loop.simulator.left_lane_count == 0


# --- FR-019: turn speed setting -----------------------------------------------

def test_other_turn_speed_is_used_in_turns():
    loop = ClosedLoop(load_track("2"), 30.0, turn_speed=35.0).run_to_distance(75, 5.0)
    in_turn = steps_in_turns(loop)
    assert len(in_turn) > 5
    assert {step.speed for step in in_turn} == {35.0}
    assert {step.speed for step in loop.steps} <= {35.0, config.STRAIGHT_SPEED}
    assert loop.simulator.left_lane_count == 0


# --- Robustness: a car that is faster than the controller believes ------------

def test_faster_car_still_drives_half_a_lap(monkeypatch):
    real_move_car = simulator_module.move_car

    def fast_move_car(state, command, duration):
        with monkeypatch.context() as patch:
            patch.setattr(config, "REAL_SPEEDS", tuple(
                (command_speed, 1.3 * speed) for command_speed, speed in config.REAL_SPEEDS))
            return real_move_car(state, command, duration)

    monkeypatch.setattr(simulator_module, "move_car", fast_move_car)
    track = load_track("2")
    loop = ClosedLoop(track).run_to_distance(track.lap_length / 2, 10.0)
    assert loop.distance >= track.lap_length / 2
    assert loop.simulator.left_lane_count == 0
