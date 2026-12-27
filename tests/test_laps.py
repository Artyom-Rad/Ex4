"""LapTracker, fed with a car that moves exactly along the dashed line."""

import numpy as np
import pytest

from car_model import CarState
from closed_loop import true_turns
from laps import LapTracker
from track import load_track

SPEED = 25.0  # cm per second
STEP = 0.5  # cm


def states_along(track, distance_to_drive):
    """(time, distance, state) along the dashed line, with a heading that never jumps."""
    distances = np.arange(0.0, distance_to_drive, STEP)
    headings = np.unwrap([track.heading_at(distance) for distance in distances])
    for distance, (position_x, position_y), heading in zip(
            distances, track.points_at(distances), headings):
        yield distance / SPEED, distance, CarState(position_x, position_y, heading)


def tracked(track, laps):
    tracker = LapTracker()
    for moment, distance, state in states_along(track, laps * track.lap_length):
        tracker.update(moment, state)
    return tracker


@pytest.fixture(scope="module", params=["2", "4"])
def run(request):
    """Two and a half laps, with the remembered distance at every step."""
    track = load_track(request.param)
    tracker, remembered = LapTracker(), []
    for moment, distance, state in states_along(track, 2.5 * track.lap_length):
        tracker.update(moment, state)
        remembered.append((distance, tracker.distance_to_remembered_turn()))
    return track, tracker, remembered


def test_laps_are_measured_from_the_first_turn(run):
    track, tracker, remembered = run
    assert tracker.lap_count == 2
    assert tracker.lap_times == pytest.approx([track.lap_length / SPEED] * 2, abs=0.2)


def test_turns_are_remembered_in_order_and_direction(run):
    track, tracker, remembered = run
    directions = [turn.direction for turn in tracker.remembered_turns]
    assert directions == ["right", "right", "left", "left", "right", "right"]
    assert [turn.lap for turn in tracker.remembered_turns] == [1] * 6


def test_remembered_turns_match_the_turns_of_the_track(run):
    track, tracker, remembered = run
    first_start = tracker.remembered_turns[0].start_distance
    assert first_start == pytest.approx(true_turns(track)[0][0], abs=8)
    for turn, (start, end, degrees) in zip(tracker.remembered_turns, true_turns(track)):
        from_first_turn = start - true_turns(track)[0][0]
        assert turn.start_distance - first_start == pytest.approx(from_first_turn, abs=12)
        assert turn.degrees == pytest.approx(degrees, abs=30)
        assert turn.end_distance > turn.start_distance
        assert turn.end_time > turn.start_time


def test_distance_to_a_turn_is_known_from_the_second_lap(run):
    track, tracker, remembered = run
    first_turn = true_turns(track)[0][0]
    before = [ahead for distance, ahead in remembered if distance < track.lap_length]
    assert before == [None] * len(before)
    known = [(distance, ahead) for distance, ahead in remembered if ahead is not None]
    assert known[0][0] == pytest.approx(track.lap_length + first_turn, abs=8)
    assert all(ahead >= 0 for distance, ahead in known)


def test_distance_to_a_turn_shrinks_while_driving_toward_it(run):
    track, tracker, remembered = run
    # The straight between the first two turns of the second lap.
    end_of_first, start_of_second = true_turns(track)[0][1], true_turns(track)[1][0]
    ahead = [value for distance, value in remembered
             if end_of_first + 10 < distance - track.lap_length < start_of_second - 10]
    assert len(ahead) > 10
    assert np.diff(ahead) == pytest.approx([-STEP] * (len(ahead) - 1), abs=0.05)


def test_new_tracker_knows_nothing():
    tracker = LapTracker()
    assert (tracker.lap_count, tracker.turns, tracker.lap_times) == (0, [], [])
    assert tracker.distance_to_remembered_turn() is None


def test_straight_driving_has_no_turns():
    tracker = LapTracker()
    for step_number in range(200):
        tracker.update(step_number, CarState(step_number * STEP, 0.0, 0.0))
    assert tracker.turns == []


def turn_of(degrees):
    """A tracker after a straight and then a bend of this size over 12 cm."""
    tracker = LapTracker()
    headings = [0.0] * 20 + list(np.radians(np.linspace(0, degrees, 24)))
    for step_number, heading in enumerate(headings):
        tracker.update(step_number, CarState(step_number * STEP, 0.0, heading))
    return tracker


@pytest.mark.parametrize("degrees, direction", [(90, "right"), (-90, "left")])
def test_turn_is_kept_while_it_is_still_going_on(degrees, direction):
    turns = turn_of(degrees).turns
    assert [turn.direction for turn in turns] == [direction]
    assert turns[0].degrees == pytest.approx(degrees, abs=1)


def test_small_correction_is_not_a_turn():
    assert turn_of(25).turns == []


def test_first_turn_is_announced_again_on_the_last_straight(run):
    track, tracker, remembered = run
    first_turn = true_turns(track)[0][0]
    position = track.lap_length * 2 + first_turn - 30
    ahead = next(value for distance, value in remembered if distance >= position)
    assert ahead == pytest.approx(30, abs=10)


def drive(headings):
    tracker = LapTracker()
    for step_number, heading in enumerate(np.radians(headings)):
        tracker.update(step_number, CarState(step_number * STEP, 0.0, heading))
    return tracker


def test_correction_on_a_straight_does_not_start_or_end_a_lap():
    straight, wobble = np.zeros(40), 20 * np.sin(np.linspace(0, np.pi, 40))
    circle = np.linspace(0, 360, 150)
    headings = np.concatenate([straight, wobble, straight, circle, 360 + straight,
                               360 + wobble, 360 + straight])
    tracker = drive(headings)
    assert tracker.lap_count == 0
    assert len(tracker.turns) == 1


def test_turn_with_a_short_straight_spot_is_one_turn():
    headings = np.concatenate([np.zeros(20), np.linspace(0, 60, 24), np.full(16, 60.0),
                               np.linspace(60, 120, 24), np.full(30, 120.0)])
    tracker = drive(headings)
    assert [turn.direction for turn in tracker.turns] == ["right"]
    assert tracker.turns[0].degrees == pytest.approx(120, abs=5)


def test_memory_use_is_noted_for_the_next_turn_only():
    tracker = LapTracker()
    headings = np.concatenate([np.zeros(20), np.linspace(0, 60, 24), np.full(40, 60.0),
                               np.linspace(60, 120, 24), np.full(20, 120.0)])
    tracker.note_memory_use()
    for step_number, heading in enumerate(np.radians(headings)):
        tracker.update(step_number, CarState(step_number * STEP, 0.0, heading))
    assert [turn.slowed_by_memory for turn in tracker.turns] == [True, False]
