import math

import numpy as np
import pytest

import config
import planner
from camera_motion import MeasuredMotion
from car_model import CarState, MotionEstimate, move_car, real_speed, turn_per_cm
from commands import STOP, Command
from local_map import LocalMap
from simulator import Simulator
from track import load_track

COMMAND = Command(70, 50)


def drive(state, command, seconds):
    for step_number in range(round(seconds / config.SIMULATION_STEP)):
        state = move_car(state, command, config.SIMULATION_STEP)
    return state


def position(state):
    return np.array([state.position_x, state.position_y])


def estimate_after(seconds):
    estimate = MotionEstimate()
    estimate.advance_to(0.0)
    estimate.add_command(0.0, COMMAND)
    estimate.advance_to(seconds)
    return estimate


@pytest.mark.parametrize("heading", [0.0, 0.7, 3.5, -2.0])
def test_to_car_is_the_inverse_of_to_board(heading):
    state = CarState(12.0, 34.0, heading)
    points = np.array([(0.0, 0.0), (10.0, -4.0), (-3.0, 7.5)])
    assert state.to_car(state.to_board(points)) == pytest.approx(points)
    assert state.to_board(state.to_car(points)) == pytest.approx(points)


def test_to_car_gives_forward_and_right():
    # Heading down the board (y points down), so board +x is on the left of the car.
    state = CarState(0.0, 0.0, np.pi / 2)
    assert state.to_car([(1.0, 2.0)]) == pytest.approx(np.array([(2.0, -1.0)]))


def test_estimate_matches_move_car_after_the_command_delay():
    estimate = estimate_after(1.0)
    expected = drive(CarState(0, 0, 0), COMMAND, 1.0 - config.COMMAND_DELAY)
    assert position(estimate.state) == pytest.approx(position(expected), abs=0.3)
    assert estimate.state.heading == pytest.approx(expected.heading, abs=0.05)
    assert estimate.state.speed == pytest.approx(expected.speed, abs=0.3)


def test_estimate_does_not_move_before_the_command_arrives():
    estimate = estimate_after(config.COMMAND_DELAY - 0.01)
    assert estimate.state == CarState(0, 0, 0)


def test_estimate_agrees_with_the_simulator(fake_clock):
    simulator = Simulator(load_track("4"), clock=fake_clock)
    start = simulator.state
    simulator.send(COMMAND)
    simulator.advance_to(0.8)
    estimate = estimate_after(0.8)
    moved_in_simulator = start.to_car([position(simulator.state)])[0]
    assert position(estimate.state) == pytest.approx(moved_in_simulator, abs=0.3)


def test_stop_command_ends_the_movement():
    estimate = estimate_after(1.0)
    estimate.add_command(1.0, STOP)
    assert estimate.advance_to(3.0).speed == pytest.approx(0.0, abs=0.01)


def test_state_at_returns_the_past_state():
    estimate = estimate_after(0.5)
    past = estimate.state
    estimate.advance_to(1.0)
    found = estimate.state_at(0.5)
    assert position(found) == pytest.approx(position(past), abs=0.3)
    assert np.linalg.norm(position(estimate.state) - position(found)) > 5


def test_state_at_outside_the_known_time():
    estimate = MotionEstimate()
    assert estimate.state_at(3.0) == CarState(0, 0, 0)
    estimate = estimate_after(5.0)
    assert estimate.state_at(100.0) == estimate.state
    # Only the last two seconds are kept, so an older time gives the oldest state.
    oldest = estimate.state_at(0.0)
    assert oldest == estimate.state_at(2.9)
    assert oldest != estimate.state_at(3.5)


def test_advancing_to_the_same_or_an_earlier_time_changes_nothing():
    estimate = estimate_after(1.0)
    state = estimate.state
    assert estimate.advance_to(1.0) == state
    assert estimate.advance_to(0.5) == state


# --- FR-036: the measurements of the real car ----------------------------------

@pytest.mark.parametrize("command, measured", [(20, 33), (60, 73), (100, 95)])
def test_real_speed_equals_the_measurements(command, measured):
    assert real_speed(command) == pytest.approx(measured)


@pytest.mark.parametrize("steering, measured", [(0, 31.7), (50, 33), (100, 30)])
def test_speed_in_a_full_turn_equals_the_measurements(steering, measured):
    state = drive(CarState(0, 0, 0), Command(steering, 20), 4.0)
    assert state.speed == pytest.approx(measured, abs=0.1)


@pytest.mark.parametrize("steering, speed, measured", [
    (0, 26, 16.0), (0, 76, 22.5), (100, 21, 11.5), (100, 70, 17.0),
])
def test_full_turn_has_the_measured_radius_in_the_middle_of_the_car(steering, speed, measured):
    rear_axle_radius = 1 / abs(turn_per_cm(steering, speed))
    assert math.hypot(rear_axle_radius, config.WHEELBASE / 2) == pytest.approx(measured, abs=0.1)


# --- correcting the estimate by the camera --------------------------------------

def measurement(start, end, turn=0.0, speed=None):
    speed_time = None if speed is None else (start + end) / 2
    return MeasuredMotion(start, end, turn, speed, speed_time)


def test_speed_factor_makes_the_car_faster():
    command = Command(50, 20)
    state = CarState(0, 0, 0)
    for step_number in range(400):
        state = move_car(state, command, config.SIMULATION_STEP, speed_factor=1.3)
    assert state.speed == pytest.approx(1.3 * real_speed(20), abs=0.1)


def test_correct_replaces_the_past_and_replays_later_commands():
    straight, right = Command(50, 20), Command(75, 20)
    estimate, plain = MotionEstimate(), MotionEstimate()
    for motion in (estimate, plain):
        motion.advance_to(0.0)
        motion.add_command(0.0, straight)
        motion.advance_to(1.0)
        motion.add_command(1.0, right)
        motion.advance_to(1.3)
    past = [estimate.state_at(moment) for moment in (0.5, 0.7, 0.79)]
    start_state = estimate.state_at(0.8)

    estimate.correct(measurement(0.8, 0.9, turn=0.3))

    assert [estimate.state_at(moment) for moment in (0.5, 0.7, 0.79)] == past
    # The turn that the later command makes is added to the measured one.
    assert estimate.state.heading == pytest.approx(plain.state.heading + 0.3, abs=0.02)
    assert estimate.state.speed == pytest.approx(plain.state.speed, abs=0.3)
    # Everything after the measurement is turned around the place where it started.
    start = position(start_state)
    cosine, sine = math.cos(0.3), math.sin(0.3)
    offset = position(plain.state) - start
    turned = start + np.array([[cosine, -sine], [sine, cosine]]) @ offset
    assert position(estimate.state) == pytest.approx(turned, abs=0.6)
    # The estimate is still at the present time.
    before = estimate.state
    assert estimate.advance_to(1.3) == before
    assert estimate.advance_to(1.4) != before


@pytest.mark.parametrize("start", [-1.0, 0.5])
def test_correct_ignores_a_measurement_older_than_the_history(start):
    estimate = estimate_after(5.0)
    state, past = estimate.state, estimate.state_at(4.0)
    estimate.correct(measurement(start, start + 0.1, turn=1.0, speed=80.0))
    assert estimate.state == state
    assert estimate.state_at(4.0) == past
    assert estimate.speed_factor == 1.0


def test_correct_before_any_movement_does_nothing():
    estimate = MotionEstimate()
    estimate.correct(measurement(0.0, 0.1, turn=1.0, speed=50.0))
    assert estimate.state == CarState(0, 0, 0)
    assert estimate.speed_factor == 1.0


@pytest.mark.parametrize("true_factor", [0.7, 1.3])
def test_estimate_learns_the_speed_of_the_real_car(true_factor):
    command, frame, span = Command(50, 20), 1 / config.FRAME_RATE, 0.133
    estimate, truth = MotionEstimate(), [(0.0, CarState(0, 0, 0))]
    estimate.advance_to(0.0)
    estimate.add_command(0.0, command)
    for number in range(1, 200):
        now = number * frame
        moment, state = truth[-1]
        while moment < now - 1e-9:
            if moment >= config.COMMAND_DELAY:
                state = move_car(state, command, config.SIMULATION_STEP / 2, true_factor)
            moment += config.SIMULATION_STEP / 2
            truth.append((moment, state))
        estimate.advance_to(now)
        captured = now - config.VIDEO_DELAY
        if captured - span > 0.1:
            times, states = zip(*truth)
            covered = np.interp([captured - span, captured], times,
                                [state.position_x for state in states])
            estimate.correct(MeasuredMotion(captured - frame, captured, 0.0,
                                            (covered[1] - covered[0]) / span,
                                            captured - span / 2))
    assert estimate.speed_factor == pytest.approx(true_factor, abs=0.07)
    assert estimate.state.speed == pytest.approx(true_factor * real_speed(20), abs=1.5)


@pytest.mark.parametrize("speed, limit", [
    (500.0, config.SPEED_FACTOR_MAX), (0.0, config.SPEED_FACTOR_MIN),
])
def test_speed_factor_stays_inside_its_limits(speed, limit):
    estimate = estimate_after(1.0)
    for number in range(200):
        now = 1.0 + 0.05 * number
        estimate.advance_to(now)
        estimate.correct(measurement(now - 0.1, now - 0.05, speed=speed))
        assert config.SPEED_FACTOR_MIN <= estimate.speed_factor <= config.SPEED_FACTOR_MAX
        assert estimate.state.speed >= 0.0
    assert estimate.speed_factor == pytest.approx(limit)


def test_standing_car_does_not_change_the_speed_factor():
    estimate = MotionEstimate()
    estimate.advance_to(0.0)
    estimate.advance_to(1.0)
    estimate.correct(measurement(0.8, 0.9, speed=20.0))
    assert estimate.speed_factor == 1.0


def test_planner_uses_the_speed_factor(monkeypatch):
    targets = []
    real_drives = planner._simulate_drives

    def recording_drives(speed, target_speed):
        targets.append(target_speed)
        return real_drives(speed, target_speed)

    monkeypatch.setattr(planner, "_simulate_drives", recording_drives)
    for factor in (1.0, 1.5):
        planner.Planner().plan(LocalMap(), CarState(0, 0, 0), 20, factor)
    assert targets == pytest.approx([real_speed(20), 1.5 * real_speed(20)])
