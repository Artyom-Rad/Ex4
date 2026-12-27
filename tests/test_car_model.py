import math

import numpy as np
import pytest

import config
from car_model import CarState, MotionEstimate, move_car, real_speed, turn_per_cm
from commands import STOP, Command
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

@pytest.mark.parametrize("command, measured", [(20, 30), (60, 73), (100, 95)])
def test_real_speed_equals_the_measurements(command, measured):
    assert real_speed(command) == pytest.approx(measured)


@pytest.mark.parametrize("steering, measured", [(0, 26), (50, 30), (100, 21)])
def test_speed_in_a_full_turn_equals_the_measurements(steering, measured):
    state = drive(CarState(0, 0, 0), Command(steering, 20), 4.0)
    assert state.speed == pytest.approx(measured, abs=0.01)


@pytest.mark.parametrize("steering, speed, measured", [
    (0, 26, 16.0), (0, 76, 22.5), (100, 21, 11.5), (100, 70, 17.0),
])
def test_full_turn_has_the_measured_radius_in_the_middle_of_the_car(steering, speed, measured):
    rear_axle_radius = 1 / abs(turn_per_cm(steering, speed))
    assert math.hypot(rear_axle_radius, config.WHEELBASE / 2) == pytest.approx(measured, abs=0.01)
