"""STD category 3: errors of the steering and of the speed."""

import math

import numpy as np
import pytest

import config
from car_model import CarState, move_car, real_speed, turn_per_cm, wheel_angle
from closed_loop import ClosedLoop
from commands import Command, tightest_radius
from std_tools import FakeTimeSimulator, inject, is_finite, with_offset
from track import load_track

STEP = config.SIMULATION_STEP
pytestmark = pytest.mark.unit


def path(commands, speed=None, speed_factor=1.0):
    """States of a car that starts along x, with one command for each step."""
    state = CarState(0.0, 0.0, 0.0, real_speed(20) if speed is None else speed)
    states = [state]
    for command in commands:
        state = move_car(state, command, STEP, speed_factor)
        states.append(state)
    return states


def test_neutral_steering_does_not_drift():
    """TC-OFF-001: With steering 50 the car stays exactly on a straight line for 10 s."""
    assert max(abs(state.position_y) for state in path([Command(50, 20)] * 1000)) == 0.0


@pytest.mark.parametrize("bias", [-5.0, -2.0, -1.0, 1.0, 2.0, 5.0])
def test_constant_bias_turns_the_car_by_the_model(bias):
    """TC-OFF-002: A constant steering bias gives the arc of the bicycle model."""
    simulator = inject(FakeTimeSimulator(load_track("4")), with_offset(steering=bias))
    start = simulator.state.heading
    simulator.send(Command(50, 20))
    distance, before = 0.0, simulator.state
    for number in range(1, 201):
        simulator.run_to(number * STEP)
        distance += math.hypot(simulator.state.position_x - before.position_x,
                               simulator.state.position_y - before.position_y)
        before = simulator.state
    turned = simulator.state.heading - start
    ideal = math.tan(math.radians(bias * config.DEGREES_PER_STEERING_UNIT)) / config.WHEELBASE
    grip = turn_per_cm(50 + bias, simulator.state.speed) / ideal
    assert turned * bias > 0
    assert 0.8 < grip <= 1.0
    assert ideal * grip == pytest.approx(turned / distance, rel=0.05)


def test_random_bias_without_a_mean_stays_small():
    """TC-OFF-003: Random steering errors around zero bend a 1 m run by less than 10 cm."""
    def noisy_path(seed):
        errors = np.random.default_rng(seed).normal(0.0, 2.0, 300)
        return path([Command(50 + error, 20) for error in errors])

    for seed in range(5):
        states = noisy_path(seed)
        assert max(abs(state.position_y) for state in states) < 10.0
        assert states == noisy_path(seed)


@pytest.mark.parametrize("factor", [0.5, 0.8, 1.0, 1.2, 1.5])
def test_speed_error_scales_the_real_speed(factor):
    """TC-OFF-004: A slower or faster car settles at the scaled speed."""
    last = path([Command(50, 20)] * 500, 0.0, factor)[-1]
    assert last.speed == pytest.approx(factor * real_speed(20), rel=0.001)


def test_speed_table_is_monotonic_and_matches_the_measurements():
    """TC-OFF-005: More speed command never means less speed. 20 gives 33 and 100 gives 95."""
    speeds = [real_speed(command) for command in np.linspace(0, 100, 401)]
    assert (np.diff(speeds) > 0).all()
    assert (speeds[0], real_speed(20), speeds[-1]) == (0.0, 33.0, 95.0)


@pytest.mark.parametrize("command", [1, 5, 10, 14])
def test_simulator_has_no_stall_at_low_speed(command):
    """TC-OFF-006: Records that low commands move the simulated car, in proportion.

    The real motor almost stalls at 15, so results below 20 say little about the car.
    """
    last = path([Command(50, command)] * 300, 0.0)[-1]
    assert last.speed == pytest.approx(command * 17.0 / 15.0, rel=0.01)


@pytest.mark.parametrize("bias", [5, 50])
def test_left_and_right_differ_as_measured(bias):
    """TC-OFF-007: Full left is wider than full right. A small angle is within 10 percent."""
    commands = [Command(50 - bias, 20)] * 100, [Command(50 + bias, 20)] * 100
    left, right = (abs(path(side)[-1].heading) for side in commands)
    if bias == 50:
        expected = (tightest_radius(False, 30.0) / tightest_radius(True, 31.7))
        assert left / right == pytest.approx(expected * 0.96 / 0.91, rel=0.03)
    else:
        assert left / right == pytest.approx(1.0, abs=0.10)


@pytest.mark.parametrize("steering, end", [(42.0, 0), (25.0, 0), (61.0, 100), (75.0, 100)])
def test_wheels_saturate_beyond_their_reach(steering, end):
    """TC-OFF-008: Below 42.1 and above 60.8 more steering changes nothing."""
    assert wheel_angle(steering) == wheel_angle(end)
    assert path([Command(steering, 20)] * 100) == path([Command(end, 20)] * 100)
    reach = -14.1 if end == 0 else 19.5
    assert math.degrees(wheel_angle(steering)) == pytest.approx(reach, abs=0.1)


@pytest.mark.parametrize("bias, scale", [(0.5, 0.8), (0.5, 1.2), (-1.0, 0.8), (-1.0, 1.2)])
def test_combined_offset_drift_on_a_long_straight(bias, scale):
    """TC-OFF-009: Steering and speed errors together give the arc of the model over 3 s."""
    states = path([Command(50 + bias, 20)] * 300, scale * real_speed(20), scale)
    assert all(is_finite(state) for state in states)
    driven = sum(state.speed for state in states[1:]) * STEP
    curvature = turn_per_cm(50 + bias, states[-1].speed)
    expected = (1 - math.cos(curvature * driven)) / curvature
    assert states[-1].position_y == pytest.approx(expected, rel=0.03)


@pytest.mark.slow
@pytest.mark.integration
@pytest.mark.parametrize("bias, scale", [(-1, 1.0), (1, 1.0), (0, 0.8), (0, 1.2)])
def test_controller_corrects_offsets_it_does_not_know(bias, scale):
    """TC-OFF-010: The program still drives a clean lap on the long white board."""
    loop = ClosedLoop(load_track("white"))
    inject(loop.simulator, with_offset(bias, scale))
    loop.run_until(lambda loop: loop.distance >= loop.track.lap_length, 60.0)
    assert loop.distance >= loop.track.lap_length
    assert loop.simulator.left_lane_count == 0, (
        f"left the lane {loop.simulator.left_lane_count} times, with up to "
        f"{max(step.wheels_outside for step in loop.steps)} wheels")
