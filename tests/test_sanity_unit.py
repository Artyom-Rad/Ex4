"""STD category 1: unit and sanity tests of the simulator, and the race requirement."""

import math
import threading
import time

import numpy as np
import pytest

import config
from car_model import CarState, move_car, real_speed
from closed_loop import ClosedLoop
from commands import STOP, Command, tightest_radius
from controller import Controller
from detection import LineDetector
from pipeline import Pipeline
from simulator import Simulator
from std_tools import BOARDS, FakeTimeSimulator, is_finite
from track import load_track

RACE_LIMIT = 60.0
pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def track():
    return load_track("4")


def drive(state, command, seconds, step):
    for _number in range(round(seconds / step)):
        state = move_car(state, command, step)
    return state


def test_clean_initialization(track):
    """TC-UNIT-001: A new simulator stands still, with empty counters and queues."""
    simulator = FakeTimeSimulator(track)
    assert simulator.state.speed == 0
    assert is_finite(simulator.state)
    assert (simulator.lap_count, simulator.left_lane_count, simulator.waiting_commands) == (0, 0, 0)
    assert simulator.take_picture().shape == (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3)


def test_new_simulator_repeats_the_first_one(track):
    """TC-UNIT-002: Building the simulator again resets state and random numbers."""
    used, pictures = FakeTimeSimulator(track), []
    pictures.append(used.take_picture())
    used.send(Command(60, 40))
    used.run_to(1.0)
    fresh = FakeTimeSimulator(track)
    pictures.append(fresh.take_picture())
    assert fresh.state != used.state
    assert np.array_equal(*pictures)


def test_seed_controls_the_picture(track, monkeypatch):
    """TC-UNIT-003: Another noise seed changes the picture, and the old seed restores it."""
    first = FakeTimeSimulator(track).take_picture()
    monkeypatch.setattr(config, "NOISE_SEED", config.NOISE_SEED + 1)
    assert not np.array_equal(first, FakeTimeSimulator(track).take_picture())
    monkeypatch.undo()
    assert np.array_equal(first, FakeTimeSimulator(track).take_picture())


def test_graceful_shutdown(track):
    """TC-UNIT-004: A running simulation ends quickly, without threads, and with a stop."""
    simulator, sent = Simulator(track), []
    real_send = simulator.send
    simulator.send = lambda command: (sent.append(command), real_send(command))
    threads_before = set(threading.enumerate())
    pipeline = Pipeline(simulator, LineDetector().detect, Controller().decide, simulator,
                        lambda frame: None)
    pipeline.start()
    time.sleep(0.5)
    began = time.perf_counter()
    pipeline.stop()
    assert time.perf_counter() - began < 2.0
    assert set(threading.enumerate()) <= threads_before
    assert pipeline.error is None
    assert sent[-1] == STOP


def test_idle_car_stays_in_place(track):
    """TC-UNIT-005: Ten seconds of stop commands do not move the car at all."""
    simulator = FakeTimeSimulator(track)
    start = simulator.state
    for second in range(1, 11):
        simulator.send(STOP)
        simulator.run_to(float(second))
    assert simulator.state == start


def test_straight_kinematics():
    """TC-UNIT-006: Neutral steering covers speed times time, along the heading."""
    speed = real_speed(20)
    end = drive(CarState(1.0, 2.0, 0.5, speed), Command(50, 20), 2.0, config.SIMULATION_STEP)
    assert end.heading == pytest.approx(0.5)
    assert end.position_x == pytest.approx(1.0 + 2 * speed * math.cos(0.5))
    assert end.position_y == pytest.approx(2.0 + 2 * speed * math.sin(0.5))


@pytest.mark.parametrize("steering, side", [(45, -1), (55, 1)])
def test_turn_kinematics(steering, side):
    """TC-UNIT-007: Below 50 turns left and above 50 turns right, by the bicycle model."""
    end = drive(CarState(0, 0, 0, real_speed(20)), Command(steering, 20), 0.5,
                config.SIMULATION_STEP)
    assert math.copysign(1, end.heading) == math.copysign(1, end.position_y) == side
    # 5 units are 9 degrees. The grip factor can only make the turn wider.
    steepest = math.tan(math.radians(9)) / config.WHEELBASE
    driven = 0.5 * end.speed
    assert 0.8 * steepest * driven < abs(end.heading) <= steepest * real_speed(20) * 0.5


@pytest.mark.parametrize("given, expected", [
    ((-1, 20), (0, 20)), ((101, 20), (100, 20)), ((1e9, -1e9), (100, 0)), ((50, 250), (50, 100)),
])
def test_out_of_range_commands_are_clamped(given, expected):
    """TC-UNIT-008: Steering and speed are limited to 0 to 100. Reverse is impossible."""
    command = Command(*given)
    assert (command.steering, command.speed) == expected


@pytest.mark.parametrize("given", [(math.nan, 20), (50, math.nan), (math.nan, math.nan)])
def test_nan_is_rejected(given):
    """TC-UNIT-009: A command with NaN cannot be made."""
    with pytest.raises(ValueError):
        Command(*given)


def test_infinite_speed_is_not_full_speed():
    """TC-UNIT-010: An infinite speed is rejected, or at least does not drive the car."""
    try:
        command = Command(50, math.inf)
    except ValueError:
        return
    assert command.speed == 0, f"infinity became speed {command.speed}"


@pytest.mark.parametrize("step", [0.001, 0.01, 0.033, 0.1, 0.5, 1.0])
@pytest.mark.parametrize("steering", [0, 50, 100])
def test_time_steps_do_not_explode(step, steering):
    """TC-UNIT-011: State stays finite and physically possible for every step size."""
    seconds = 10.0
    state = CarState(0.0, 0.0, 0.0)
    for _number in range(round(seconds / step)):
        state = move_car(state, Command(steering, 100), step)
        assert is_finite(state)
        assert 0 <= state.speed <= 95.0 + 1e-9
    fastest_turn = 95.0 / tightest_radius(is_left=False)
    assert math.hypot(state.position_x, state.position_y) <= 95.0 * seconds
    assert abs(state.heading) <= fastest_turn * seconds


@pytest.mark.parametrize("rate", [30, 60, 100, 1000])
def test_result_hardly_depends_on_the_frame_schedule(track, rate):
    """TC-UNIT-012: The same drive ends within 0.5 cm for every rate of calls."""
    def end_state(calls_per_second):
        simulator = FakeTimeSimulator(track)
        simulator.send(Command(58, 40))
        return simulator.run_to(2.0, calls_per_second).state

    reference, state = end_state(500), end_state(rate)
    assert math.hypot(state.position_x - reference.position_x,
                      state.position_y - reference.position_y) < 0.5


@pytest.mark.parametrize("board", BOARDS)
def test_loop_is_possible_in_a_minute(board):
    """TC-UNIT-013: The lap length and the default turn speed allow a lap in a minute."""
    slowest = real_speed(config.TURN_SPEED) * config.FULL_TURN_SPEED_RIGHT
    assert load_track(board).lap_length / slowest < RACE_LIMIT


@pytest.mark.integration
@pytest.mark.parametrize("board", BOARDS)
def test_autonomous_lap_inside_the_lane(board):
    """TC-RACE-001: The car drives one full lap in a minute without leaving the lane."""
    loop = ClosedLoop(load_track(board)).run_until(
        lambda loop: loop.distance >= loop.track.lap_length, RACE_LIMIT)
    seconds = loop.steps[-1].captured_at
    most_wheels = max(step.wheels_outside for step in loop.steps)
    outside = sum(step.wheels_outside > 0 for step in loop.steps) / config.FRAME_RATE
    assert loop.distance >= loop.track.lap_length, f"only {loop.distance:.0f} cm in a minute"
    assert seconds < RACE_LIMIT
    assert loop.simulator.left_lane_count == 0, (
        f"lap in {seconds:.1f} s, but left the lane {loop.simulator.left_lane_count} times, "
        f"with up to {most_wheels} wheels, {outside:.2f} s in total")
