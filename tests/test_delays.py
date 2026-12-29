"""STD category 4: late, lost and reordered commands."""

import math
import time

import numpy as np
import pytest

import config
import simulator as simulator_module
from closed_loop import ClosedLoop
from commands import STOP, Command
from controller import Controller
from detection import LineDetector
from pipeline import Pipeline
from simulator import Simulator
from std_tools import FakeTimeSimulator, inject, is_finite
from track import load_track

STEP = config.SIMULATION_STEP
DRIVE = Command(50, 20)


@pytest.fixture(scope="module")
def track():
    return load_track("4")


@pytest.mark.unit
@pytest.mark.parametrize("delay_ms", [0, 50, 150, 300, 500, 1000])
def test_fixed_delay_is_exact(track, monkeypatch, delay_ms):
    """TC-LAT-001: A command acts after its delay, at most two physics steps later."""
    monkeypatch.setattr(config, "COMMAND_DELAY", delay_ms / 1000)
    simulator = FakeTimeSimulator(track)
    simulator.send(DRIVE)
    while simulator.state.speed == 0:
        assert simulator.manual_time.now < 2.0
        simulator.run_to(simulator.manual_time.now + STEP)
    assert 0 <= simulator.manual_time.now - delay_ms / 1000 <= 2 * STEP + 1e-9


@pytest.mark.integration
@pytest.mark.parametrize("delay_ms, may_drive", [
    (0, True), (50, True), (150, True), (400, False), (600, False)])
def test_video_delay_against_the_freshness_window(track, monkeypatch, delay_ms, may_drive):
    """TC-LAT-002: Frames older than 0.3 s never drive the car. Newer ones do."""
    monkeypatch.setattr(config, "VIDEO_DELAY", delay_ms / 1000)
    simulator, sent = Simulator(track), []
    real_send = simulator.send
    simulator.send = lambda command: (sent.append(command), real_send(command))
    pipeline = Pipeline(simulator, LineDetector().detect, Controller().decide, simulator,
                        lambda frame: None)
    pipeline.start()
    time.sleep(delay_ms / 1000 + 0.8)
    pipeline.stop()
    assert pipeline.error is None
    assert len(pipeline.results) > 0
    assert any(command.speed > 0 for command in sent) == may_drive


@pytest.mark.unit
@pytest.mark.parametrize("distribution", ["uniform", "normal"])
def test_jitter_loses_no_command_and_keeps_the_order(track, monkeypatch, distribution):
    """TC-LAT-003: With a varying delay every command is used, in the order of sending."""
    random = np.random.default_rng(7)
    delays = {"uniform": lambda: random.uniform(0.0, 0.2),
              "normal": lambda: max(0.0, random.normal(0.1, 0.04))}[distribution]
    simulator = inject(FakeTimeSimulator(track), extra_delay=delays)
    used, real_move = [], simulator_module.move_car

    def noting_move(state, command, duration):
        if not used or used[-1] != command:
            used.append(command)
        return real_move(state, command, duration)

    monkeypatch.setattr(simulator_module, "move_car", noting_move)
    commands = [Command(40 + number * 0.2, 20) for number in range(100)]
    for command in commands:
        simulator.send(command)
        simulator.run_to(simulator.manual_time.now + 0.05)
    simulator.run_to(simulator.manual_time.now + 1.0)
    order = [commands.index(command) for command in used if command != STOP]
    assert order == sorted(order)
    assert used[-1] == commands[-1]
    assert simulator.waiting_commands == 0
    assert is_finite(simulator.state)


@pytest.mark.unit
def test_old_command_that_arrives_late_does_not_win(track):
    """TC-LAT-004: The newest command stays in force after an older one arrives later."""
    delays = iter([0.5, 0.0])
    simulator = inject(FakeTimeSimulator(track), extra_delay=lambda: next(delays))
    simulator.send(Command(50, 100))
    simulator.run_to(0.01)
    simulator.send(STOP)
    simulator.run_to(2.0)
    assert simulator.state.speed == pytest.approx(0.0, abs=0.01)
    assert simulator._command == STOP


@pytest.mark.unit
@pytest.mark.parametrize("loss", [0.1, 0.3, 0.5])
def test_lost_commands_are_covered_by_the_repeats(track, loss):
    """TC-LAT-005: At 20 repeats per second, lost packets delay a drive by under 0.5 s."""
    def drive(is_lost):
        simulator = inject(FakeTimeSimulator(track), is_lost=is_lost)
        for _number in range(40):
            simulator.send(DRIVE)
            simulator.run_to(simulator.manual_time.now + 1 / config.COMMAND_REPEAT_RATE)
        return simulator.state

    random = np.random.default_rng(3)
    perfect, lossy = drive(lambda: False), drive(lambda: random.random() < loss)
    gap = math.hypot(perfect.position_x - lossy.position_x, perfect.position_y - lossy.position_y)
    assert gap <= 0.5 * 33.0
    assert lossy.speed == pytest.approx(perfect.speed, rel=0.05)


@pytest.mark.unit
@pytest.mark.parametrize("delay", [0.0, 0.5, 2.0])
def test_physics_steps_do_not_depend_on_the_command_delay(track, monkeypatch, delay):
    """TC-LAT-006: While commands wait, the physics goes on in steps of at most 10 ms."""
    steps, real_move = [], simulator_module.move_car

    def noting_move(state, command, duration):
        steps.append(duration)
        return real_move(state, command, duration)

    monkeypatch.setattr(simulator_module, "move_car", noting_move)
    simulator = inject(FakeTimeSimulator(track), extra_delay=lambda: delay)
    for _number in range(30):
        simulator.send(DRIVE)
        simulator.run_to(simulator.manual_time.now + 1 / config.FRAME_RATE, config.FRAME_RATE)
    assert sum(steps) == pytest.approx(1.0)
    assert max(steps) <= STEP + 1e-12
    # Three full steps and a rest for each frame. Rounding can add a tiny one.
    assert 120 <= len(steps) <= 150


@pytest.mark.slow
@pytest.mark.integration
@pytest.mark.parametrize("extra_ms", [0, 50, 100, 150])
def test_controller_tolerates_unknown_delay(extra_ms):
    """TC-LAT-007: A clean lap on the long white board with up to 150 ms of extra delay."""
    loop = ClosedLoop(load_track("white"))
    inject(loop.simulator, extra_delay=lambda: extra_ms / 1000)
    loop.run_until(lambda loop: loop.distance >= loop.track.lap_length, 60.0)
    assert loop.distance >= loop.track.lap_length
    assert loop.simulator.left_lane_count == 0
