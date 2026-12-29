"""STD category 8: repeatable runs, the watchdog and the emergency stop."""

import re
import time
from pathlib import Path

import numpy as np
import pytest

import config
import reports
from car_model import real_speed
from commands import STOP, Command
from controller import Controller
from detection import LineDetector
from frames import Frame
from pipeline import Pipeline, VisionResult
from recorder import VideoRecorder
from simulator import Simulator
from std_tools import FakeTimeSimulator, inject
from test_logging import read_rows, run_simulate
from track import load_track

TESTS = Path(__file__).resolve().parent
WATCHDOG_SECONDS = 1.0  # a watchdog would have acted by then. The pipeline uses 0.3 s.


@pytest.fixture(scope="module")
def track():
    return load_track("4")


@pytest.mark.unit
def test_same_commands_give_the_same_drive(track):
    """TC-REP-001: Two runs with the same seed and commands are equal in every bit."""
    def drive():
        simulator, random = FakeTimeSimulator(track), np.random.default_rng(5)
        states, pictures = [], []
        for _number in range(30):
            simulator.send(Command(random.uniform(40, 60), random.uniform(0, 40)))
            simulator.run_to(simulator.manual_time.now + 1 / 30, 30)
            states.append(simulator.state)
            pictures.append(simulator.take_picture())
        return states, np.array(pictures)

    (first_states, first_pictures), (second_states, second_pictures) = drive(), drive()
    assert first_states == second_states
    assert np.array_equal(first_pictures, second_pictures)


@pytest.mark.integration
def test_same_drive_gives_the_same_files(track, tmp_path):
    """TC-REP-002: With a controlled clock, detection, control and saved files repeat exactly."""
    def drive(name):
        simulator, detector, controller = FakeTimeSimulator(track), LineDetector(), Controller()
        folder = tmp_path / name
        folder.mkdir()
        recorder, results = VideoRecorder(folder / "original.mp4", config.FRAME_RATE), []
        for number in range(1, 46):
            simulator.run_to(simulator.manual_time.now + 1 / 30, 30)
            now = simulator.manual_time.now
            image = simulator.take_picture()
            recorder.add(Frame(number, image, now, now))
            detection = detector.detect(image)
            command = controller.decide(detection, now, now)
            simulator.send(command)
            results.append(VisionResult(number, now, now, now, detection, command, now))
        recorder.close()
        reports.write_frames(folder / "frames.csv", recorder.frames,
                             reports.report_frames(recorder.frames, results, []))
        return [(folder / file).read_bytes() for file in ("frames.csv", "original.mp4")]

    assert drive("first") == drive("second")


@pytest.mark.integration
def test_simulate_mode_repeats_itself(tmp_path):
    """TC-REP-003: Two runs of simulate --fixed-step with equal options save equal commands."""
    tables = []
    for name in ("first", "second"):
        (tmp_path / name).mkdir()
        record = run_simulate(tmp_path / name, 1.5, options=["--fixed-step"])
        rows = read_rows(record.folder / "frames.csv")[:40]
        tables.append([(row["wheel"], row["speed"]) for row in rows])
    assert len(tables[0]) == 40
    assert any(speed != "0.0" for _wheel, speed in tables[0])
    different = sum(first != second for first, second in zip(*tables))
    assert different == 0, f"{different} of {len(tables[0])} rows differ between the two runs"


@pytest.mark.integration
def test_program_stops_the_car_without_new_frames(track):
    """TC-SAFE-001: When the video stops, the program sends a stop within 0.4 s."""
    simulator, sent, frames_left = Simulator(track), [], [25]
    real_send = simulator.send
    simulator.send = lambda command: (sent.append((time.perf_counter(), command)),
                                      real_send(command))

    class DyingCamera:
        last_capture = None

        def read(self):
            if frames_left[0] == 0:
                time.sleep(1.2)
                return None
            frames_left[0] -= 1
            frame = simulator.read()
            self.last_capture = frame.captured_at
            return frame

    camera = DyingCamera()
    pipeline = Pipeline(camera, LineDetector().detect, Controller().decide, simulator,
                        lambda frame: None)
    pipeline.start()
    while pipeline.is_running:
        time.sleep(0.02)
    pipeline.stop()
    assert any(command.speed > 0 for _moment, command in sent)
    late = [command for moment, command in sent
            if moment > camera.last_capture + config.FRESHNESS_WINDOW + 0.1]
    assert len(late) > 5
    assert set(late) == {STOP}


@pytest.mark.unit
def test_simulated_car_has_no_watchdog(track):
    """TC-SAFE-002: Without new commands the simulated car keeps its last one. A known limit."""
    simulator = FakeTimeSimulator(track)
    simulator.send(Command(50, 20))
    simulator.run_to(config.COMMAND_DELAY + WATCHDOG_SECONDS + 1.0)
    # Nobody measured yet what the real car does, so the simulator claims no safe stop.
    # The program must stop the car itself, which TC-SAFE-001 checks.
    assert simulator.state.speed == pytest.approx(real_speed(20), rel=0.02)


@pytest.mark.stress
@pytest.mark.parametrize("extra_delay", [0.0, 0.5])
def test_stop_after_a_flood(track, extra_delay):
    """TC-SAFE-003: A stop after a flood of 1000 Hz acts after the link delay, and not later."""
    simulator = inject(FakeTimeSimulator(track), extra_delay=lambda: extra_delay)
    for number in range(1000):
        simulator.send(Command(50, 100))
        simulator.run_to((number + 1) / 1000, 1000)
    assert simulator.waiting_commands >= 1000 * extra_delay
    simulator.stop()
    # The car brakes to 5 percent in three braking times.
    simulator.run_to(1.0 + config.COMMAND_DELAY + extra_delay + 0.02 + 3 * config.SLOW_DOWN_TIME)
    assert simulator.state.speed < 0.06 * 95.0


@pytest.mark.stress
def test_stop_wins_against_an_active_flood(track):
    """TC-SAFE-004: After an emergency stop, commands of another sender do not drive the car."""
    simulator = FakeTimeSimulator(track)
    for number in range(2000):
        if number == 1000:
            simulator.stop()
        simulator.send(Command(50, 20))
        simulator.run_to((number + 1) / 1000, 1000)
    assert simulator.state.speed < 1.0, (
        f"still {simulator.state.speed:.0f} cm/s, 1 s after stop(), because it is not latched")


@pytest.mark.unit
def test_every_test_case_has_one_test():
    """TC-DOC-001: docs/STD.md and the tests list the same test cases at the same paths."""
    text = (TESTS.parent / "docs" / "STD.md").read_text(encoding="utf-8")
    described = re.findall(r"^### (TC-[A-Z]+-\d{3})\b.*?\*\*Automation Status\*\*[^`]*`([^`]+)`",
                           text, re.MULTILINE | re.DOTALL)
    automated = []
    for path in sorted(TESTS.glob("test_*.py")):
        automated += [(number, f"tests/{path.name}::{name}") for name, number in re.findall(
            r'^def (test_\w+)\([^)]*\):\n    """(TC-[A-Z]+-\d{3}): ',
            path.read_text(encoding="utf-8"), re.MULTILINE)]
    assert len({number for number, _path in automated}) == len(automated) > 50
    assert sorted(described) == sorted(automated)
