"""STD category 6: speed and memory of the computer. The limits are for a CPU only."""

import os
import subprocess
import sys
import time
import tracemalloc

import numpy as np
import pytest

import config
from commands import Command
from controller import Controller
from detection import LineDetector
from pipeline import Pipeline
from simulator import Simulator
from std_tools import FakeTimeSimulator
from track import load_track

pytestmark = pytest.mark.hardware


@pytest.fixture(scope="module")
def track():
    return load_track("2")


def live_pipeline(track):
    simulator = Simulator(track)
    return Pipeline(simulator, LineDetector().detect, Controller().decide, simulator,
                    lambda frame: None)


def real_time_factor(track, seconds):
    """Simulated seconds for each real second, with physics and one picture per frame."""
    simulator = FakeTimeSimulator(track)
    simulator.send(Command(55, 20))
    began = time.perf_counter()
    for number in range(1, round(seconds * config.FRAME_RATE) + 1):
        simulator.manual_time.now = number / config.FRAME_RATE
        simulator.advance_to(simulator.manual_time.now)
        simulator.take_picture()
    return seconds / (time.perf_counter() - began)


def test_real_time_factor(track, record_property):
    """TC-HW-001: Without a window the simulator runs at least 1.5 times faster than reality."""
    factor = real_time_factor(track, 5.0)
    record_property("real_time_factor", round(factor, 1))
    assert factor >= 1.5


def test_frame_rate_in_real_time(track, record_property):
    """TC-HW-002: Frames come at 30 per second, within 5 percent, over 3 seconds."""
    simulator = Simulator(track)
    captured = [simulator.read().captured_at for _number in range(91)]
    rate = 90 / (captured[-1] - captured[0])
    record_property("frames_per_second", round(rate, 2))
    assert rate == pytest.approx(config.FRAME_RATE, rel=0.05)


def test_repeated_resets_leak_nothing(track):
    """TC-HW-003: Ten new simulators, each driven for a second, keep less than 1 MB."""
    def use_one():
        simulator = FakeTimeSimulator(track)
        simulator.send(Command(55, 20))
        simulator.run_to(1.0, config.FRAME_RATE)
        simulator.take_picture()

    use_one()
    tracemalloc.start()
    try:
        use_one()
        before = tracemalloc.get_traced_memory()[0]
        for _number in range(10):
            use_one()
        grown = tracemalloc.get_traced_memory()[0] - before
    finally:
        tracemalloc.stop()
    assert grown < 1_000_000


def test_memory_kept_for_each_frame(track, record_property):
    """TC-HW-004: The kept results of a 60 s race stay below 250 MB."""
    detector, simulator, kept = LineDetector(), FakeTimeSimulator(track), []
    detector.detect(simulator.take_picture())
    pictures = [simulator.take_picture() for _number in range(30)]
    tracemalloc.start()
    try:
        before = tracemalloc.get_traced_memory()[0]
        kept.extend(detector.detect(picture) for picture in pictures)
        for_each_frame = (tracemalloc.get_traced_memory()[0] - before) / len(kept)
    finally:
        tracemalloc.stop()
    in_a_race = for_each_frame * config.FRAME_RATE * config.RACE_SECONDS / 1e6
    record_property("megabytes_in_a_race", round(in_a_race))
    assert in_a_race < 250


def test_slow_pictures_do_not_pile_up(track, monkeypatch):
    """TC-HW-005: With 60 ms for each picture the rate drops, frames stay fresh, and it recovers."""
    simulator, slow = Simulator(track), [True]
    real_picture, waiting = simulator.take_picture, []

    def picture():
        if slow[0]:
            time.sleep(0.06)
        waiting.append(len(simulator._frames_on_the_way))
        return real_picture()

    monkeypatch.setattr(simulator, "take_picture", picture)
    slow_frames = [simulator.read() for _number in range(15)]
    slow[0] = False
    fast_frames = [simulator.read() for _number in range(35)][-25:]
    slow_steps = np.diff([frame.captured_at for frame in slow_frames])
    fast_steps = np.diff([frame.captured_at for frame in fast_frames])
    assert np.median(slow_steps) >= 0.06
    assert max(waiting) <= 6  # frames that wait for the video delay
    ages = [frame.received_at - frame.captured_at for frame in slow_frames + fast_frames]
    assert max(ages) < config.FRESHNESS_WINDOW
    assert np.median(fast_steps) == pytest.approx(1 / config.FRAME_RATE, rel=0.1)


def test_other_programs_that_use_the_cpu(track, record_property):
    """TC-HW-006: With every CPU core busy, frames stay in order and do not get older."""
    load = [subprocess.Popen([sys.executable, "-c", "while True: pass"])
            for _core in range(os.cpu_count() or 1)]
    try:
        time.sleep(0.3)
        simulator = Simulator(track)
        frames = [simulator.read() for _number in range(60)]
    finally:
        for process in load:
            process.kill()
            process.wait()
    ages = np.array([frame.received_at - frame.captured_at for frame in frames])
    rate = 59 / (frames[-1].captured_at - frames[0].captured_at)
    record_property("frames_per_second", round(rate, 1))
    assert [frame.number for frame in frames] == list(range(1, 61))
    assert rate >= 10
    # No spiral: the end of the run is not later than its beginning.
    assert np.median(ages[-20:]) < np.median(ages[:20]) + 0.05


def test_cpu_use_of_the_whole_program(track, record_property):
    """TC-HW-007: Simulator, detection and control in real time need less than 2 cores."""
    psutil = pytest.importorskip("psutil")
    process, pipeline = psutil.Process(), live_pipeline(track)
    pipeline.start()
    time.sleep(0.5)
    process.cpu_percent()
    readings = []
    for _window in range(5):
        time.sleep(2.0)
        readings.append(process.cpu_percent())
    pipeline.stop()
    # One reading jumps by up to 30 percent, for example when Windows works in between.
    percent = float(np.median(readings))
    record_property("cpu_percent_of_one_core", percent)
    assert pipeline.error is None
    assert percent < 200


@pytest.mark.slow
def test_one_minute_in_real_time(track, record_property):
    """TC-HW-008: A minute of driving keeps the frame rate, and memory stays below 400 MB more."""
    psutil = pytest.importorskip("psutil")
    process, pipeline = psutil.Process(), live_pipeline(track)
    before = process.memory_info().rss
    pipeline.start()
    time.sleep(60.0)
    pipeline.stop()
    grown = (process.memory_info().rss - before) / 1e6
    record_property("megabytes_grown", round(grown))
    record_property("frames", pipeline.captured_count)
    assert pipeline.error is None
    assert pipeline.captured_count >= 0.95 * 60 * config.FRAME_RATE
    assert grown < 400
