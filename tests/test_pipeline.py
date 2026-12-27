import csv
import threading
import time
from dataclasses import dataclass

import pytest

import config
import reports
from car_link import UdpLink
from commands import STOP, Command
from frames import Frame
from link_tools import (STOP_COUNT, STOP_PACKET, RecordingLink, UdpReceiver,
                        assert_ends_stopped, dropping_link, longest_gap)
from pipeline import Pipeline

DRIVE = Command(60, 30)


class FakeSource:
    """Gives a frame every interval. After the limit it blocks or ends."""

    def __init__(self, interval=0.01, limit=None, ends=False, age=0.0, image=None):
        self.produced_count = 0
        self.last_captured_at = None
        self.release = threading.Event()
        self._interval = interval
        self._limit = limit
        self._ends = ends
        self._age = age
        self._image = image

    def read(self):
        if self.produced_count == self._limit:
            if not self._ends:
                self.release.wait(5.0)
            return None
        time.sleep(self._interval)
        self.produced_count += 1
        self.last_captured_at = time.perf_counter() - self._age
        # Without a real picture, the image is the number of the frame.
        image = self.produced_count if self._image is None else self._image
        return Frame(self.produced_count, image, self.last_captured_at, time.perf_counter())


class FakeCar:
    def __init__(self):
        self.sent = []  # time and command

    def send(self, command):
        self.sent.append((time.perf_counter(), command))

    def stop(self):
        self.send(STOP)

    @property
    def commands(self):
        return [record[1] for record in self.sent]


@dataclass
class FakeDetection:
    image: object
    sees_dashed_line: bool = True


def detect(image):
    return FakeDetection(image)


def drive(detection, captured_at, now):
    return DRIVE


def ignore(frame):
    pass


def run(pipeline, source, seconds):
    pipeline.start()
    try:
        time.sleep(seconds)
    finally:
        source.release.set()
        pipeline.stop()


def processed_numbers(pipeline):
    return [result.frame_number for result in pipeline.results]


def test_slow_vision_processes_only_newest_frames():
    source = FakeSource(interval=0.01)
    lags = []

    def slow_detect(number):
        lags.append(source.produced_count - number)
        time.sleep(0.1)
        return FakeDetection(number)

    recorded = []
    pipeline = Pipeline(source, slow_detect, drive, FakeCar(), recorded.append)
    run(pipeline, source, 0.8)

    numbers = processed_numbers(pipeline)
    assert len(numbers) >= 3
    assert numbers == sorted(set(numbers))
    assert max(lags) <= 3
    assert pipeline.dropped_count > len(numbers)
    # At the end, at most one frame can still wait in the slot.
    assert pipeline.captured_count - len(numbers) - pipeline.dropped_count in (0, 1)
    # The recording gets every frame, also the skipped ones.
    assert [frame.number for frame in recorded] == list(range(1, pipeline.captured_count + 1))


def test_slow_source_frames_are_processed_once_and_commands_keep_the_rate():
    source = FakeSource(interval=0.15)
    processed = []
    decided = []
    car = FakeCar()

    def decide(detection, captured_at, now):
        assert captured_at <= now
        decided.append(detection.image)
        return DRIVE

    def recording_detect(number):
        processed.append(number)
        return FakeDetection(number)

    pipeline = Pipeline(source, recording_detect, decide, car, ignore)
    run(pipeline, source, 1.0)

    assert len(processed) >= 3
    assert len(processed) == len(set(processed))
    assert len(decided) == len(set(decided))
    assert len(car.sent) >= 0.5 * config.COMMAND_REPEAT_RATE
    assert car.commands.count(DRIVE) > 2 * len(decided)


def test_only_stop_is_sent_after_frames_stop():
    source = FakeSource(interval=0.02, limit=10)
    car = FakeCar()
    pipeline = Pipeline(source, detect, drive, car, ignore, freshness=0.15)
    run(pipeline, source, 0.8)

    assert DRIVE in car.commands
    too_old = source.last_captured_at + 0.15 + 0.1
    late_commands = [command for moment, command in car.sent if moment > too_old]
    assert len(late_commands) >= 5
    assert set(late_commands) == {STOP}


def test_old_frames_are_never_used_for_driving():
    source = FakeSource(interval=0.02, age=10.0)
    decided = []
    car = FakeCar()
    pipeline = Pipeline(source, detect, lambda *arguments: decided.append(arguments), car,
                        ignore)
    run(pipeline, source, 0.4)

    assert processed_numbers(pipeline)
    assert decided == []
    assert set(car.commands) == {STOP}
    # A stale result is noted with the STOP that was sent, without a dispatch time.
    assert any(result.command == STOP for result in pipeline.results)
    assert all(result.command in (STOP, None) for result in pipeline.results)
    assert all(result.dispatched_at is None for result in pipeline.results)


def test_blocked_vision_does_not_stop_capture_or_commands():
    source = FakeSource(interval=0.01)
    unblock = threading.Event()
    car = FakeCar()
    pipeline = Pipeline(source, lambda image: unblock.wait(5.0), drive, car, ignore)
    pipeline.start()
    try:
        time.sleep(0.2)
        captured_before, sent_before = pipeline.captured_count, len(car.sent)
        time.sleep(0.4)
        assert pipeline.captured_count - captured_before >= 10
        assert len(car.sent) - sent_before >= 5  # 8 at the full rate
        assert set(car.commands) == {STOP}
        assert pipeline.dropped_count >= 10
    finally:
        unblock.set()
        pipeline.stop()


def test_timing_log_increases_in_each_row_and_csv_matches(tmp_path):
    """FR-031, with the file that the run saves."""
    source = FakeSource(interval=0.04)
    pipeline = Pipeline(source, detect, drive, FakeCar(), ignore)
    run(pipeline, source, 0.6)
    results = pipeline.results
    path = tmp_path / "timing.csv"
    reports.write_timing(path, results, results[0].captured_at)
    with open(path, newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))

    assert len(rows) == len(results) >= 3
    assert sum(result.dispatched_at is not None for result in results) >= 3
    start = results[0].captured_at
    for row, result in zip(rows, results):
        moments = [result.captured_at, result.received_at, result.processed_at]
        names = ["captured", "received", "processed"]
        if result.dispatched_at is not None:
            moments.append(result.dispatched_at)
            names.append("dispatched")
            assert result.command == DRIVE
        else:
            assert row["dispatched"] == ""
        assert moments == sorted(moments)
        assert int(row["frame"]) == result.frame_number
        written = [float(row[name]) for name in names]
        assert written == pytest.approx([moment - start for moment in moments], abs=1e-6)


def test_stop_command_is_the_last_one():
    source = FakeSource(interval=0.02)
    car = FakeCar()
    pipeline = Pipeline(source, detect, drive, car, ignore)
    run(pipeline, source, 0.4)

    assert DRIVE in car.commands
    assert car.commands[-1] == STOP
    assert pipeline.last_command == STOP
    assert not pipeline.is_running


def test_end_of_source_ends_the_pipeline_with_stop():
    source = FakeSource(limit=3, ends=True)
    car = FakeCar()
    pipeline = Pipeline(source, detect, drive, car, ignore)
    pipeline.start()
    deadline = time.perf_counter() + 1.0
    while pipeline.is_running and time.perf_counter() < deadline:
        time.sleep(0.01)
    assert not pipeline.is_running
    pipeline.stop()
    assert pipeline.captured_count == 3
    # The newest processed frame is kept together with what was seen in it.
    frame, detection = pipeline.newest_view
    assert frame.number == detection.image == pipeline.results[-1].frame_number
    assert 1 <= frame.number <= 3
    assert car.commands[-1] == STOP


def test_run_ends_with_a_stop_when_a_stage_fails():
    def fail(detection, captured_at, now):
        raise RuntimeError("no decision")

    source = FakeSource(interval=0.02)
    car = FakeCar()
    pipeline = Pipeline(source, detect, fail, car, ignore)
    pipeline.start()
    time.sleep(0.4)
    assert not pipeline.is_running
    assert isinstance(pipeline.error, RuntimeError)
    assert car.commands[-1] == STOP
    pipeline.stop()


def test_the_last_command_change_is_the_final_stop():
    source, car = FakeSource(interval=0.02), FakeCar()
    pipeline = Pipeline(source, detect, drive, car, lambda frame: None)
    run(pipeline, source, 0.3)
    commands = [command for moment, command in pipeline.command_changes]
    assert DRIVE in commands
    assert commands[-1] == STOP
    # A frame that arrives after the end therefore gets STOP.
    assert pipeline.command_changes[-1][0] >= car.sent[-1][0] - 0.01


@pytest.mark.parametrize("ends", [True, False], ids=["lost stream", "stopped by the run"])
def test_link_gets_stopped_packets_at_the_end(ends):
    """FR-004"""
    source = FakeSource(interval=0.02, limit=15 if ends else None, ends=ends)
    link = RecordingLink()
    pipeline = Pipeline(source, detect, drive, link, ignore)
    run(pipeline, source, 0.8)

    assert_ends_stopped(link.packets)


def test_packets_keep_their_rate_over_the_network_while_the_video_stalls():
    """FR-003: no frame arrives for more than a second."""
    source = FakeSource(interval=0.02, limit=15)
    with UdpReceiver() as receiver:
        link = UdpLink("127.0.0.1", receiver.port)
        pipeline = Pipeline(source, detect, drive, link, ignore)
        run(pipeline, source, 1.5)
        link.close()

    gap = longest_gap(receiver.times)
    assert gap < 0.25, f"longest gap {gap:.3f} s"
    assert len(receiver.packets) >= 30
    assert_ends_stopped(receiver.packets)
    # The stall made the last frames old, so the car was told to stop before the end.
    assert receiver.packets[-STOP_COUNT - 5:] == [STOP_PACKET] * (STOP_COUNT + 5)


def test_camera_that_hangs_does_not_hold_up_the_stop(monkeypatch):
    monkeypatch.setattr(config, "THREAD_STOP_TIMEOUT", 1.0)
    source = FakeSource(interval=0.02, limit=10)  # then read() blocks
    link = RecordingLink()
    pipeline = Pipeline(source, detect, drive, link, ignore)
    pipeline.start()
    try:
        time.sleep(0.5)
        start = time.perf_counter()
        pipeline.stop()
        duration = time.perf_counter() - start
        packets_at_return = list(link.packets)
    finally:
        source.release.set()

    # The hanging read is given up after the timeout; the read itself lasts 5 seconds.
    assert duration < 2.0, f"stop() took {duration:.2f} s"
    assert_ends_stopped(packets_at_return)


def test_outage_at_the_end_of_a_drive_still_ends_with_stopped_packets(capsys):
    """The network is gone when the run ends and returns 2 seconds later."""
    source = FakeSource(interval=0.02)
    link, network = dropping_link()
    pipeline = Pipeline(source, detect, drive, link, ignore)
    pipeline.start()
    time.sleep(0.4)
    network.drop(2.0)
    pipeline.stop()

    assert_ends_stopped(network.packets)
    assert network.sent[-STOP_COUNT][0] >= network.outage[1]
    assert "MAY STILL BE DRIVING" not in capsys.readouterr().out


def test_drive_without_a_network_warns_before_stop_returns(capsys):
    """After stop() the program closes the link and ends, so the warning must be out.

    The real values of STOP_TIMEOUT and THREAD_STOP_TIMEOUT are used on purpose.
    """
    source = FakeSource(interval=0.02)
    link, network = dropping_link()
    pipeline = Pipeline(source, detect, drive, link, ignore)
    pipeline.start()
    time.sleep(0.4)
    network.drop(60)
    start = time.perf_counter()
    pipeline.stop()
    duration = time.perf_counter() - start
    printed = capsys.readouterr().out
    # Let the control stage finish, so that it does not run into the next test.
    time.sleep(max(0.0, config.STOP_TIMEOUT + 0.5 - duration))

    assert "MAY STILL BE DRIVING" in printed, (
        f"stop() returned after {duration:.1f} s without the warning, "
        f"but the link tries to stop the car for {config.STOP_TIMEOUT} s")
