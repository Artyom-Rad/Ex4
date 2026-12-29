"""Fixed benchmark for the simulator and for real videos.

Here everything runs one after the other with a simulated clock, and no frame is
dropped. So two runs of the same program version give the same detections and the
same laps. Only the measured processing times change.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Optional

import config
import reports
from controller import Controller
from detection import LineDetector
from frames import Frame
from pipeline import VisionResult
from simulator import Simulator
from track import load_track
from video_files import open_video, read_frames


@dataclass
class BenchmarkResult:
    """The measurements of one board or one video. Together they are a row of the report."""

    name: str
    seconds: float = 0.0  # driving time, or the time of the last video frame
    detections: list = field(default_factory=list)
    processing_seconds: list = field(default_factory=list)
    lap_count: Optional[int] = None  # laps and lane exits exist only when driving
    left_lane_count: Optional[int] = None

    HEADER = ("name", "seconds", "frames", "line_visibility_percent", "borders_percent",
              "full_laps", "left_lane", "processing_p50_ms", "processing_p95_ms",
              "processing_p99_ms")

    def row(self) -> list:
        """The values in the order of HEADER. What a video cannot tell stays empty."""
        borders = sum(detection.sees_borders for detection in self.detections)
        return [
            self.name, f"{self.seconds:.1f}", len(self.detections),
            f"{reports.line_visibility(self.detections):.1f}",
            f"{100 * borders / max(1, len(self.detections)):.1f}",
            "" if self.lap_count is None else self.lap_count,
            "" if self.left_lane_count is None else self.left_lane_count,
        ] + ([f"{1000 * value:.1f}" for value in reports.percentiles(self.processing_seconds)]
             or [""] * len(reports.PERCENTILES))


class SimulatedClock:
    """A clock that stands still until the benchmark moves it. Called like perf_counter."""

    def __init__(self):
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


class TimedDriver:
    """Detects and decides, and measures how long that takes."""

    def __init__(self, result: BenchmarkResult):
        self._result = result
        self._detector = LineDetector()
        self._controller = Controller()

    def handle(self, image, captured_at: float, now: float):
        """The command for one frame. Its times are simulated, but the work is timed for real."""
        started_at = time.perf_counter()
        detection = self._detector.detect(image)
        command = self._controller.decide(detection, captured_at, now)
        self._result.processing_seconds.append(time.perf_counter() - started_at)
        self._result.detections.append(detection)
        return command


def drive_board(board_name: str, seconds: float) -> BenchmarkResult:
    """Drive for a fixed time. Every frame reaches vision after the video delay."""
    clock = SimulatedClock()
    simulator = Simulator(load_track(board_name), clock=clock)
    result = BenchmarkResult(f"board {board_name}", seconds)
    driver = TimedDriver(result)
    on_the_way = deque()
    for frame_index in range(round(seconds * config.FRAME_RATE)):
        clock.now = frame_index / config.FRAME_RATE
        simulator.advance_to(clock.now)
        on_the_way.append((clock.now, simulator.take_picture()))
        if on_the_way[0][0] + config.VIDEO_DELAY <= clock.now:
            captured_at, image = on_the_way.popleft()
            simulator.send(driver.handle(image, captured_at, clock.now))
    result.lap_count = simulator.lap_count
    result.left_lane_count = simulator.left_lane_count
    return result


@dataclass
class FixedStepRun:
    """What happened in a drive with a simulated clock, with the same names as in Pipeline."""

    results: list = field(default_factory=list)
    command_changes: list = field(default_factory=list)
    dropped_count: int = 0
    error: Optional[Exception] = None


def drive_in_fixed_steps(run: FixedStepRun, simulator: Simulator, clock: SimulatedClock,
                         controller: Controller, record, seconds: float,
                         stop_requested: threading.Event) -> None:
    """Drive like the pipeline, but one step after the other, so that it can be repeated."""
    detector, on_the_way = LineDetector(), deque()
    for number in range(1, round(seconds * config.FRAME_RATE) + 1):
        if stop_requested.is_set():
            return
        clock.now = number / config.FRAME_RATE
        simulator.advance_to(clock.now)
        on_the_way.append(Frame(number, simulator.take_picture(), clock.now, clock.now))
        if on_the_way[0].captured_at + config.VIDEO_DELAY > clock.now:
            continue
        frame = replace(on_the_way.popleft(), received_at=clock.now)
        record(frame)
        detection = detector.detect(frame.image)
        command = controller.decide(detection, frame.captured_at, clock.now)
        simulator.send(command)
        run.results.append(VisionResult(
            frame.number, frame.captured_at, clock.now, clock.now,
            controller.used_detection, command, clock.now))
        if not run.command_changes or run.command_changes[-1][1] != command:
            run.command_changes.append((clock.now, command))


def watch_video(path: Path) -> BenchmarkResult:
    """Detection on a recorded video. Its car does not react, so there are no laps."""
    video = open_video(path)
    result = BenchmarkResult(path.name)
    driver = TimedDriver(result)
    for frame_time, image in read_frames(video):
        driver.handle(image, frame_time, frame_time)
        result.seconds = frame_time
    video.release()
    return result


def run_benchmark(board_names: list, video_paths: list, seconds: float, report_path: Path) -> None:
    """Measure all boards and then all videos, and save one row for each."""
    rows = []
    try:
        for board_name in board_names:
            rows.append(_report(drive_board(board_name, seconds)))
        for path in video_paths:
            rows.append(_report(watch_video(path)))
    finally:
        # Finished rows are kept if a later one fails or the user stops.
        reports.write_table(report_path, BenchmarkResult.HEADER, rows)


def _report(result: BenchmarkResult) -> list:
    """Print a result as soon as it is known, and return its row."""
    row = result.row()
    print(", ".join(f"{title} {value}" for title, value in zip(BenchmarkResult.HEADER, row)
                    if value != ""))
    return row
