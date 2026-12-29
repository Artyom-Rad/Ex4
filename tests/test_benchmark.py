import csv
import threading

import numpy as np
import pytest

import benchmark
import config
from car_model import CarState
from simulator import SimulatedCamera
from track import load_track
from video_tools import write_video

SECONDS = 3.0
VIDEO_FRAMES = 10
TIME_COLUMNS = ["processing_p50_ms", "processing_p95_ms", "processing_p99_ms"]


@pytest.fixture(scope="module")
def video_path(tmp_path_factory):
    """A simulated car driving along the top straight of board 4."""
    track = load_track("4")
    camera = SimulatedCamera(track)
    path = tmp_path_factory.mktemp("benchmark") / "straight.mp4"
    positions = track.points_at([30 + number for number in range(VIDEO_FRAMES)])
    write_video(path, (camera.render(CarState(position_x, position_y, 0.0))
                       for position_x, position_y in positions))
    return path


@pytest.fixture(scope="module")
def two_runs(video_path):
    """The results and the report of two runs of the same short benchmark."""
    runs = []
    with pytest.MonkeyPatch.context() as patch:
        real_report = benchmark._report
        results = []

        def keeping_report(result):
            results.append(result)
            return real_report(result)

        patch.setattr(benchmark, "_report", keeping_report)
        for name in ("first.csv", "second.csv"):
            path = video_path.parent / name
            results.clear()
            benchmark.run_benchmark(["2"], [video_path], SECONDS, path)
            with open(path, newline="", encoding="utf-8") as file:
                runs.append((list(results), list(csv.DictReader(file))))
    return runs


def seen_in(detection):
    """Everything of a detection as plain numbers, so that two can be compared."""
    points = [detection.yellow_line, detection.green, detection.orange, detection.blue,
              detection.red, detection.border_ahead]
    points += [place for dash in detection.dashes for place in (dash.near, dash.far)]
    points += [place for lane_point in detection.lane
               for place in (lane_point.center, lane_point.left_border, lane_point.right_border)]
    return [None if point is None else np.asarray(point).tolist() for point in points]


def test_two_runs_give_the_same_detections(two_runs):
    """FR-040"""
    first, second = two_runs[0][0], two_runs[1][0]
    assert [result.name for result in first] == ["board 2", "straight.mp4"]
    for before, after in zip(first, second):
        assert len(before.detections) == len(after.detections) > 0
        assert ([seen_in(detection) for detection in before.detections]
                == [seen_in(detection) for detection in after.detections])


def test_two_runs_give_the_same_laps_and_lane_exits(two_runs):
    (first_results, first_rows), (second_results, second_rows) = two_runs
    for before, after in zip(first_results, second_results):
        assert (before.lap_count, before.left_lane_count) == (
            after.lap_count, after.left_lane_count)
    for before, after in zip(first_rows, second_rows):
        for title in benchmark.BenchmarkResult.HEADER:
            if title not in TIME_COLUMNS:
                assert before[title] == after[title]


def test_report_has_every_column_for_every_row(two_runs):
    board, video = two_runs[0][1]
    assert list(board) == list(benchmark.BenchmarkResult.HEADER)
    assert all(board[title] != "" for title in board)
    assert all(video[title] != "" for title in video
               if title not in ("full_laps", "left_lane"))
    assert (video["full_laps"], video["left_lane"]) == ("", "")
    assert int(video["frames"]) == VIDEO_FRAMES
    assert float(video["line_visibility_percent"]) == 100.0
    # Every frame reaches vision, except those still on the way at the end.
    on_the_way = config.VIDEO_DELAY * config.FRAME_RATE
    assert int(board["frames"]) == pytest.approx(SECONDS * config.FRAME_RATE - on_the_way, abs=1)
    for row in (board, video):
        times = [float(row[title]) for title in TIME_COLUMNS]
        assert 0 < times[0] <= times[1] <= times[2]


def test_drive_without_any_frame_still_fills_every_column():
    """A time shorter than the video delay: vision never gets a frame."""
    row = benchmark.drive_board("2", 0.0).row()
    assert len(row) == len(benchmark.BenchmarkResult.HEADER)


def test_laps_and_lane_exits_come_from_the_simulator(monkeypatch):
    class CountingSimulator(benchmark.Simulator):
        def __init__(self, track, clock):
            super().__init__(track, clock=clock)
            self.lap_count, self.left_lane_count = 7, 3

    monkeypatch.setattr(benchmark, "Simulator", CountingSimulator)
    result = benchmark.drive_board("4", 0.1)
    assert (result.lap_count, result.left_lane_count) == (7, 3)


def test_missing_video_is_reported(tmp_path):
    with pytest.raises(FileNotFoundError):
        benchmark.watch_video(tmp_path / "missing.mp4")


def test_unknown_board_is_an_error():
    with pytest.raises((KeyError, ValueError, FileNotFoundError)):
        benchmark.drive_board("3", 1.0)


def test_report_without_boards_or_videos_has_only_the_header(tmp_path):
    path = tmp_path / "benchmark.csv"
    benchmark.run_benchmark([], [], SECONDS, path)
    assert path.read_text(encoding="utf-8").strip() == ",".join(benchmark.BenchmarkResult.HEADER)


def test_simulated_clock_stands_until_it_is_moved():
    clock = benchmark.SimulatedClock()
    assert clock() == 0.0
    clock.now = 2.5
    assert clock() == 2.5


def test_fixed_step_drive_ends_when_the_user_stops_it():
    clock, stop_requested, recorded = benchmark.SimulatedClock(), threading.Event(), []
    simulator = benchmark.Simulator(load_track("4"), clock=clock)

    def record(frame):
        recorded.append(frame.number)
        if len(recorded) == 3:
            stop_requested.set()

    run = benchmark.FixedStepRun()
    benchmark.drive_in_fixed_steps(run, simulator, clock, benchmark.Controller(), record, 60.0,
                                   stop_requested)
    assert recorded == [1, 2, 3]
    assert [result.frame_number for result in run.results] == recorded
