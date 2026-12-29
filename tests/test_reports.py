import csv
import threading
import time

import cv2
import numpy as np
import pytest

import config
import reports
from commands import STOP, Command
from pipeline import Pipeline, VisionResult
from recorder import RecordedFrame
from test_laps import tracked
from test_overlay import lost_detection, seen_detection
from test_pipeline import FakeCar, FakeDetection, FakeSource, drive
from track import load_track
from video_files import change_frame_rate, check_shape, open_video_writer
from video_tools import count_frames, video_frames, write_video

DRIVE = Command(60, 30)
SLOW = Command(40, 20)


def read_table(path):
    with open(path, newline="", encoding="utf-8") as file:
        return list(csv.reader(file))


def vision_result(number, command=None, captured_at=0.0, delays=None, seen=True):
    """delays are the seconds of the video link, of vision and of the command."""
    link, vision, dispatch = delays or (0.1, 0.02, None)
    received_at = captured_at + link
    processed_at = received_at + vision
    dispatched_at = None if dispatch is None else processed_at + dispatch
    return VisionResult(number, captured_at, received_at, processed_at, FakeDetection(None, seen),
                        command, dispatched_at)


def test_table_has_the_header_and_the_rows(tmp_path):
    path = tmp_path / "table.csv"
    reports.write_table(path, ("name", "value"), [("a,b", 1), ("c", "")])
    assert read_table(path) == [["name", "value"], ["a,b", "1"], ["c", ""]]


def test_table_in_a_missing_folder_is_an_error(tmp_path):
    with pytest.raises(FileNotFoundError):
        reports.write_table(tmp_path / "missing" / "table.csv", ("name",), [])


def recorded_frames(count):
    """Frames at 25 per second that arrive 0.1 seconds after their capture."""
    return [RecordedFrame(number, number / 25, number / 25 + 0.1)
            for number in range(1, count + 1)]


def test_skipped_frames_get_the_detection_before_and_the_command_in_force():
    recorded = recorded_frames(7)
    first, second = vision_result(2, DRIVE), vision_result(5, SLOW)
    # DRIVE went out just before frame 3 arrived, and STOP just before frame 4.
    changes = [(0.21, DRIVE), (0.25, STOP), (0.31, SLOW)]
    frame_reports = reports.report_frames(recorded, [first, second], changes)
    assert [report.command for report in frame_reports] == [
        STOP, DRIVE, DRIVE, STOP, SLOW, SLOW, SLOW]
    assert [report.detection for report in frame_reports] == [
        None, first.detection, first.detection, first.detection,
        second.detection, second.detection, second.detection]


def test_reports_without_frames_or_results():
    assert reports.report_frames([], [vision_result(1, DRIVE)], []) == []
    assert reports.report_frames(recorded_frames(2), [], []) == [
        reports.FrameReport(None, STOP)] * 2


def test_frame_file_has_time_frame_wheel_and_speed(tmp_path):
    path = tmp_path / "frames.csv"
    frame_reports = [reports.FrameReport(None, command)
                     for command in (STOP, Command(62.34, 33), STOP)]
    reports.write_frames(path, recorded_frames(3), frame_reports)
    assert read_table(path) == [
        ["time", "frame", "wheel", "speed"],
        ["0.000", "1", "50.0", "0.0"],
        ["0.040", "2", "62.3", "33.0"],
        ["0.080", "3", "50.0", "0.0"],
    ]


def test_frame_file_of_an_empty_run_has_only_the_header(tmp_path):
    path = tmp_path / "frames.csv"
    reports.write_frames(path, [], [])
    assert read_table(path) == [list(reports.FRAME_HEADER)]


def test_frames_during_a_vision_stall_show_the_stop_that_was_sent(tmp_path):
    """FR-039: the speed of a frame matches the command that the car was getting.

    Vision hangs after a few frames. When the freshness window is over, the
    control stage sends STOP until vision is back. The frame that vision hung on
    is then stale, and its STOP also counts for the frames that were skipped.
    """
    source = FakeSource(interval=0.02)
    unblock = threading.Event()
    recorded, car = [], FakeCar()

    def stalling_detect(number):
        if number >= 10:
            unblock.wait(5.0)
        return FakeDetection(number)

    pipeline = Pipeline(source, stalling_detect, drive, car,
                        lambda frame: recorded.append(
                            RecordedFrame(frame.number, frame.captured_at, frame.received_at)))
    run_time = config.FRESHNESS_WINDOW + 1.0
    pipeline.start()
    try:
        time.sleep(run_time)
    finally:
        unblock.set()
        source.release.set()
        pipeline.stop()
    path = tmp_path / "frames.csv"
    reports.write_frames(path, recorded, reports.report_frames(
        recorded, pipeline.results, pipeline.command_changes))

    stop_times = [moment for moment, command in car.sent if command == STOP]
    drive_times = [moment for moment, command in car.sent if command == DRIVE]
    stall_start = max(drive_times)
    # Frames taken well after the last DRIVE was sent, while only STOP went out.
    stalled = [frame.number for frame in recorded
               if stall_start + 0.1 < frame.captured_at < stall_start + 0.6]
    assert stalled and any(stall_start < moment for moment in stop_times)
    speeds = {int(row[1]): float(row[3]) for row in read_table(path)[1:]}
    wrong = [number for number in stalled if speeds[number] != STOP.speed]
    assert not wrong, f"{len(wrong)} of {len(stalled)} frames of the stall have a wrong speed"


@pytest.mark.parametrize("board", ["2", "4"])
def test_turns_file_has_a_row_for_each_turn(tmp_path, board):
    """FR-034, with a car that moves exactly along the dashed line."""
    tracker = tracked(load_track(board), 2.5)
    path = tmp_path / "turns.csv"
    reports.write_turns(path, tracker.turns, 0.0)
    with open(path, newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))

    assert [int(row["turn"]) for row in rows] == list(range(1, len(tracker.turns) + 1))
    laps = [int(row["lap"]) for row in rows]
    first_lap = [row["direction"] for row, lap in zip(rows, laps) if lap == 1]
    second_lap = [row["direction"] for row, lap in zip(rows, laps) if lap == 2]
    assert len(first_lap) == 6
    assert second_lap == first_lap
    assert max(laps) == 3
    for row, lap in zip(rows, laps):
        assert row["slowed_by_memory"] == "no"  # nobody used the memory here
        assert float(row["end_time"]) > float(row["start_time"])
        assert float(row["end_distance_cm"]) > float(row["start_distance_cm"])
        assert int(row["degrees"]) >= config.TURN_DEGREES_MIN


def test_turns_file_without_turns_has_only_the_header(tmp_path):
    path = tmp_path / "turns.csv"
    reports.write_turns(path, [], 0.0)
    assert len(read_table(path)) == 1


def test_timing_file_is_relative_and_marks_what_was_not_sent(tmp_path):
    path = tmp_path / "timing.csv"
    reports.write_timing(path, [
        vision_result(1, DRIVE, 100.0, (0.1, 0.02, 0.003)),
        vision_result(4, STOP, 100.5, (0.1, 0.02, None), seen=False),
    ], 99.5)
    assert read_table(path) == [
        ["frame", "captured", "received", "processed", "dispatched", "dashed_line"],
        ["1", "0.500000", "0.600000", "0.620000", "0.623000", "1"],
        ["4", "1.000000", "1.100000", "1.120000", "", "0"],
    ]


def test_timing_file_of_an_empty_run_has_only_the_header(tmp_path):
    path = tmp_path / "timing.csv"
    reports.write_timing(path, [], 0.0)
    assert len(read_table(path)) == 1


def test_overlay_video_draws_only_where_there_is_a_result(tmp_path):
    original, drawn = tmp_path / "original.mp4", tmp_path / "overlay.mp4"
    gray = np.full((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), 128, np.uint8)
    write_video(original, [gray] * 3)
    reports.write_overlay_video(original, drawn, [
        reports.FrameReport(None, STOP), reports.FrameReport(seen_detection(), DRIVE),
        reports.FrameReport(lost_detection(), STOP)])

    differences = [cv2.absdiff(before, after).max()
                   for before, after in zip(video_frames(original), video_frames(drawn))]
    assert len(differences) == 3
    assert differences[0] < 20  # only compression noise
    assert min(differences[1:]) > 100


@pytest.mark.parametrize("seen, percentage", [
    ([], 0.0), ([True], 100.0), ([False, False], 0.0), ([True, False, True, True], 75.0),
])
def test_line_visibility(seen, percentage):
    detections = [FakeDetection(None, is_seen) for is_seen in seen]
    assert reports.line_visibility(detections) == percentage


def test_percentiles():
    assert reports.percentiles([]) == []
    assert reports.percentiles([7.0]) == [7.0, 7.0, 7.0]
    assert reports.percentiles(list(range(101))) == [50.0, 95.0, 99.0]


def test_latency_lines_use_only_commands_based_on_the_result():
    results = [vision_result(number, DRIVE, number, (0.1, 0.02, 0.001)) for number in range(3)]
    results.append(vision_result(3, STOP, 3.0, (9.0, 9.0, None)))
    assert reports.latency_lines(results, 7) == [
        "Latency video link (ms): p50 100.0, p95 100.0, p99 100.0",
        "Latency vision (ms): p50 20.0, p95 20.0, p99 20.0",
        "Latency command (ms): p50 1.0, p95 1.0, p99 1.0",
        "Latency end to end (ms): p50 121.0, p95 121.0, p99 121.0",
        "Processed frames without a command: 1",
        "Dropped frames: 7",
    ]


def test_latency_lines_without_results_still_report_dropped_frames():
    lines = reports.latency_lines([], 0)
    assert len(lines) == 6
    assert lines[-1] == "Dropped frames: 0"


# --- The true frame rate of a video -------------------------------------------

def recorded_at(*moments):
    return [RecordedFrame(number, moment, moment) for number, moment in enumerate(moments, 1)]


@pytest.mark.parametrize("moments, rate", [
    ((5.0, 5.1, 5.2, 5.3), 10.0), ((), 30.0), ((5.0,), 30.0), ((5.0, 5.0), 30.0)],
    ids=["ten per second", "no frame", "one frame", "no time between"])
def test_true_frame_rate(moments, rate):
    assert reports.true_frame_rate(recorded_at(*moments), 30.0) == pytest.approx(rate)


def test_changed_frame_rate_keeps_all_frames(tmp_path):
    path = tmp_path / "video.mp4"
    writer = open_video_writer(path, 30.0, (320, 180))
    for _number in range(12):
        writer.write(np.full((180, 320, 3), 90, np.uint8))
    writer.release()
    change_frame_rate(path, 11.5)
    video = cv2.VideoCapture(str(path))
    assert video.get(cv2.CAP_PROP_FPS) == pytest.approx(11.5, abs=0.01)
    video.release()
    assert count_frames(path) == 12
    assert [file.name for file in tmp_path.iterdir()] == ["video.mp4"]


def test_original_video_with_missing_frames_is_an_error(tmp_path):
    write_video(tmp_path / "original.mp4", [np.zeros((360, 640, 3), np.uint8)] * 2)
    frame_reports = [reports.FrameReport(None, STOP)] * 3
    with pytest.raises(OSError, match="fewer frames"):
        reports.write_overlay_video(tmp_path / "original.mp4", tmp_path / "overlay.mp4",
                                    frame_reports)
    (tmp_path / "overlay.mp4").unlink()  # fails on Windows if the file was left open


@pytest.mark.parametrize("size", [(0, 0), (640, 0), (0, 360)])
def test_video_without_a_picture_is_refused(size):
    with pytest.raises(ValueError, match="no picture"):
        check_shape(size)
