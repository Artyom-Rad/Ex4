"""STD category 7: the files of a run. They come from real runs of the simulate mode."""

import csv
import json
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

import config
import main
import reports
from commands import Command
from recorder import RecordedFrame
from simulator import Simulator
from track import load_track
from video_tools import count_frames

RUN_SECONDS = 2.5
BOARD = "2"
pytestmark = pytest.mark.integration


def read_rows(path):
    with open(path, newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def run_simulate(folder, seconds=RUN_SECONDS, close_windows=lambda: None, slow_picture=0.0,
                 options=()):
    """Run the real simulate mode without a window, and note what the simulator did."""
    record = SimpleNamespace(sent=[], advances=[], simulator=None, folder=None)
    real_send, real_init = Simulator.send, Simulator.__init__
    real_picture, real_advance = Simulator.take_picture, Simulator.advance_to

    def noting_init(simulator, *arguments, **options):
        real_init(simulator, *arguments, **options)
        record.simulator = simulator  # the last one, because warm_up makes one before
        record.start = simulator._time
        record.sent.clear()
        record.advances.clear()

    def noting_send(simulator, command):
        real_send(simulator, command)
        record.sent.append((simulator._sent_commands[-1][0], command)
                           if simulator._sent_commands else (simulator._clock(), command))

    def noting_advance(simulator, end_time):
        record.advances.append(end_time)
        real_advance(simulator, end_time)

    def picture(simulator):
        time.sleep(slow_picture)
        return real_picture(simulator)

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(config, "OUTPUT_FOLDER", folder)
        patch.setattr(cv2, "destroyAllWindows", close_windows)
        patch.setattr(Simulator, "__init__", noting_init)
        patch.setattr(Simulator, "send", noting_send)
        patch.setattr(Simulator, "advance_to", noting_advance)
        patch.setattr(Simulator, "take_picture", picture)
        patch.setattr(sys, "argv", ["main.py", "simulate", "--board", BOARD, "--no-window",
                                    "--seconds", str(seconds), *options])
        arguments = main.parse_arguments()
        try:
            arguments.run(arguments)
        finally:
            record.folder = next(folder.iterdir())
    return record


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    return run_simulate(tmp_path_factory.mktemp("run"))


@pytest.fixture(scope="module")
def rows(run):
    return read_rows(run.folder / "frames.csv")


def video_rate(path):
    video = cv2.VideoCapture(str(path))
    rate = video.get(cv2.CAP_PROP_FPS)
    video.release()
    return rate


def test_run_saves_valid_files(run):
    """TC-LOG-001: A run saves two playable videos, three tables, a summary and settings."""
    names = {path.name for path in run.folder.iterdir()}
    assert names == {"original.mp4", "overlay.mp4", "frames.csv", "timing.csv", "turns.csv",
                     "summary.txt", "metadata.json"}
    for name in ("original.mp4", "overlay.mp4"):
        video = cv2.VideoCapture(str(run.folder / name))
        was_read, image = video.read()
        video.release()
        assert was_read
        assert image.shape == (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3)


def test_rows_match_the_video_frames(run, rows):
    """TC-LOG-002: frames.csv has one row for each frame of both videos."""
    assert len(rows) > 0.5 * RUN_SECONDS * config.FRAME_RATE
    assert count_frames(run.folder / "original.mp4") == len(rows)
    assert count_frames(run.folder / "overlay.mp4") == len(rows)


def test_table_format(rows):
    """TC-LOG-003: The columns are time, frame, wheel, speed, with numbers from 0 to 100."""
    assert list(rows[0]) == ["time", "frame", "wheel", "speed"]
    for row in rows:
        assert 0 <= float(row["wheel"]) <= 100
        assert 0 <= float(row["speed"]) <= 100


def test_times_increase_without_gaps(rows):
    """TC-LOG-004: Times start at 0 and increase, and no frame number is missing."""
    times = [float(row["time"]) for row in rows]
    assert times[0] == 0.0
    assert (np.diff(times) > 0).all()
    assert [int(row["frame"]) for row in rows] == list(range(1, len(rows) + 1))


@pytest.mark.stress
def test_table_is_complete_with_many_commands(tmp_path):
    """TC-LOG-005: 1000 command changes per second do not damage or misplace a row."""
    frames = [RecordedFrame(number, number / 30, number / 30 + 0.125) for number in range(1, 301)]
    changes = [(number / 1000, Command(number % 101, number % 21)) for number in range(11_000)]
    path = tmp_path / "frames.csv"
    reports.write_frames(path, frames, reports.report_frames(frames, [], changes))
    rows = read_rows(path)
    assert [int(row["frame"]) for row in rows] == list(range(1, 301))
    for frame, row in zip(frames, rows):
        in_force = [command for moment, command in changes if moment <= frame.received_at][-1]
        assert (float(row["wheel"]), float(row["speed"])) == (in_force.steering, in_force.speed)


def test_table_and_video_last_equally_long(run, rows):
    """TC-LOG-006: At normal load, table and video differ by less than 0.15 s at the end."""
    rate = video_rate(run.folder / "original.mp4")
    assert rate == pytest.approx(config.FRAME_RATE, abs=0.01)
    assert float(rows[-1]["time"]) == pytest.approx((len(rows) - 1) / rate, abs=0.15)


@pytest.mark.hardware
def test_table_and_video_agree_on_a_slow_computer(tmp_path):
    """TC-LOG-007: With 60 ms for each picture, the video still plays at the true speed."""
    record = run_simulate(tmp_path, slow_picture=0.06)
    rows = read_rows(record.folder / "frames.csv")
    driven = float(rows[-1]["time"])
    played = (len(rows) - 1) / video_rate(record.folder / "original.mp4")
    assert played == pytest.approx(driven, abs=0.15), (
        f"{driven:.2f} s of driving play in {played:.2f} s")


def test_table_has_the_commands_that_were_sent(run, rows):
    """TC-LOG-008: Wheel and speed of each used frame equal the command the simulator got."""
    timing = [row for row in read_rows(run.folder / "timing.csv") if row["dispatched"]]
    row_of = {row["frame"]: row for row in rows}
    logged = [(row_of[row["frame"]]["wheel"], row_of[row["frame"]]["speed"]) for row in timing]
    sent = iter([(f"{command.steering:.1f}", f"{command.speed:.1f}")
                 for _moment, command in run.sent])
    assert len(logged) > 10
    # Repeats lie between them, so the logged commands are a part of the sent ones, in order.
    missing = [values for values in logged if values not in sent]
    assert missing == []


def test_sent_commands_explain_the_final_position(run):
    """TC-LOG-009: Replaying the sent commands at the same times leads to the same state."""
    real = run.simulator
    # The physics steps depend on the times of the frames, so these are repeated too.
    again = Simulator(load_track(BOARD), clock=lambda: run.start)
    again._sent_commands.extend(run.sent)
    for end_time in run.advances:
        again.advance_to(end_time)
    assert real.state.speed > 0
    assert again.state == real.state


def test_summary_agrees_with_the_tables(run, rows):
    """TC-LOG-010: The counts in summary.txt equal the rows of the tables."""
    summary = dict(line.split(": ", 1) for line in
                   (run.folder / "summary.txt").read_text(encoding="utf-8").splitlines())
    assert int(summary["Frames recorded"]) == len(rows)
    assert int(summary["Frames processed"]) == len(read_rows(run.folder / "timing.csv"))
    assert int(summary["Turns"]) == len(read_rows(run.folder / "turns.csv"))
    assert int(summary["Times the car left the lane"]) == run.simulator.left_lane_count
    assert summary["Error"] == "none"


def test_video_has_the_required_name(run):
    """TC-LOG-011: The camera video is called original.mp4, as README.md says."""
    names = sorted(path.name for path in run.folder.glob("*.mp4"))
    assert names == ["original.mp4", "overlay.mp4"]


def test_run_saves_metadata(run):
    """TC-LOG-012: A JSON file records board, frame rate, speeds and seed of the run."""
    files = list(run.folder.glob("*.json"))
    assert files, "no metadata file, and summary.txt holds none of the settings"
    saved = json.loads(files[0].read_text(encoding="utf-8"))
    assert (saved["mode"], saved["board"], saved["seconds"]) == ("simulate", BOARD, RUN_SECONDS)
    assert (saved["turn_speed"], saved["straight_speed"]) == (
        config.TURN_SPEED, config.STRAIGHT_SPEED)
    assert (saved["camera_frame_rate"], saved["noise_seed"]) == (
        config.FRAME_RATE, config.NOISE_SEED)


def test_files_are_saved_without_gui_support(tmp_path):
    """TC-LOG-013: --no-window saves the run with an OpenCV that has no windows."""
    def no_windows():
        raise cv2.error("The function is not implemented. Rebuild the library with Windows")

    problem = None
    try:
        record = run_simulate(tmp_path, 0.5, no_windows)
        saved = {path.name for path in record.folder.iterdir()}
    except cv2.error as error:
        problem = error
        saved = {path.name for path in next(tmp_path.iterdir()).iterdir()}
    assert "frames.csv" in saved, f"only {sorted(saved)} saved, because of: {problem}"
