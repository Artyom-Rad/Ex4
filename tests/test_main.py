import contextlib
import csv
import io
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

import config
import main
import reports
from car_link import UdpLink, throttle_byte
from controller import Controller
from car_model import CarState
from commands import STOP
from detection import LineDetector
from fake_camera import FakeCapture
from frames import Frame
from link_tools import STOP_PACKET, RecordingLink, UdpReceiver, assert_ends_stopped
from recorder import VideoRecorder
from simulator import SimulatedCamera, Simulator
from track import available_tracks, load_track
from video_tools import count_frames, video_frames, write_video

VIDEO_FRAMES = 10
VIDEO_FRAME_RATE = 25.0  # of write_video in video_tools.py
RUN_FILES = ["frames.csv", "metadata.json", "original.mp4", "overlay.mp4", "summary.txt",
             "timing.csv", "turns.csv"]


def parse(monkeypatch, *options):
    monkeypatch.setattr(sys, "argv", ["main.py", *options])
    return main.parse_arguments()


def test_default_options(monkeypatch):
    arguments = parse(monkeypatch, "simulate")
    assert (arguments.board, arguments.seconds, arguments.no_window) == ("2", 30.0, False)
    assert (arguments.turn_speed, arguments.straight_speed) == (
        config.TURN_SPEED, config.STRAIGHT_SPEED)


@pytest.mark.parametrize("options", [
    [], ["fly"], ["simulate", "--board", "3"], ["simulate", "--seconds", "long"],
    ["simulate", "--turn-speed", "fast"], ["simulate", "--straight-speed"],
])
def test_invalid_options_are_rejected(monkeypatch, options):
    with pytest.raises(SystemExit):
        parse(monkeypatch, *options)


def read_rows(path):
    with open(path, newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


class SimulationRun:
    """What one real run of the simulate mode did."""

    def __init__(self):
        self.decide_calls = []  # capture time and time of the decision
        self.decided = []
        self.speed_settings = []
        self.sent = []  # time and command
        self.pipeline = self.controller = None
        self.arrival_times = {}  # by frame number
        self.folder = None
        self.printed = ""


@pytest.fixture(scope="module")
def simulation(tmp_path_factory):
    """One run of 2.5 seconds on board 2, shared by all tests of its files."""
    record = SimulationRun()
    real_send, real_save_run = Simulator.send, main.save_run
    real_stop = Simulator.stop

    class RecordingController(Controller):
        def __init__(self, turn_speed, straight_speed, map_memory):
            record.speed_settings.append((turn_speed, straight_speed))
            super().__init__(turn_speed, straight_speed, map_memory)

        def decide(self, detection, captured_at, now):
            record.decide_calls.append((captured_at, now))
            record.decided.append(super().decide(detection, captured_at, now))
            return record.decided[-1]

    def recording_send(simulator, command):
        record.sent.append((time.perf_counter(), command))
        real_send(simulator, command)

    def recording_stop(simulator):
        # The last frame can arrive after this stop, and then its row has the stop.
        record.sent.append((time.perf_counter(), STOP))
        real_stop(simulator)

    def keeping_save_run(run_folder, recorder, pipeline, controller, more_lines, **options):
        record.pipeline, record.controller = pipeline, controller
        record.arrival_times = {frame.number: frame.received_at for frame in recorder.frames}
        real_save_run(run_folder, recorder, pipeline, controller, more_lines, **options)

    output = tmp_path_factory.mktemp("simulation")
    printed = io.StringIO()
    main.warm_up()  # done here, so that its frames are not recorded as decisions
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(main, "warm_up", lambda: None)
        patch.setattr(config, "OUTPUT_FOLDER", output)
        patch.setattr(main, "Controller", RecordingController)
        patch.setattr(main, "save_run", keeping_save_run)
        patch.setattr(Simulator, "send", recording_send)
        patch.setattr(Simulator, "stop", recording_stop)
        arguments = parse(patch, "simulate", "--seconds", "2.5", "--no-window",
                          "--turn-speed", "23", "--straight-speed", "37")
        with contextlib.redirect_stdout(printed):
            main.simulate(arguments)
    folders = list(output.glob("*_board_2"))
    assert len(folders) == 1
    record.folder, record.printed = folders[0], printed.getvalue()
    return record


def summary_of(simulation):
    """The lines of summary.txt as a dictionary."""
    lines = (simulation.folder / "summary.txt").read_text(encoding="utf-8").splitlines()
    return dict(line.split(": ", 1) for line in lines)


def test_simulate_saves_all_files_and_prints_the_summary(simulation):
    assert sorted(path.name for path in simulation.folder.iterdir()) == RUN_FILES
    assert len(read_rows(simulation.folder / "timing.csv")) > 3
    summary = (simulation.folder / "summary.txt").read_text(encoding="utf-8")
    assert summary in simulation.printed
    assert "Times the car left the lane: 0" in simulation.printed
    assert "Full laps inside the lane: 0" in simulation.printed
    assert "Laps estimated from the motion: 0" in simulation.printed


def test_the_controller_gets_the_capture_time_of_the_frame(simulation):
    assert simulation.decide_calls
    assert all(now - captured_at >= config.VIDEO_DELAY
               for captured_at, now in simulation.decide_calls)


def test_speed_options_reach_the_controller(simulation):
    """FR-019: the operator sets the turn speed without a change of the code."""
    assert simulation.speed_settings == [(23.0, 37.0)]
    assert simulation.decided
    assert {command.speed for command in simulation.decided} <= {0.0, 23.0, 37.0}


def test_timing_log_has_every_stage_in_increasing_order(simulation):
    """FR-031"""
    rows = read_rows(simulation.folder / "timing.csv")
    assert len(rows) == len(simulation.pipeline.results)
    dispatched_count = 0
    for row, result in zip(rows, simulation.pipeline.results):
        moments = [float(row[name]) for name in ("captured", "received", "processed")]
        if row["dispatched"] != "":
            moments.append(float(row["dispatched"]))
            dispatched_count += 1
        else:
            # A newer result came first, or the frame was too old and the car got a stop.
            # How many there are depends on the computer, so the number is not checked.
            assert result.command in (None, STOP)
        assert moments == sorted(moments)
    assert dispatched_count > 0


def test_latency_in_the_summary_matches_the_timing_log(simulation):
    """FR-032: recalculated from timing.csv, which is rounded to microseconds."""
    rows = read_rows(simulation.folder / "timing.csv")
    end_to_end = [float(row["dispatched"]) - float(row["captured"])
                  for row in rows if row["dispatched"] != ""]
    expected = 1000 * np.percentile(end_to_end, (50, 95, 99))
    shown = summary_of(simulation)["Latency end to end (ms)"].split(", ")
    assert [part.split()[0] for part in shown] == ["p50", "p95", "p99"]
    assert [float(part.split()[1]) for part in shown] == pytest.approx(expected, abs=0.06)


def test_dropped_frames_in_the_summary_match_the_logs(simulation):
    """FR-032: a recorded frame was processed, dropped, or still waiting at the end."""
    summary = summary_of(simulation)
    recorded = len(read_rows(simulation.folder / "frames.csv"))
    processed = len(read_rows(simulation.folder / "timing.csv"))
    dropped = int(summary["Dropped frames"])
    assert recorded - processed - dropped in (0, 1)
    assert int(summary["Frames recorded"]) == recorded
    assert int(summary["Frames processed"]) == processed


def test_line_visibility_matches_the_timing_log(simulation):
    """FR-033"""
    rows = read_rows(simulation.folder / "timing.csv")
    visibility = 100 * sum(int(row["dashed_line"]) for row in rows) / len(rows)
    assert summary_of(simulation)["Line visibility"] == f"{visibility:.1f}%"


def test_turns_file_has_a_row_for_each_turn_of_the_run(simulation):
    """FR-034"""
    turns = simulation.controller.lap_tracker.turns
    rows = read_rows(simulation.folder / "turns.csv")
    assert [row["direction"] for row in rows] == [turn.direction for turn in turns]
    assert all(row["slowed_by_memory"] == "no" for row in rows)
    assert summary_of(simulation)["Turns"] == str(len(turns))


def test_both_videos_play_and_cover_the_whole_run(simulation):
    """FR-035"""
    original = count_frames(simulation.folder / "original.mp4")
    overlay = count_frames(simulation.folder / "overlay.mp4")
    assert original == overlay == simulation.pipeline.captured_count > 20


def test_overlay_video_differs_from_the_original(simulation):
    """FR-035"""
    pairs = zip(video_frames(simulation.folder / "original.mp4"),
                video_frames(simulation.folder / "overlay.mp4"))
    changed = sum(cv2.absdiff(before, after).max() > 100 for before, after in pairs)
    assert changed >= 0.8 * simulation.pipeline.captured_count


def test_frame_file_has_a_row_for_each_video_frame_at_its_rate(simulation):
    """FR-039"""
    rows = read_rows(simulation.folder / "frames.csv")
    assert list(rows[0]) == ["time", "frame", "wheel", "speed"]
    assert len(rows) == count_frames(simulation.folder / "original.mp4")
    assert [int(row["frame"]) for row in rows] == list(range(1, len(rows) + 1))
    times = [float(row["time"]) for row in rows]
    assert times == sorted(times) and times[0] == 0.0
    # A busy computer takes fewer pictures, and the video then gets the rate that was reached.
    video = cv2.VideoCapture(str(simulation.folder / "original.mp4"))
    frame_rate = video.get(cv2.CAP_PROP_FPS)
    video.release()
    assert times[-1] == pytest.approx((len(rows) - 1) / frame_rate,
                                      rel=config.FRAME_RATE_ERROR_MAX + 0.01)


def test_frame_file_values_match_the_commands_sent(simulation):
    """FR-039. A skipped frame has the command that was in force when it arrived."""
    command_of_frame = {}
    for result in simulation.pipeline.results:
        if result.dispatched_at is not None:
            # The last command that reached the car when this result was dispatched.
            command_of_frame[result.frame_number] = [
                command for moment, command in simulation.sent
                if moment <= result.dispatched_at][-1]
        elif result.command is not None:
            command_of_frame[result.frame_number] = STOP  # the result was stale
    assert command_of_frame

    for row in read_rows(simulation.folder / "frames.csv"):
        number = int(row["frame"])
        if number in command_of_frame:
            possible = [command_of_frame[number]]
        else:
            # Two commands, because the test notes the times a moment earlier.
            arrived_at = simulation.arrival_times[number]
            possible = [STOP] + [command for moment, command in simulation.sent
                                 if moment <= arrived_at]
            possible = possible[-2:]
        assert (row["wheel"], row["speed"]) in [
            (f"{command.steering:.1f}", f"{command.speed:.1f}")
            for command in possible], f"frame {number}"


def saved_run(output_folder):
    """The folder of the only run, after a check that its videos are complete."""
    folder = next(output_folder.glob("*_board_2"))
    frame_count = len(read_rows(folder / "frames.csv"))
    assert frame_count > 0
    assert count_frames(folder / "original.mp4") == frame_count
    assert count_frames(folder / "overlay.mp4") == frame_count
    assert (folder / "timing.csv").exists() and (folder / "turns.csv").exists()
    return folder


def test_ctrl_c_still_saves_the_files(monkeypatch, tmp_path):
    drawn = []

    def interrupted_show(window_name, picture):
        drawn.append(None)
        if len(drawn) == 10:
            signal.raise_signal(signal.SIGINT)
        time.sleep(0.03)
        return True

    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(main, "show", interrupted_show)
    main.simulate(parse(monkeypatch, "simulate", "--seconds", "20"))

    assert len(drawn) == 10
    assert (saved_run(tmp_path) / "summary.txt").exists()


def test_failing_stage_still_saves_the_files_and_raises(monkeypatch, tmp_path):
    real_detect = LineDetector.detect
    calls = []

    def failing_detect(detector, image):
        calls.append(None)
        if len(calls) == 10:
            raise RuntimeError("detector broke")
        return real_detect(detector, image)

    monkeypatch.setattr(config, "WARM_UP_FRAMES", 0)  # they would be counted too
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(LineDetector, "detect", failing_detect)
    with pytest.raises(RuntimeError, match="detector broke"):
        main.simulate(parse(monkeypatch, "simulate", "--seconds", "20", "--no-window"))
    saved_run(tmp_path)


def test_benchmark_mode_runs_all_boards_and_videos(monkeypatch, tmp_path):
    calls = []
    videos = tmp_path / "videos"
    videos.mkdir()
    for name in ("b.mp4", "a.mp4", "notes.txt"):
        (videos / name).touch()
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    monkeypatch.setattr(config, "VIDEOS_FOLDER", videos)
    monkeypatch.setattr(main, "run_benchmark", lambda *arguments: calls.append(arguments))
    arguments = parse(monkeypatch, "benchmark")
    arguments.run(arguments)

    boards, paths, seconds, report_path = calls[0]
    assert boards == available_tracks()
    assert paths == [videos / "a.mp4", videos / "b.mp4"]
    assert seconds == config.RACE_SECONDS
    assert report_path.parent.name.endswith("_benchmark") and report_path.parent.is_dir()


@pytest.fixture
def short_video(tmp_path):
    """Ten frames of a simulated car driving along the top straight."""
    track = load_track("4")
    camera = SimulatedCamera(track)
    path = tmp_path / "drive.mp4"
    positions = track.points_at([30 + number for number in range(VIDEO_FRAMES)])
    write_video(path, (camera.render(CarState(position_x, position_y, 0.0))
                       for position_x, position_y in positions))
    return path


def test_video_mode_saves_an_overlay_of_every_frame(monkeypatch, tmp_path, capsys, short_video):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    arguments = parse(monkeypatch, "video", str(short_video))
    arguments.run(arguments)

    overlays = list((tmp_path / "output").glob("*_videos/drive_overlay.mp4"))
    assert len(overlays) == 1
    originals, drawn = list(video_frames(short_video)), list(video_frames(overlays[0]))
    assert len(originals) == len(drawn) == VIDEO_FRAMES
    assert drawn[0].shape == originals[0].shape
    # Something was drawn, so the difference is more than compression noise.
    assert cv2.absdiff(originals[0], drawn[0]).max() > 100
    assert f"{VIDEO_FRAMES} frames, dashed line in 100.0%" in capsys.readouterr().out
    rows = read_rows(overlays[0].parent / "drive_frames.csv")
    assert list(rows[0]) == list(reports.FRAME_HEADER)
    assert [int(row["frame"]) for row in rows] == list(range(1, VIDEO_FRAMES + 1))
    times = [float(row["time"]) for row in rows]
    assert times == pytest.approx([number / VIDEO_FRAME_RATE for number in range(VIDEO_FRAMES)],
                                  abs=0.002)


def test_replay_remembers_no_old_lines(monkeypatch, tmp_path, short_video):
    """The car in a recording does not follow our commands, so old lines would be misplaced."""
    settings = []

    class RecordingController(Controller):
        def __init__(self, *arguments):
            settings.append(arguments)
            super().__init__(*arguments)

    monkeypatch.setattr(main, "Controller", RecordingController)
    main.process_video(short_video, tmp_path)
    assert settings == [(config.TURN_SPEED, config.STRAIGHT_SPEED, config.RECORDED_VIDEO_MEMORY)]


def test_replay_with_an_unusable_frame_rate_plays_at_the_rate_of_the_camera(
        monkeypatch, tmp_path, short_video):
    real_capture = cv2.VideoCapture

    class WithoutRate:
        def __init__(self, path):
            self._video = real_capture(path)

        def __getattr__(self, name):
            return getattr(self._video, name)

        def get(self, setting):
            return 0.0 if setting == cv2.CAP_PROP_FPS else self._video.get(setting)

    monkeypatch.setattr(cv2, "VideoCapture", WithoutRate)
    result = main.process_video(short_video, tmp_path)
    monkeypatch.undo()
    overlay = cv2.VideoCapture(str(result.overlay_path))
    assert overlay.get(cv2.CAP_PROP_FPS) == pytest.approx(config.FRAME_RATE)
    overlay.release()


def test_missing_video_file_is_reported(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    with pytest.raises(FileNotFoundError):
        main.process_videos(parse(monkeypatch, "video", str(tmp_path / "missing.mp4")))


def test_videos_with_the_same_name_are_rejected(monkeypatch, tmp_path, short_video):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    with pytest.raises(ValueError):
        main.process_videos(parse(monkeypatch, "video", str(short_video), str(short_video)))


def test_video_of_another_shape_is_rejected(tmp_path):
    path = tmp_path / "square.mp4"
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 25, (400, 400))
    writer.write(np.zeros((400, 400, 3), np.uint8))
    writer.release()
    with pytest.raises(ValueError):
        main.process_video(path, tmp_path / "overlay.mp4")


@pytest.mark.parametrize("seconds", ["0", "-3", "nan", "inf"])
def test_impossible_run_times_are_rejected(monkeypatch, seconds):
    with pytest.raises(SystemExit):
        parse(monkeypatch, "simulate", "--seconds", seconds)


def test_tables_are_saved_even_if_the_video_cannot_be_written(monkeypatch, tmp_path):
    def failing_writer(path, frame_rate, size):
        raise OSError("no video codec")

    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr("recorder.open_video_writer", failing_writer)
    with pytest.raises(OSError):
        main.simulate(parse(monkeypatch, "simulate", "--seconds", "0.6", "--no-window"))
    folder = next(tmp_path.glob("*_board_2"))
    assert {path.name for path in folder.iterdir()} == {
        "frames.csv", "metadata.json", "summary.txt", "timing.csv", "turns.csv"}


def test_second_ctrl_c_while_saving_is_ignored(monkeypatch, tmp_path):
    real_save_tables = main.save_tables

    def interrupted_save_tables(*arguments):
        signal.raise_signal(signal.SIGINT)
        real_save_tables(*arguments)

    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(main, "save_tables", interrupted_save_tables)
    handler = signal.getsignal(signal.SIGINT)
    main.simulate(parse(monkeypatch, "simulate", "--seconds", "0.6", "--no-window"))
    assert sorted(path.name for path in next(tmp_path.glob("*_board_2")).iterdir()) == RUN_FILES
    assert signal.getsignal(signal.SIGINT) is handler


def test_video_survives_when_a_table_cannot_be_written(monkeypatch, tmp_path):
    def failing_tables(*arguments):
        raise PermissionError("the file is open in another program")

    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(main, "save_tables", failing_tables)
    handler = signal.getsignal(signal.SIGINT)
    with pytest.raises(PermissionError):
        main.simulate(parse(monkeypatch, "simulate", "--seconds", "0.6", "--no-window"))
    assert count_frames(next(tmp_path.glob("*_board_2/original.mp4"))) > 0
    assert signal.getsignal(signal.SIGINT) is handler  # Ctrl+C works again


# --- The modes of the real car: drive and manual -----------------------------

@pytest.fixture(scope="module")
def straight_picture():
    """What the car sees on a straight, so that autonomous driving moves."""
    track = load_track("4")
    position_x, position_y = track.points_at([30])[0]
    return SimulatedCamera(track).render(CarState(position_x, position_y, 0.0))


def use_fake_camera(monkeypatch, tmp_path, picture, frame_count=1000, **settings):
    """The camera of the car gives this picture 25 times a second."""
    capture = FakeCapture([picture] * frame_count, frame_rate=25.0, **settings)
    capture.delay = lambda: time.sleep(0.04)
    real_capture = cv2.VideoCapture

    def open_stream_or_file(source, *arguments):
        """Only the stream is faked: the saved video files are read for real."""
        if str(source).startswith("rtsp://"):
            return capture(source, *arguments)
        return real_capture(source, *arguments)

    monkeypatch.setattr(cv2, "VideoCapture", open_stream_or_file)
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    return capture


def send_to(monkeypatch, receiver):
    """--send reaches a receiver on this computer instead of the car."""
    monkeypatch.setattr(main, "UdpLink", lambda: UdpLink("127.0.0.1", receiver.port))


def forbid_sending(monkeypatch):
    def forbidden(*arguments):
        raise AssertionError("a dry run made a UDP link or a socket")

    monkeypatch.setattr(main, "UdpLink", forbidden)
    monkeypatch.setattr(socket, "socket", forbidden)


def run_mode(monkeypatch, *options):
    arguments = parse(monkeypatch, *options)
    arguments.run(arguments)


def drive_summary(tmp_path):
    return next((tmp_path / "output").glob("*_car/summary.txt")).read_text(encoding="utf-8")


def test_default_options_of_drive_and_manual(monkeypatch):
    drive = parse(monkeypatch, "drive")
    assert (drive.send, drive.video, drive.seconds) == (False, None, config.RACE_SECONDS)
    assert not drive.no_window
    manual = parse(monkeypatch, "manual")
    assert (manual.send, manual.video) == (False, None)


@pytest.mark.parametrize("mode", ["drive", "manual"])
def test_sending_with_a_recorded_video_is_rejected(monkeypatch, capsys, mode):
    with pytest.raises(SystemExit):
        parse(monkeypatch, mode, "--send", "--video", "drive.mp4")
    assert "not allowed with" in capsys.readouterr().err


@pytest.mark.parametrize("options", [
    ["drive", "--seconds", "0"], ["drive", "--turn-speed", "101"],
    ["drive", "--straight-speed", "-1"], ["drive", "--video"], ["manual", "--seconds", "5"],
])
def test_invalid_options_of_the_car_modes_are_rejected(monkeypatch, options):
    with pytest.raises(SystemExit):
        parse(monkeypatch, *options)


@pytest.mark.parametrize("options", [
    ["drive", "--no-window"], ["drive", "--no-window", "--send"], ["manual"],
    ["manual", "--send"],
])
def test_stream_that_does_not_open_makes_and_sends_no_packet(monkeypatch, tmp_path,
                                                             straight_picture, options):
    """FR-001"""
    use_fake_camera(monkeypatch, tmp_path, straight_picture, opened=False)
    links = []
    monkeypatch.setattr(main, "UdpLink", lambda: links.append("udp"))
    monkeypatch.setattr(main, "DryRunLink", lambda: links.append("dry"))
    with pytest.raises(ConnectionError, match=config.STREAM_ADDRESS):
        run_mode(monkeypatch, *options)
    assert links == []


@pytest.mark.parametrize("mode", ["drive", "manual"])
def test_missing_video_of_a_dry_run_is_reported(monkeypatch, tmp_path, mode):
    forbid_sending(monkeypatch)
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    with pytest.raises(FileNotFoundError):
        run_mode(monkeypatch, mode, "--video", str(tmp_path / "missing.mp4"))


def test_dry_run_of_drive_with_the_camera_opens_no_socket(monkeypatch, tmp_path, capsys,
                                                          straight_picture):
    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture)
    forbid_sending(monkeypatch)
    run_mode(monkeypatch, "drive", "--no-window", "--seconds", "1")

    printed = capsys.readouterr().out
    assert "Dry run: nothing is sent to the car" in printed
    # It did decide to drive, at the turn speed.
    assert f"throttle {throttle_byte(config.TURN_SPEED)}" in printed
    assert "none was sent" in printed
    assert "Packets sent to the car: no" in drive_summary(tmp_path)
    assert capture.released


def test_dry_run_of_drive_ends_with_the_video(monkeypatch, tmp_path, capsys, short_video):
    forbid_sending(monkeypatch)
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    start = time.perf_counter()
    run_mode(monkeypatch, "drive", "--video", str(short_video), "--no-window")

    assert time.perf_counter() - start < 20  # far less than the 60 seconds of a race
    assert f"Frames recorded: {VIDEO_FRAMES}" in drive_summary(tmp_path)
    assert "none was sent" in capsys.readouterr().out


def test_dry_run_of_manual_opens_no_socket(monkeypatch, capsys, short_video, fake_window):
    forbid_sending(monkeypatch)
    run_mode(monkeypatch, "manual", "--video", str(short_video))
    printed = capsys.readouterr().out
    assert "Dry run: nothing is sent to the car" in printed
    assert "The video stream ended" in printed
    assert "none was sent" in printed


def end_by_time(window):
    """Nothing happens, so the time of the run ends it."""


def end_by_a_key(code):
    def press(window):
        if len(window.shown) == 25:
            window.keys.append(code)

    return press


def end_by_ctrl_c(window):
    if len(window.shown) == 25:
        signal.raise_signal(signal.SIGINT)


@pytest.mark.parametrize("ending, seconds, frame_count", [
    (end_by_time, "1.5", 1000),
    (end_by_a_key(ord("q")), "20", 1000),
    (end_by_a_key(ord("Q")), "20", 1000),
    (end_by_a_key(ord("\u05e9")), "20", 1000),  # the A key in a Hebrew layout
    (end_by_ctrl_c, "20", 1000),
    (end_by_time, "20", 30),  # the stream is lost: the camera gives None
], ids=["time over", "q", "upper case q", "hebrew key", "ctrl c", "lost stream"])
def test_autonomous_drive_ends_with_stopped_packets(monkeypatch, tmp_path, straight_picture,
                                                    fake_window, ending, seconds, frame_count):
    """FR-004, over the network."""
    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture, frame_count)
    fake_window.on_wait = ending
    start = time.perf_counter()
    with UdpReceiver() as receiver:
        send_to(monkeypatch, receiver)
        run_mode(monkeypatch, "drive", "--send", "--seconds", seconds)

    assert time.perf_counter() - start < 15
    assert_ends_stopped(receiver.packets)
    # Autonomous driving never drives backward.
    throttles = {packet[config.THROTTLE_OFFSET] for packet in receiver.packets}
    assert all(min(config.STOP_BYTE, config.FORWARD_BYTE) <= throttle
               <= max(config.STOP_BYTE, config.FORWARD_BYTE) for throttle in throttles)
    assert "Packets sent to the car: yes" in drive_summary(tmp_path)
    assert capture.released


def test_failing_stage_of_a_drive_still_stops_the_car(monkeypatch, tmp_path,
                                                      straight_picture):
    real_detect = LineDetector.detect
    calls = []

    def failing_detect(detector, image):
        calls.append(None)
        if len(calls) == 15:
            raise RuntimeError("detector broke")
        return real_detect(detector, image)

    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture)
    # The frames of the warm-up would be counted too, and the drive would never begin.
    monkeypatch.setattr(config, "WARM_UP_FRAMES", 0)
    monkeypatch.setattr(LineDetector, "detect", failing_detect)
    with UdpReceiver() as receiver:
        send_to(monkeypatch, receiver)
        with pytest.raises(RuntimeError, match="detector broke"):
            run_mode(monkeypatch, "drive", "--send", "--no-window")

    assert_ends_stopped(receiver.packets)
    assert capture.released


@pytest.mark.parametrize("frame_count, quit_after", [(1000, 30), (30, None)],
                         ids=["quit key", "lost stream"])
def test_manual_mode_sends_and_ends_stopped(monkeypatch, tmp_path, straight_picture,
                                            fake_window, frame_count, quit_after):
    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture, frame_count)

    def on_wait(window):
        if len(window.shown) == 3:
            window.keys.append(ord("w"))
        if len(window.shown) == quit_after:
            window.keys.append(ord("q"))

    fake_window.on_wait = on_wait
    with UdpReceiver() as receiver:
        send_to(monkeypatch, receiver)
        run_mode(monkeypatch, "manual", "--send")

    assert_ends_stopped(receiver.packets)
    assert capture.released


@pytest.mark.parametrize("code", [
    ord("q"), ord("Q"), ord("a"), ord(" "), 13, 27, 0, ord("\u05e9"), ord("/")])
def test_any_key_stops_a_drive(fake_window, code):
    fake_window.keys.append(code)
    assert main.show("window", np.zeros((36, 64, 3), np.uint8)) is False


def test_drive_goes_on_without_a_key_and_ends_with_the_window(fake_window, monkeypatch):
    picture = np.zeros((36, 64, 3), np.uint8)
    assert main.show("window", picture) is True
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *arguments: 0.0)
    assert main.show("window", picture) is False


@pytest.mark.parametrize("options", [
    ["manual", "--s"], ["manual", "--sen"], ["drive", "--se"], ["drive", "--sen"],
    ["drive", "--sec", "5"], ["drive", "--vid", "drive.mp4"], ["drive", "--no"],
])
def test_abbreviated_options_are_rejected(monkeypatch, options):
    with pytest.raises(SystemExit):
        parse(monkeypatch, *options)


def test_drive_refuses_another_shape_before_anything_is_sent(monkeypatch, tmp_path,
                                                             straight_picture):
    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture, size=(640, 480))
    with UdpReceiver() as receiver:
        send_to(monkeypatch, receiver)
        with pytest.raises(ValueError, match="16:9"):
            run_mode(monkeypatch, "drive", "--send", "--no-window")

    assert receiver.packets == []
    assert capture.released


def test_more_ctrl_c_during_the_stop_and_the_saving_changes_nothing(monkeypatch, tmp_path,
                                                                    straight_picture,
                                                                    fake_window):
    """One Ctrl+C ends the drive, then one comes during the stop and one during saving."""
    presses = []

    class InterruptedLink(RecordingLink):
        def _transmit(self, packet):
            super()._transmit(packet)
            if "stop" not in presses and "drive" in presses and packet == STOP_PACKET:
                presses.append("stop")
                signal.raise_signal(signal.SIGINT)
            return True

    real_save_tables = main.save_tables

    def interrupted_save_tables(*arguments):
        presses.append("saving")
        signal.raise_signal(signal.SIGINT)
        real_save_tables(*arguments)

    def on_wait(window):
        if len(window.shown) == 25:
            presses.append("drive")
            signal.raise_signal(signal.SIGINT)

    use_fake_camera(monkeypatch, tmp_path, straight_picture)
    link = InterruptedLink()
    monkeypatch.setattr(main, "UdpLink", lambda: link)
    monkeypatch.setattr(main, "save_tables", interrupted_save_tables)
    fake_window.on_wait = on_wait
    handler = signal.getsignal(signal.SIGINT)
    run_mode(monkeypatch, "drive", "--send", "--seconds", "20")

    assert presses == ["drive", "stop", "saving"]
    assert_ends_stopped(link.packets)
    folder = next((tmp_path / "output").glob("*_car"))
    assert sorted(path.name for path in folder.iterdir()) == RUN_FILES
    assert signal.getsignal(signal.SIGINT) is handler


def test_ctrl_c_ends_manual_mode_with_stopped_packets(monkeypatch, tmp_path,
                                                      straight_picture, fake_window):
    """The command line connects Ctrl+C to the manual drive."""
    def on_wait(window):
        if len(window.shown) == 3:
            window.keys.append(ord("w"))
        if len(window.shown) == 30:
            signal.raise_signal(signal.SIGINT)

    capture = use_fake_camera(monkeypatch, tmp_path, straight_picture)
    fake_window.on_wait = on_wait
    handler = signal.getsignal(signal.SIGINT)
    with UdpReceiver() as receiver:
        send_to(monkeypatch, receiver)
        run_mode(monkeypatch, "manual", "--send")

    assert_ends_stopped(receiver.packets)
    assert capture.released
    assert signal.getsignal(signal.SIGINT) is handler


def test_drive_with_the_camera_saves_complete_videos(monkeypatch, tmp_path,
                                                     straight_picture):
    """FR-035, with the camera opened as in a real drive."""
    use_fake_camera(monkeypatch, tmp_path, straight_picture)
    run_mode(monkeypatch, "drive", "--no-window", "--seconds", "1")

    folder = next((tmp_path / "output").glob("*_car"))
    assert count_frames(folder / "overlay.mp4") == len(read_rows(folder / "frames.csv"))


# --- Speed limit of the real car ----------------------------------------------

@pytest.mark.parametrize("option", ["--turn-speed", "--straight-speed"])
def test_drive_rejects_a_speed_above_the_limit(monkeypatch, capsys, option):
    with pytest.raises(SystemExit):
        parse(monkeypatch, "drive", option, str(config.SPEED_LIMIT + 1))
    assert "SPEED_LIMIT" in capsys.readouterr().err


def test_drive_starts_within_the_limit_and_the_simulator_is_free(monkeypatch):
    arguments = parse(monkeypatch, "drive")
    assert max(arguments.turn_speed, arguments.straight_speed) <= config.SPEED_LIMIT
    assert parse(monkeypatch, "simulate", "--turn-speed", "90").turn_speed == 90


def test_steering_test_without_send_opens_no_socket(monkeypatch, capsys):
    forbid_sending(monkeypatch)
    answers = iter(["y", "n", "y", "n"])
    monkeypatch.setattr("steering_test.find_steering_ends.__defaults__",
                        (lambda question: next(answers),))
    run_mode(monkeypatch, "steering-test")
    printed = capsys.readouterr().out
    assert "Dry run: nothing is sent to the car" in printed
    assert "none was sent" in printed


# --- Saving, whatever happens -------------------------------------------------

def test_run_is_saved_if_the_windows_cannot_be_closed(monkeypatch, tmp_path):
    def failing_close():
        raise cv2.error("no windows")

    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(main, "show", lambda window_name, picture: time.sleep(0.03) is None)
    monkeypatch.setattr(cv2, "destroyAllWindows", failing_close)
    with pytest.raises(cv2.error):
        main.simulate(parse(monkeypatch, "simulate", "--seconds", "0.6"))
    saved_run(tmp_path)


@pytest.mark.parametrize("is_simulated", [True, False], ids=["simulator", "real car"])
def test_only_a_simulator_video_is_written_again(monkeypatch, tmp_path, is_simulated):
    """All frame times are twice as far apart as the video says."""
    changed = []
    monkeypatch.setattr(main, "change_frame_rate", lambda path, rate: changed.append(rate))
    recorder = VideoRecorder(tmp_path / "original.mp4", config.FRAME_RATE)
    picture = np.full((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), 90, np.uint8)
    for number in range(1, 7):
        moment = 2 * number / config.FRAME_RATE
        recorder.add(Frame(number, picture, moment, moment))
    main.save_run(tmp_path, recorder, main.FixedStepRun(), Controller(), [],
                  is_simulated=is_simulated)
    assert changed == ([pytest.approx(config.FRAME_RATE / 2)] if is_simulated else [])
    assert count_frames(tmp_path / "overlay.mp4") == 6


def test_error_in_a_fixed_step_run_is_written_and_raised(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")

    def fail_after_a_frame(run, simulator, clock, controller, record, seconds, stop_requested):
        record(Frame(1, simulator.take_picture(), 0.0, 0.0))
        raise RuntimeError("broken on purpose")

    monkeypatch.setattr(main, "drive_in_fixed_steps", fail_after_a_frame)
    with pytest.raises(RuntimeError, match="on purpose"):
        run_mode(monkeypatch, "simulate", "--fixed-step")
    summary = next((tmp_path / "output").glob("*/summary.txt")).read_text(encoding="utf-8")
    assert "Error: broken on purpose" in summary


def test_run_without_any_frame_saves_its_tables(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    monkeypatch.setattr(main, "drive_in_fixed_steps", lambda *arguments: None)
    run_mode(monkeypatch, "simulate", "--fixed-step")
    folder = next((tmp_path / "output").iterdir())
    assert read_rows(folder / "frames.csv") == []
    assert not (folder / "overlay.mp4").exists()


def test_ctrl_c_ends_the_steering_test_with_a_closed_link(monkeypatch, capsys):
    forbid_sending(monkeypatch)

    def interrupted(link):
        raise KeyboardInterrupt

    monkeypatch.setattr(main, "find_steering_ends", interrupted)
    run_mode(monkeypatch, "steering-test")
    printed = capsys.readouterr().out
    assert "Stopped by the user" in printed and "none was sent" in printed


@pytest.mark.parametrize("fails", [False, True])
def test_latency_mode_closes_everything(monkeypatch, capsys, fails):
    """With a fake camera and without --send. The measuring itself has its own tests."""
    forbid_sending(monkeypatch)
    capture, closed = FakeCapture(), []
    monkeypatch.setattr(cv2, "VideoCapture", capture)

    class FakeScreen:
        def close(self):
            closed.append("screen")

    def measured(source, link, screen, stop_requested):
        if fails:
            raise RuntimeError("the camera was lost")
        return [0.12] * config.FLASH_COUNT

    monkeypatch.setattr(main, "Screen", FakeScreen)
    monkeypatch.setattr(main, "measure_latency", measured)
    if fails:
        with pytest.raises(RuntimeError):
            run_mode(monkeypatch, "latency-test")
    else:
        run_mode(monkeypatch, "latency-test")
    printed = capsys.readouterr().out
    assert ("VIDEO_DELAY = 0.12" in printed) != fails
    assert closed == ["screen"] and capture.released and "none was sent" in printed


def test_video_without_frames_is_reported(monkeypatch, tmp_path):
    capture = FakeCapture(images=[])
    capture.read = lambda: (False, None)
    real_get = capture.get
    capture.get = lambda setting: 0 if setting == cv2.CAP_PROP_FRAME_COUNT else real_get(setting)
    monkeypatch.setattr(cv2, "VideoCapture", capture)
    with pytest.raises(ValueError, match="no frames"):
        main.process_video(tmp_path / "empty.mp4", tmp_path)
    assert capture.released


def test_benchmark_without_videos_says_so(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    monkeypatch.setattr(config, "VIDEOS_FOLDER", tmp_path / "nothing")
    measured = []
    monkeypatch.setattr(main, "run_benchmark", lambda *arguments: measured.append(arguments))
    run_mode(monkeypatch, "benchmark", "--seconds", "1")
    assert "no videos" in capsys.readouterr().out
    assert measured[0][:2] == (available_tracks(), [])


def test_program_starts_from_the_command_line():
    program = Path(main.__file__)
    result = subprocess.run([sys.executable, str(program), "--help"], capture_output=True,
                            text=True, timeout=60)
    assert result.returncode == 0
    for mode in ("simulate", "drive", "manual", "steering-test", "latency-test", "video",
                 "benchmark"):
        assert mode in result.stdout
