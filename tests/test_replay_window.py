"""The upload button of the video mode. No window is shown: it is made and stays hidden."""

import threading
import time
import tkinter as tk
from pathlib import Path

import numpy as np
import pytest

import config
import main
import replay_window
from replay_window import ReplayCancelled, ReplayWindow, VideoJob
from test_main import VIDEO_FRAMES, parse, short_video  # noqa: F401 (a fixture)
from video_files import VideoResult
from video_tools import count_frames, write_video

RESULT = VideoResult("drive.mp4", 10, 90.0, 80.0, Path("folder/drive_overlay.mp4"))


@pytest.fixture(scope="module")
def shared_root():
    """One Tk for all tests, because making it again and again sometimes fails on Windows."""
    try:
        root = tk.Tk()
    except tk.TclError as error:
        pytest.skip(f"no screen for a window: {error}")
    root.withdraw()
    yield root
    root.destroy()


@pytest.fixture
def root(shared_root):
    window = tk.Toplevel(shared_root)
    window.withdraw()
    yield window
    if window.winfo_exists():
        window.destroy()


def run_until(root, is_done, seconds=20.0):
    """Handle the events of the window, as mainloop does, until something is true."""
    end_time = time.perf_counter() + seconds
    while not is_done():
        assert time.perf_counter() < end_time, "the window never got there"
        root.update()
        time.sleep(0.01)


def state_of(button):
    return str(button.cget("state"))


def is_ready(window):
    return lambda: state_of(window.upload_button) == "normal"


def test_job_reports_progress_and_the_result():
    shares, go_on = [], threading.Event()

    def process(path, on_progress):
        on_progress(1, 4)
        go_on.wait(5)
        on_progress(4, 4)
        return RESULT

    job = VideoJob(Path("drive.mp4"), process)
    while job.share_done == 0:
        time.sleep(0.01)
    shares.append(job.share_done)
    assert job.is_running and job.result is None
    go_on.set()
    while job.is_running:
        time.sleep(0.01)
    assert shares + [job.share_done] == [0.25, 1.0]
    assert job.result is RESULT and job.error is None


@pytest.mark.parametrize("done, total, share", [(5, 0, 0.0), (5, -1, 0.0), (5, 4, 1.0)])
def test_job_accepts_a_file_with_a_wrong_number_of_frames(done, total, share):
    job = VideoJob(Path("drive.mp4"), lambda path, on_progress: on_progress(done, total))
    while job.is_running:
        time.sleep(0.01)
    assert job.error is None
    assert job.share_done == share


def test_cancelled_job_stops_at_the_next_frame():
    frames, started = [], threading.Event()

    def endless(path, on_progress):
        while len(frames) < 5000:  # it ends anyway, so that a broken cancel fails and not hangs
            frames.append(len(frames))
            on_progress(len(frames), 0)
            started.set()
            time.sleep(0.001)

    job = VideoJob(Path("drive.mp4"), endless)
    assert started.wait(5)
    job.cancel()
    assert not job.is_running
    assert isinstance(job.error, ReplayCancelled)


def test_new_window_offers_only_the_upload(root):
    window = ReplayWindow(root, None)
    assert state_of(window.upload_button) == "normal"
    assert state_of(window.overlay_button) == state_of(window.folder_button) == "disabled"


def test_no_chosen_file_changes_nothing(root, monkeypatch):
    monkeypatch.setattr(replay_window.filedialog, "askopenfilename", lambda **options: "")
    window = ReplayWindow(root, None)
    window.upload_button.invoke()
    assert state_of(window.upload_button) == "normal"
    assert window.status.cget("text") == "No video yet"


@pytest.mark.unit
def test_buttons_are_locked_while_a_video_is_processed(root):
    """TC-VID-004: No second video can start while one is processed."""
    go_on = threading.Event()

    def process(path, on_progress):
        on_progress(1, 2)
        go_on.wait(10)
        return RESULT

    window = ReplayWindow(root, process)
    window.start(Path("drive.mp4"))
    run_until(root, lambda: "50%" in window.status.cget("text"))
    assert float(window.progress.cget("value")) == 0.5
    assert {state_of(button) for button in (
        window.upload_button, window.overlay_button, window.folder_button)} == {"disabled"}
    go_on.set()
    run_until(root, is_ready(window))
    assert window.status.cget("text") == RESULT.describe()


def window_with_result(root, overlay_path):
    result = VideoResult("drive.mp4", 10, 90.0, 80.0, overlay_path)
    window = ReplayWindow(root, lambda path, on_progress: result)
    window.start(Path("drive.mp4"))
    run_until(root, is_ready(window))
    return window


class FakeSystem:
    """Takes the place of os in the window, so that nothing is really opened."""

    def __init__(self, name, startfile=None):
        self.name = name
        self.startfile = startfile


@pytest.mark.parametrize("name", ["drive_overlay.mp4", "סרטון_overlay.mp4"])
@pytest.mark.parametrize("system", ["nt", "posix"])
def test_result_buttons_open_the_overlay_and_its_folder(root, monkeypatch, tmp_path, system,
                                                        name):
    opened = []
    monkeypatch.setattr(replay_window, "os", FakeSystem(system, opened.append))
    monkeypatch.setattr(replay_window.webbrowser, "open", opened.append)
    overlay = tmp_path / name
    window = window_with_result(root, overlay)
    window.overlay_button.invoke()
    window.folder_button.invoke()
    expected = [overlay.resolve(), overlay.resolve().parent]
    assert opened == (expected if system == "nt" else [path.as_uri() for path in expected])


def test_result_that_cannot_be_opened_is_reported(root, monkeypatch, tmp_path):
    def fail(path):
        raise OSError("no program for this file")

    monkeypatch.setattr(replay_window, "os", FakeSystem("nt", fail))
    window = window_with_result(root, tmp_path / "gone.mp4")
    window.overlay_button.invoke()
    assert "no program for this file" in window.status.cget("text")


@pytest.mark.unit
def test_failure_is_shown_and_another_video_can_follow(root):
    """TC-VID-003: A failure is shown in the window, and the next video still works."""
    def process(path, on_progress):
        if path.name == "bad.mp4":
            raise ValueError("The video is 400x400, but the camera model is for 16:9")
        return RESULT

    window = ReplayWindow(root, process)
    window.start(Path("bad.mp4"))
    run_until(root, is_ready(window))
    assert "bad.mp4 was not processed" in window.status.cget("text")
    assert "16:9" in window.status.cget("text")
    assert state_of(window.overlay_button) == "disabled"
    window.start(Path("drive.mp4"))
    run_until(root, is_ready(window))
    assert state_of(window.overlay_button) == "normal"


def test_result_of_the_last_video_is_gone_while_the_next_one_fails(root):
    results = [RESULT, None]

    def process(path, on_progress):
        result = results.pop(0)
        if result is None:
            raise FileNotFoundError("gone")
        return result

    window = ReplayWindow(root, process)
    for _number in range(2):
        window.start(Path("drive.mp4"))
        run_until(root, is_ready(window))
    assert state_of(window.overlay_button) == state_of(window.folder_button) == "disabled"


@pytest.mark.unit
def test_closing_the_window_stops_the_work(root):
    """TC-VID-005: Closing the window stops the work after the current frame."""
    started = threading.Event()

    def endless(path, on_progress):
        for _frame in range(5000):  # ends anyway, so that a broken cancel fails and not hangs
            on_progress(1, 0)
            started.set()
            time.sleep(0.001)

    window = ReplayWindow(root, endless)
    window.start(Path("drive.mp4"))
    assert started.wait(5)
    window.close()
    assert not window._job.is_running
    assert isinstance(window._job.error, ReplayCancelled)
    assert not root.winfo_exists()


def test_closing_an_unused_window(root):
    ReplayWindow(root, None).close()
    assert not root.winfo_exists()


# --- The whole way, with a real video -----------------------------------------

@pytest.mark.integration
@pytest.mark.parametrize("name", ["drive.mp4", "my drive 1.mp4", "סרטון.mp4"])
def test_uploaded_video_is_processed_and_saved(root, monkeypatch, tmp_path, short_video, name):
    """TC-VID-001: Uploading a video shows its progress and gives an overlay and a table."""
    path = short_video.rename(short_video.with_name(name))
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    monkeypatch.setattr(replay_window.filedialog, "askopenfilename",
                        lambda **options: str(path))
    window = ReplayWindow(root, main.process_uploaded_video)
    window.upload_button.invoke()
    run_until(root, is_ready(window))
    assert f"{name}: {VIDEO_FRAMES} frames, dashed line in 100.0%" in window.status.cget("text")
    overlays = list((tmp_path / "output").glob("*_videos/*_overlay.mp4"))
    assert [overlay.name for overlay in overlays] == [f"{path.stem}_overlay.mp4"]
    assert count_frames(overlays[0]) == VIDEO_FRAMES
    assert (overlays[0].parent / f"{path.stem}_frames.csv").is_file()


@pytest.mark.integration
@pytest.mark.parametrize("kind, message", [
    ("missing", "Could not open"), ("text", "Could not open"), ("empty", "Could not open"),
    ("square", "16:9")])
def test_unusable_file_is_reported_and_leaves_no_folder(monkeypatch, tmp_path, kind, message):
    """TC-VID-002: A file that is no usable video is reported and leaves no folder."""
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")
    path = tmp_path / f"{kind}.mp4"
    if kind == "text":
        path.write_text("this is no video", encoding="utf-8")
    elif kind == "empty":
        path.write_bytes(b"")
    elif kind == "square":
        write_video(path, [np.zeros((400, 400, 3), np.uint8)] * 2)
    with pytest.raises((FileNotFoundError, ValueError), match=message):
        main.process_uploaded_video(path, lambda done, total: None)
    assert not (tmp_path / "output").exists()
    path.unlink(missing_ok=True)  # fails on Windows if the file was left open


@pytest.mark.integration
def test_cancelling_leaves_a_playable_part(monkeypatch, tmp_path, short_video):
    """TC-VID-006: A cancelled video leaves an overlay that plays up to that frame."""
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path / "output")

    def cancel_after_four(done, total):
        assert total == VIDEO_FRAMES
        if done == 4:
            raise ReplayCancelled

    with pytest.raises(ReplayCancelled):
        main.process_uploaded_video(short_video, cancel_after_four)
    overlay = next((tmp_path / "output").glob("*_videos/drive_overlay.mp4"))
    assert count_frames(overlay) == 4


def test_video_mode_without_files_opens_the_window(monkeypatch):
    shown = []
    monkeypatch.setattr(replay_window, "show_replay_window", shown.append)
    arguments = parse(monkeypatch, "video")
    arguments.run(arguments)
    assert shown == [main.process_uploaded_video]


def test_window_runs_until_it_is_closed(monkeypatch):
    """show_replay_window makes the window and returns after its main loop ends."""
    calls = []

    class FakeRoot:
        def mainloop(self):
            calls.append("mainloop")

    monkeypatch.setattr(replay_window.tk, "Tk", FakeRoot)
    monkeypatch.setattr(replay_window, "ReplayWindow",
                        lambda root, process: calls.append(process))
    replay_window.show_replay_window("process")
    assert calls == ["process", "mainloop"]
