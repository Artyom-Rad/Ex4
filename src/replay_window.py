"""The window of the video mode: choose a video, watch the progress, open the result.

The work runs in its own thread, so that the window keeps answering meanwhile. Only the
thread of the window touches the window. The worker leaves its news in a VideoJob, and the
window looks there several times a second.
"""

from __future__ import annotations

import os
import threading
import tkinter as tk
import webbrowser
from pathlib import Path
from tkinter import filedialog, ttk
from typing import Callable, Optional

from video_files import VideoResult

LOOK_EVERY_MS = 100  # how often the window looks at the progress of the worker
FILE_TYPES = [("Videos", "*.mp4 *.mov *.avi *.mkv *.m4v"), ("All files", "*.*")]
EXPLANATION = ("Choose a video from the camera of the car (16:9). The program finds the lane\n"
               "in every frame and draws the lane center, the wheel and the speed.")


class ReplayCancelled(Exception):
    """The user closed the window while a video was being processed."""


class VideoJob:
    """Processes one video in the background.

    process(path, on_progress) does the work. It calls on_progress(done, total) after each
    frame and returns a VideoResult.
    """

    def __init__(self, path: Path, process: Callable[[Path, Callable], VideoResult]):
        self.share_done = 0.0  # from 0 to 1
        self.result: Optional[VideoResult] = None
        self.error: Optional[Exception] = None
        self._path = path
        self._process = process
        self._is_cancelled = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @property
    def is_running(self) -> bool:
        return self._thread.is_alive()

    def cancel(self) -> None:
        """Stop after the current frame, and wait until the files are closed."""
        self._is_cancelled.set()
        self._thread.join()

    def _run(self) -> None:
        try:
            self.result = self._process(self._path, self._note_progress)
        except Exception as error:  # shown in the window, which must stay open
            self.error = error

    def _note_progress(self, done: int, total: int) -> None:
        if self._is_cancelled.is_set():
            raise ReplayCancelled("The window was closed")
        # Some files do not say how many frames they have, or say too few.
        self.share_done = min(1.0, done / total) if total > 0 else 0.0


class ReplayWindow:
    """One button to upload a video, a progress bar, and two buttons for the result."""

    def __init__(self, root: tk.Tk, process: Callable[[Path, Callable], VideoResult]):
        self._root = root
        self._process = process
        self._job: Optional[VideoJob] = None
        self._result: Optional[VideoResult] = None
        root.title("Video replay")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)

        frame = ttk.Frame(root, padding=16)
        frame.grid()
        ttk.Label(frame, text=EXPLANATION).grid(columnspan=2, sticky="w")
        self.upload_button = ttk.Button(frame, text="Upload video...", command=self.upload)
        self.upload_button.grid(columnspan=2, sticky="ew", pady=(12, 6))
        self.progress = ttk.Progressbar(frame, length=460, maximum=1.0)
        self.progress.grid(columnspan=2, sticky="ew")
        self.status = ttk.Label(frame, text="No video yet", wraplength=460)
        self.status.grid(columnspan=2, sticky="w", pady=6)
        self.overlay_button = ttk.Button(frame, text="Open overlay", state="disabled",
                                         command=lambda: self._open(self._result.overlay_path))
        self.overlay_button.grid(row=4, column=0, sticky="ew", padx=(0, 4))
        self.folder_button = ttk.Button(
            frame, text="Open folder", state="disabled",
            command=lambda: self._open(self._result.overlay_path.parent))
        self.folder_button.grid(row=4, column=1, sticky="ew", padx=(4, 0))

    def upload(self) -> None:
        """Ask for a file and start to process it. Nothing happens if none is chosen."""
        name = filedialog.askopenfilename(parent=self._root, title="Upload a video",
                                          filetypes=FILE_TYPES)
        if name:
            self.start(Path(name))

    def start(self, path: Path) -> None:
        self._result = None
        # One video at a time, so that two results never mix in the window.
        for button in (self.upload_button, self.overlay_button, self.folder_button):
            button.configure(state="disabled")
        self.progress.configure(value=0.0)
        self.status.configure(text=f"{path.name}: reading")
        self._job = VideoJob(path, self._process)
        self._root.after(LOOK_EVERY_MS, self._look_at_job, path.name)

    def close(self) -> None:
        if self._job is not None:
            self._job.cancel()
        self._root.destroy()

    def _look_at_job(self, name: str) -> None:
        # Read before the numbers, so that the last ones are never missed.
        is_running = self._job.is_running
        self.progress.configure(value=self._job.share_done)
        if is_running:
            self.status.configure(text=f"{name}: {self._job.share_done:.0%}")
            self._root.after(LOOK_EVERY_MS, self._look_at_job, name)
            return
        self.upload_button.configure(state="normal")
        if self._job.error is not None:
            self.progress.configure(value=0.0)
            self.status.configure(text=f"{name} was not processed. {self._job.error}")
            return
        self._result = self._job.result
        self.progress.configure(value=1.0)
        self.status.configure(text=self._result.describe())
        self.overlay_button.configure(state="normal")
        self.folder_button.configure(state="normal")

    def _open(self, path: Path) -> None:
        """Open a file or a folder with the program that the computer uses for it."""
        path = path.resolve()
        try:
            if os.name == "nt":
                os.startfile(path)  # takes the path itself, so Hebrew names work too
            else:
                webbrowser.open(path.as_uri())
        except OSError as error:
            self.status.configure(text=f"Could not open {path}. {error}")


def show_replay_window(process: Callable[[Path, Callable], VideoResult]) -> None:
    """Open the window, and return when the user closes it."""
    root = tk.Tk()
    ReplayWindow(root, process)
    root.mainloop()
