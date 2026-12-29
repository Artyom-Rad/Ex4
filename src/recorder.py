"""Records every frame that arrives, without holding up the driving."""

from __future__ import annotations

import queue
import threading
from dataclasses import dataclass
from pathlib import Path

import cv2

import config
from frames import Frame
from video_files import open_video_writer


@dataclass(frozen=True)
class RecordedFrame:
    """The times of one frame, in seconds of perf_counter. Its picture is in the video."""

    number: int
    captured_at: float
    received_at: float


class VideoRecorder:
    """Writes the original video in its own thread.

    Unlike vision, the recording must not skip frames, so it uses a normal queue.
    """

    def __init__(self, path: Path, frame_rate: float):
        self.frames = []  # one RecordedFrame for each frame, without the picture
        self._path = path
        self._frame_rate = frame_rate
        self._waiting = queue.Queue()
        self._error = None
        self._thread = threading.Thread(target=self._write_frames, daemon=True)
        self._thread.start()

    def add(self, frame: Frame) -> None:
        """Take one frame. Writing it happens later, so this never waits for the disk."""
        self.frames.append(RecordedFrame(frame.number, frame.captured_at, frame.received_at))
        image = frame.image
        height, width = image.shape[:2]
        if width > config.RECORDING_WIDTH_MAX:
            size = (config.RECORDING_WIDTH_MAX, round(height * config.RECORDING_WIDTH_MAX / width))
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        self._waiting.put(image)

    def close(self) -> None:
        """Wait until everything is written."""
        self._waiting.put(None)
        self._thread.join()
        if self._error is not None:
            raise self._error

    def _write_frames(self) -> None:
        # The writer needs the size of the picture, so it is made with the first frame.
        writer = None
        try:
            image = self._waiting.get()
            while image is not None:
                if writer is None:
                    writer = open_video_writer(self._path, self._frame_rate, image.shape[1::-1])
                writer.write(image)
                image = self._waiting.get()
        except Exception as error:
            self._error = error
            # Keep emptying the queue, or the pictures would fill the memory.
            while self._waiting.get() is not None:
                pass
        finally:
            if writer is not None:
                writer.release()
