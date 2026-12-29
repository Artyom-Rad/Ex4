"""Opens, checks and writes video files."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2

import config

VIDEO_CODEC = "mp4v"
ASPECT_TOLERANCE = 0.02  # videos 7 and 8 are 848x478, slightly off 16:9


@dataclass(frozen=True)
class VideoResult:
    """What the video mode found in one video."""

    name: str
    frame_count: int
    line_percent: float  # frames in which the dashed line was found
    border_percent: float  # frames in which a border was found
    overlay_path: Path

    def describe(self) -> str:
        return (f"{self.name}: {self.frame_count} frames, "
                f"dashed line in {self.line_percent:.1f}%, "
                f"borders in {self.border_percent:.1f}%, saved in {self.overlay_path.parent}")


def open_video(path: Path) -> cv2.VideoCapture:
    """Open a recorded video of the car camera."""
    video = cv2.VideoCapture(str(path))
    if not video.isOpened():
        raise FileNotFoundError(f"Could not open the video {path}")
    try:
        check_shape(video_size(video))
    except ValueError:
        video.release()  # Windows would keep the file locked
        raise
    return video


def check_shape(size: tuple) -> None:
    """Refuse a picture that is not 16:9, because the camera model is made for that."""
    width, height = size
    if width <= 0 or height <= 0:
        raise ValueError("The video has no picture")
    if abs(width / height - config.FRAME_WIDTH / config.FRAME_HEIGHT) > ASPECT_TOLERANCE:
        raise ValueError(f"The video is {width}x{height}, but the camera model is for 16:9")


def video_size(video: cv2.VideoCapture) -> tuple:
    return (int(video.get(cv2.CAP_PROP_FRAME_WIDTH)), int(video.get(cv2.CAP_PROP_FRAME_HEIGHT)))


def frame_rate_of(video: cv2.VideoCapture) -> float:
    """The rate of a video, or that of the car camera if the file does not tell a usable one."""
    slowest, fastest = config.FRAME_RATE_RANGE
    frame_rate = video.get(cv2.CAP_PROP_FPS)
    return frame_rate if slowest <= frame_rate <= fastest else config.FRAME_RATE


def read_frames(video: cv2.VideoCapture):
    """Yield the time in seconds and the picture of every remaining frame."""
    has_frame, image = video.read()
    while has_frame:
        yield video.get(cv2.CAP_PROP_POS_MSEC) / 1000, image
        has_frame, image = video.read()


def change_frame_rate(path: Path, frame_rate: float) -> None:
    """Write a video again so that it plays at another rate, with the same frames."""
    changed_path = path.with_name(f"{path.stem}_changed{path.suffix}")
    try:
        video = open_video(path)
        try:
            writer = open_video_writer(changed_path, frame_rate, video_size(video))
            try:
                for _frame_time, image in read_frames(video):
                    writer.write(image)
            finally:
                writer.release()
        finally:
            video.release()
        changed_path.replace(path)
    finally:
        changed_path.unlink(missing_ok=True)  # left over only after an error


def open_video_writer(path: Path, frame_rate: float, size: tuple) -> cv2.VideoWriter:
    """A writer for frames of one size (width, height). Release it, or the file is broken."""
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*VIDEO_CODEC), frame_rate, size)
    if not writer.isOpened():
        raise OSError(f"Could not write the video {path}")
    return writer
