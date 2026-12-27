"""Opens, checks and writes video files."""

from __future__ import annotations

from pathlib import Path

import cv2

import config

VIDEO_CODEC = "mp4v"
ASPECT_TOLERANCE = 0.02  # videos 7 and 8 are 848x478, slightly off 16:9


def open_video(path: Path) -> cv2.VideoCapture:
    """Open a recorded video of the car camera."""
    video = cv2.VideoCapture(str(path))
    if not video.isOpened():
        raise FileNotFoundError(f"Could not open the video {path}")
    check_shape(video_size(video))
    return video


def check_shape(size: tuple) -> None:
    """Refuse a picture that is not 16:9, because the camera model is made for that."""
    width, height = size
    if abs(width / height - config.FRAME_WIDTH / config.FRAME_HEIGHT) > ASPECT_TOLERANCE:
        raise ValueError(f"The video is {width}x{height}, but the camera model is for 16:9")


def video_size(video: cv2.VideoCapture) -> tuple:
    return (int(video.get(cv2.CAP_PROP_FRAME_WIDTH)), int(video.get(cv2.CAP_PROP_FRAME_HEIGHT)))


def read_frames(video: cv2.VideoCapture):
    """Yield the time in seconds and the picture of every remaining frame."""
    has_frame, image = video.read()
    while has_frame:
        yield video.get(cv2.CAP_PROP_POS_MSEC) / 1000, image
        has_frame, image = video.read()


def open_video_writer(path: Path, frame_rate: float, size: tuple) -> cv2.VideoWriter:
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*VIDEO_CODEC), frame_rate, size)
    if not writer.isOpened():
        raise OSError(f"Could not write the video {path}")
    return writer
