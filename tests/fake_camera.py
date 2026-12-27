"""A stand-in for cv2.VideoCapture, so that no stream is opened."""

import ctypes
import os

import cv2
import numpy as np


OPTIONS_VARIABLE = "OPENCV_FFMPEG_CAPTURE_OPTIONS"


def ffmpeg_options():
    """The options as FFmpeg in OpenCV sees them: on Windows through msvcrt."""
    if os.name != "nt":
        return os.environ.get(OPTIONS_VARIABLE)
    read_variable = ctypes.cdll.msvcrt["getenv"]
    read_variable.restype = ctypes.c_char_p
    value = read_variable(OPTIONS_VARIABLE.encode())
    return None if value is None else value.decode()


class FakeCapture:
    def __init__(self, images=None, opened=True, frame_rate=30.0, decodes=True,
                 size=(640, 360), stream_times=()):
        """Gives the images one by one. Then grab fails, as with a lost stream."""
        if images is None:
            images = [np.zeros((360, 640, 3), np.uint8)] * 3
        self.images = list(images)
        self.opened = opened
        self.frame_rate = frame_rate
        self.decodes = decodes
        self.size = size
        self.stream_times = list(stream_times)  # in milliseconds, one for each frame
        self._stream_time = 0.0  # without times, the stream has no clock
        self.settings = {}
        self.released = False
        self.arguments = None
        self.options_at_opening = None
        self.delay = None  # called in each grab
        self._image = None

    def __call__(self, *arguments):
        """Takes the place of the class, so this object is the opened stream."""
        self.arguments = arguments
        self.options_at_opening = ffmpeg_options()
        return self

    def isOpened(self):
        return self.opened

    def set(self, setting, value):
        self.settings[setting] = value

    def get(self, setting):
        return {cv2.CAP_PROP_FPS: self.frame_rate,
                cv2.CAP_PROP_FRAME_WIDTH: self.size[0],
                cv2.CAP_PROP_FRAME_HEIGHT: self.size[1],
                cv2.CAP_PROP_POS_MSEC: self._stream_time}[setting]

    def grab(self):
        if self.delay is not None:
            self.delay()
        if not self.images:
            return False
        self._image = self.images.pop(0)
        if self.stream_times:
            self._stream_time = self.stream_times.pop(0)
        return True

    def retrieve(self):
        return (True, self._image) if self.decodes else (False, None)

    def release(self):
        self.released = True
