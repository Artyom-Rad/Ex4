import ctypes
import os
import socket
import sys
import time
from pathlib import Path

import cv2
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import car_link
import config
import sources

LOCAL_HOST = "127.0.0.1"
LOCAL_STREAM = f"rtsp://{LOCAL_HOST}:9/live"


@pytest.fixture(scope="session", autouse=True)
def never_reach_the_real_car():
    """Safety rule: no test may send to the car or open its video stream."""
    real_sendto, real_capture = socket.socket.sendto, cv2.VideoCapture

    def local_sendto(own_socket, data, *arguments):
        if arguments[-1][0] != LOCAL_HOST:
            raise AssertionError(f"A test tried to send to {arguments[-1]}")
        return real_sendto(own_socket, data, *arguments)

    def local_capture(source, *arguments):
        if str(source).startswith("rtsp://") and f"//{LOCAL_HOST}" not in str(source):
            raise AssertionError(f"A test tried to open {source}")
        return real_capture(source, *arguments)

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(socket.socket, "sendto", local_sendto)
        patch.setattr(cv2, "VideoCapture", local_capture)
        patch.setattr(config, "CAR_ADDRESS", LOCAL_HOST)
        patch.setattr(config, "STREAM_ADDRESS", LOCAL_STREAM)
        # The default arguments were bound at import, so they are replaced too.
        patch.setattr(car_link.UdpLink.__init__, "__defaults__",
                      (LOCAL_HOST, config.CONTROL_PORT))
        patch.setattr(sources.CarCamera.__init__, "__defaults__", (LOCAL_STREAM,))
        yield


@pytest.fixture(autouse=True)
def forget_stream_options():
    """CarCamera changes the environment of the process. Each test starts without that."""
    yield
    name = "OPENCV_FFMPEG_CAPTURE_OPTIONS"
    os.environ.pop(name, None)
    if os.name == "nt":
        ctypes.cdll.msvcrt._putenv(f"{name}=".encode())


class FakeWindow:
    """Takes the place of the OpenCV window, so that no window opens."""

    def __init__(self):
        self.shown = []  # every picture that was shown
        self.keys = []  # the codes that the next calls of waitKey return
        self.on_wait = None  # called in each waitKey, to add keys or to interrupt
        self.closed_count = 0

    def show(self, window_name, picture):
        self.shown.append(picture.copy())

    def wait_key(self, delay):
        time.sleep(delay / 1000)
        if self.on_wait is not None:
            self.on_wait(self)
        return self.keys.pop(0) if self.keys else -1

    def destroy(self):
        self.closed_count += 1


@pytest.fixture
def fake_window(monkeypatch):
    window = FakeWindow()
    monkeypatch.setattr(cv2, "imshow", window.show)
    monkeypatch.setattr(cv2, "waitKey", window.wait_key)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *arguments: 1.0)
    monkeypatch.setattr(cv2, "destroyAllWindows", window.destroy)
    return window


class FakeClock:
    """A clock that moves only when a test moves it."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def fake_clock():
    return FakeClock()
