"""Measures how late the video of the real car is, with the motor switched off.

The screen changes between black and white, and the camera of the car looks at it. The
time until the change is in the video is the video delay. With each change the front
wheels also turn from one side to the other. A phone that films the screen and the
wheels together shows how late the wheels are.
"""

from __future__ import annotations

import random
import threading
import time
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

import config
from car_link import CarLink

WINDOW_NAME = "Latency test (any key stops)"
INSTRUCTIONS = """The motor stays off, but the front wheels turn from side to side. Lift the car.
Run 1: hold the camera of the car close to the middle of the screen. The result is printed.
Run 2: film the screen and the front wheels together with a phone, in slow motion if possible."""


@dataclass(frozen=True)
class Brightness:
    """How bright one frame of the video is."""

    captured_at: float
    value: float


class Screen:
    """A window that fills the screen with black or white."""

    def __init__(self):
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.setWindowProperty(WINDOW_NAME, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)

    def show(self, is_white: bool) -> None:
        cv2.imshow(WINDOW_NAME, np.full((90, 160), 255 if is_white else 0, np.uint8))
        cv2.waitKey(1)

    def is_key_pressed(self) -> bool:
        """True for any key. waitKey also lets the window draw itself."""
        return cv2.waitKey(1) != -1

    def close(self) -> None:
        cv2.destroyAllWindows()


def measure_latency(source, link: CarLink, screen, stop_requested: threading.Event,
                    flash_count: int = config.FLASH_COUNT) -> list:
    """Change the screen many times. Returns the video delay of each change that was seen."""
    frames, is_done = [], threading.Event()

    def watch() -> None:
        # In its own thread, because reading waits for the next frame of the camera.
        while not is_done.is_set():
            frame = source.read()
            if frame is None:
                stop_requested.set()  # the stream was lost
                return
            frames.append(Brightness(frame.captured_at, _middle_brightness(frame.image)))

    watcher = threading.Thread(target=watch, daemon=True)
    watcher.start()
    flashes = []
    try:
        screen.show(False)
        _keep_steering(link, config.STEERING_BYTE_LEFT, screen, stop_requested)
        for number in range(flash_count):
            if stop_requested.is_set():
                break
            is_white = number % 2 == 0
            steering = config.STEERING_BYTE_RIGHT if is_white else config.STEERING_BYTE_LEFT
            flashes.append(time.perf_counter())
            link.send_bytes(steering, config.STOP_BYTE)
            screen.show(is_white)
            _keep_steering(link, steering, screen, stop_requested)
    finally:
        link.stop()
        is_done.set()
        # The caller closes the source, which is not safe during a read.
        watcher.join(config.THREAD_STOP_TIMEOUT)
    return find_video_delays(flashes, frames)


def _keep_steering(link: CarLink, steering: int, screen, stop_requested) -> None:
    """Repeat the command until the next change. The time varies, so that the changes
    fall on different moments between two frames."""
    end_time = time.perf_counter() + config.FLASH_PAUSE + random.uniform(0, 0.4)
    while time.perf_counter() < end_time and not stop_requested.is_set():
        time.sleep(1 / config.COMMAND_REPEAT_RATE)
        link.send_bytes(steering, config.STOP_BYTE)
        if screen.is_key_pressed():
            stop_requested.set()


def _middle_brightness(image: np.ndarray) -> float:
    """Mean brightness of the middle of a frame, where the screen is."""
    height, width = image.shape[:2]
    return float(image[height // 3:2 * height // 3, width // 3:2 * width // 3].mean())


def find_video_delays(flashes: list, frames: list) -> list:
    """The value of VIDEO_DELAY that fits each change of the screen that was seen."""
    if len(frames) < 2:
        return []
    interval = float(np.median(np.diff([frame.captured_at for frame in frames])))
    delays = []
    for shown_at in flashes:
        seen_at = _time_seen(shown_at, frames)
        if seen_at is not None:
            # captured_at was calculated with the present VIDEO_DELAY, so the difference
            # is its error. On average a change falls in the middle between two frames.
            error = seen_at - shown_at - interval / 2 - config.SCREEN_DELAY
            delays.append(config.VIDEO_DELAY + error)
    return delays


def _time_seen(shown_at: float, frames: list) -> Optional[float]:
    """Capture time of the first frame that shows a change, or None if none does."""
    # If VIDEO_DELAY is set too large, the change seems to be seen before it was shown.
    earliest = shown_at - config.VIDEO_DELAY
    latest = earliest + config.FLASH_PAUSE
    before = [frame.value for frame in frames if earliest - 0.2 <= frame.captured_at <= earliest]
    during = [frame for frame in frames if earliest < frame.captured_at < latest]
    if not before or not during:
        return None
    old, new = np.median(before), during[-1].value
    if abs(new - old) < config.FLASH_CONTRAST_MIN:
        return None
    halfway = (old + new) / 2
    return next(frame.captured_at for frame in during
                if (frame.value > halfway) == (new > halfway))


def describe(delays: list, flash_count: int) -> str:
    """The result as text."""
    if len(delays) < flash_count / 2:
        return (f"The camera saw only {len(delays)} of {flash_count} changes, so there is no "
                "result. This is normal in run 2. In run 1, hold the camera closer to the screen.")
    low, middle, high = np.percentile(delays, [10, 50, 90])
    return (f"The camera saw {len(delays)} of {flash_count} changes\n"
            f"Video delay (s): median {middle:.3f}, 80% between {low:.3f} and {high:.3f}\n"
            f"Result: VIDEO_DELAY = {middle:.2f}")
