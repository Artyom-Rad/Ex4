"""Driving by hand with the keyboard. It also is the first test of the link."""

from __future__ import annotations

import threading
from datetime import datetime

import cv2
import numpy as np

import config
from car_link import CarLink, throttle_byte
from frames import LatestSlot

KEY_ESCAPE = 27
QUIT_KEYS = ("q", chr(KEY_ESCAPE))
WINDOW_NAME = "Manual driving (click here first)"
HELP_TEXT = """Click the video window and use an English keyboard layout.
  A / D      steer left / right
  C          center the steering
  W          drive forward
  S          drive backward
  + / -      raise / lower the forward speed, also while driving
  SPACE      stop, keep the steering
  X          stop and center the steering
  P          save a screenshot in the output folder
  Q / ESC    quit and stop the car"""
WINDOW_TEXT = "A/D steer  C center  W/S drive  SPACE stop  X full stop  P photo  Q quit"


BYTE_MAX = 0xFF


class ManualDriver:
    """Keeps the steering and throttle that the keys chose, and repeats them."""

    def __init__(self, link: CarLink):
        self.steering = config.CENTER_BYTE
        self.throttle = config.STOP_BYTE
        # What W sends. It starts at the speed limit, and only the + key can raise it.
        self.forward_byte = throttle_byte(config.SPEED_LIMIT)
        self._link = link
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._repeat_command, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        """End the repeating. The thread stops the car before it ends."""
        self._stop_event.set()
        self._thread.join()

    def press(self, key: str) -> None:
        """Change the command. Keys without a meaning are ignored."""
        if key == "a":
            self.steering = step_toward(self.steering, config.STEERING_BYTE_LEFT)
        elif key == "d":
            self.steering = step_toward(self.steering, config.STEERING_BYTE_RIGHT)
        elif key == "w":
            self.throttle = self.forward_byte
        elif key == "s":
            self.throttle = config.BACKWARD_BYTE
        elif key == " ":
            self.throttle = config.STOP_BYTE
        elif key == "c":
            self.steering = config.CENTER_BYTE
        elif key == "x":
            self.steering, self.throttle = config.CENTER_BYTE, config.STOP_BYTE
        elif key in ("+", "="):  # = is the + key without Shift
            self._change_forward_byte(_forward_limit())
        elif key in ("-", "_"):
            self._change_forward_byte(config.STOP_BYTE)

    @property
    def speed_text(self) -> str:
        """The chosen forward speed. It is the byte that is sent, not a measured speed."""
        limit = _forward_limit()
        percent = 100 * (self.forward_byte - config.STOP_BYTE) / (limit - config.STOP_BYTE)
        text = f"speed {self.forward_byte} (0x{self.forward_byte:02X})  {percent:.0f}%"
        return text + "  MAXIMUM" if self.forward_byte == limit else text

    def _change_forward_byte(self, target: int) -> None:
        """One step. A car that drives forward changes its speed at once."""
        is_forward = self.throttle == self.forward_byte != config.STOP_BYTE
        self.forward_byte = step_toward(self.forward_byte, target, config.MANUAL_THROTTLE_STEP)
        if is_forward:
            self.throttle = self.forward_byte

    def _repeat_command(self) -> None:
        """Send at a fixed rate that does not depend on the video or the keys."""
        try:
            while not self._stop_event.wait(1 / config.COMMAND_REPEAT_RATE):
                self._link.send_bytes(self.steering, self.throttle)
        finally:
            self._link.stop()


def _forward_limit() -> int:
    """The last byte on the forward side of the stop byte."""
    return BYTE_MAX if config.FORWARD_BYTE > config.STOP_BYTE else 0


def step_toward(value: int, target: int, step_size: int = config.MANUAL_STEERING_STEP) -> int:
    """One step closer to the target, which may be the smaller or the larger byte."""
    difference = target - value
    step = min(abs(difference), step_size)
    return value + step if difference > 0 else value - step


def drive_manually(source, link: CarLink, stop_requested: threading.Event) -> None:
    """Show the video and drive by the keys, until Q, Ctrl+C or the end of the stream."""
    print(HELP_TEXT)
    newest_frame = LatestSlot()
    stream_ended, quit_event = threading.Event(), threading.Event()

    def capture() -> None:
        try:
            frame = source.read()
            while frame is not None and not quit_event.is_set():
                newest_frame.put(frame)
                frame = source.read()
        finally:
            stream_ended.set()

    driver = ManualDriver(link)
    capture_thread = threading.Thread(target=capture, daemon=True)
    capture_thread.start()
    driver.start()
    picture = np.zeros((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), np.uint8)
    try:
        key, is_open = "", True
        while not (key in QUIT_KEYS or not is_open or stream_ended.is_set()
                   or stop_requested.is_set()):
            frame = newest_frame.take(timeout=0)
            if frame is not None:
                picture = draw_status(frame.image, driver)
            cv2.imshow(WINDOW_NAME, picture)
            code = cv2.waitKey(10)
            is_open = cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) >= 1
            # The higher bits hold keys such as Shift. waitKey gives -1 without a key.
            key = chr(code & 0xFF).lower() if code != -1 else ""
            if key == "p":
                save_screenshot(picture)
            driver.press(key)
    finally:
        # First the stop. Printing can hang while text in the terminal is selected.
        driver.stop()
        print(f"Last forward {driver.speed_text}")
        if stream_ended.is_set():
            print("The video stream ended")
        quit_event.set()
        # The caller closes the source, which is not safe during a read.
        capture_thread.join(config.THREAD_STOP_TIMEOUT)
        cv2.destroyAllWindows()


def draw_status(image: np.ndarray, driver: ManualDriver) -> np.ndarray:
    """A copy of the frame in window size, with the bytes that are sent and the keys."""
    picture = cv2.resize(image, (config.FRAME_WIDTH, config.FRAME_HEIGHT))
    lines = (f"steering {driver.steering}  throttle {driver.throttle}", WINDOW_TEXT,
             f"{driver.speed_text}   +/- change")
    for number, text in enumerate(lines, start=1):
        cv2.putText(picture, text, (10, 24 * number), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return picture


def save_screenshot(picture: np.ndarray) -> None:
    config.OUTPUT_FOLDER.mkdir(parents=True, exist_ok=True)
    path = config.OUTPUT_FOLDER / f"camera_feed_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
    if not cv2.imwrite(str(path), picture):
        raise OSError(f"Could not write the screenshot {path}")
    print(f"Saved {path}")
