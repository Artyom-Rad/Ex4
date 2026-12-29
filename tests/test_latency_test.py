"""The latency test with a simulated camera that looks at a simulated screen."""

import threading
import time

import numpy as np
import pytest

import config
import latency_test
from frames import Frame
from latency_test import Brightness, describe, find_video_delays, measure_latency
from link_tools import STOP_COUNT, STOP_PACKET, RecordingLink

RATE = 25.0


def frames_of(changes, delay, seconds=10.0, low=40.0, high=200.0):
    """Frames of a camera whose video is later than config.VIDEO_DELAY says."""
    frames = []
    for real_time in np.arange(0.0, seconds, 1 / RATE):
        count = sum(change + config.SCREEN_DELAY <= real_time for change in changes)
        # The program believes that the frame was taken VIDEO_DELAY before it arrived.
        believed = real_time + delay - config.VIDEO_DELAY
        frames.append(Brightness(believed, high if count % 2 else low))
    return frames


@pytest.mark.parametrize("delay", [0.05, 0.1, 0.2, 0.3])
def test_finds_the_real_delay(delay):
    changes = list(1.0 + np.arange(8) * 1.013)
    delays = find_video_delays(changes, frames_of(changes, delay))
    assert len(delays) == len(changes)
    assert np.median(delays) == pytest.approx(delay, abs=0.012)


def test_changes_that_the_camera_does_not_see_are_left_out():
    changes = [1.0, 2.0, 3.0]
    assert find_video_delays(changes, frames_of(changes, 0.1, low=100, high=110)) == []
    assert find_video_delays(changes, []) == []


def test_result_needs_at_least_half_of_the_changes():
    assert "VIDEO_DELAY = 0.18" in describe([0.17, 0.18, 0.19], 4)
    assert "Result" not in describe([0.18], 4)


class FakeScreen:
    def __init__(self, stop_after=None):
        self.changes = [(0.0, False)]
        self.stop_after = stop_after

    def show(self, is_white):
        self.changes.append((time.perf_counter(), is_white))

    def is_key_pressed(self):
        return self.stop_after is not None and len(self.changes) > self.stop_after

    def is_white_at(self, moment):
        return [is_white for shown_at, is_white in self.changes if shown_at <= moment][-1]


class FakeCamera:
    """Sees the screen, with a real delay that differs from the setting."""

    def __init__(self, screen, delay, frame_count=10 ** 6):
        self.screen, self.delay, self.left = screen, delay, frame_count

    def read(self):
        time.sleep(1 / RATE)
        self.left -= 1
        if self.left < 0:
            return None
        arrived_at = time.perf_counter()
        is_white = self.screen.is_white_at(arrived_at - self.delay - config.SCREEN_DELAY)
        image = np.full((36, 64, 3), 220 if is_white else 20, np.uint8)
        return Frame(1, image, arrived_at - config.VIDEO_DELAY, arrived_at)


@pytest.fixture(autouse=True)
def short_pauses(monkeypatch):
    monkeypatch.setattr(config, "FLASH_PAUSE", 0.5)
    monkeypatch.setattr(latency_test.random, "uniform", lambda low, high: 0.02)


def run(camera, screen, flash_count=6):
    link, stop_requested = RecordingLink(), threading.Event()
    delays = measure_latency(camera, link, screen, stop_requested, flash_count)
    assert link.packets[-STOP_COUNT:] == [STOP_PACKET] * STOP_COUNT
    assert {packet[config.THROTTLE_OFFSET] for packet in link.packets} == {config.STOP_BYTE}
    return delays, link


def test_whole_run_measures_the_delay_and_turns_the_wheels_with_the_motor_off():
    screen = FakeScreen()
    delays, link = run(FakeCamera(screen, 0.2), screen)
    assert len(delays) == 6
    assert np.median(delays) == pytest.approx(0.2, abs=0.03)
    steering = {packet[config.STEERING_OFFSET] for packet in link.packets}
    assert steering == {config.STEERING_BYTE_LEFT, config.STEERING_BYTE_RIGHT, config.CENTER_BYTE}


def test_key_and_lost_stream_end_the_test_early():
    screen = FakeScreen(stop_after=3)
    run(FakeCamera(screen, 0.1), screen, flash_count=100)
    assert len(screen.changes) < 8
    screen = FakeScreen()
    run(FakeCamera(screen, 0.1, frame_count=20), screen, flash_count=100)
    assert len(screen.changes) < 8


def test_change_without_frames_before_or_after_it_is_left_out():
    frames = [latency_test.Brightness(moment, 0.0) for moment in (10.0, 10.04, 10.08)]
    # The first change is long before the video, and the second one after its end.
    assert latency_test.find_video_delays([5.0, 20.0], frames) == []


def test_screen_fills_the_window_and_sees_a_key(monkeypatch, fake_window):
    calls = []
    monkeypatch.setattr(latency_test.cv2, "namedWindow", lambda *arguments: calls.append("open"))
    monkeypatch.setattr(latency_test.cv2, "setWindowProperty",
                        lambda name, setting, value: calls.append(value))
    screen = latency_test.Screen()
    assert calls == ["open", latency_test.cv2.WINDOW_FULLSCREEN]
    screen.show(True)
    screen.show(False)
    assert [int(picture.mean()) for picture in fake_window.shown] == [255, 0]
    assert not screen.is_key_pressed()
    fake_window.keys.append(ord("q"))
    assert screen.is_key_pressed()
    screen.close()
    assert fake_window.closed_count == 1
