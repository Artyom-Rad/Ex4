import signal
import threading
import time

import cv2
import numpy as np
import pytest

import config
from car_link import UdpLink, build_packet, throttle_byte
from frames import Frame
from link_tools import (STOP_COUNT, STOP_PACKET, RecordingLink, UdpReceiver,
                        assert_ends_stopped, dropping_link, longest_gap)
from manual import (HELP_TEXT, WINDOW_TEXT, ManualDriver, draw_status, drive_manually,
                    save_screenshot)
from shutdown import stop_request

ESCAPE = 27
GAP_LIMIT = 0.25  # generous, the repeat interval is 0.05 seconds


class FakeVideo:
    """Gives frames of changing brightness. It can stall or end."""

    def __init__(self, limit=None, ends=False, stall=2.0):
        self.count = 0
        self._limit = limit
        self._ends = ends
        self._stall = stall

    def read(self):
        if self.count == self._limit:
            if not self._ends:
                time.sleep(self._stall)
            return None
        time.sleep(0.02)
        self.count += 1
        image = np.full((360, 640, 3), self.count % 200, np.uint8)
        return Frame(self.count, image, time.perf_counter(), time.perf_counter())


def press_at(window, actions):
    """Return the code of a key in the given calls of waitKey (10 ms each)."""
    calls = []

    def on_wait(fake):
        calls.append(None)
        if len(calls) in actions:
            fake.keys.append(actions[len(calls)])

    window.on_wait = on_wait


def one_step_toward(start, target):
    return start + config.MANUAL_STEERING_STEP * (1 if target > start else -1)


# The bytes of the car are read from config, because measured values will replace them.
LEFT, RIGHT = config.STEERING_BYTE_LEFT, config.STEERING_BYTE_RIGHT
CENTER, STOPPED = config.CENTER_BYTE, config.STOP_BYTE
FORWARD, BACKWARD = throttle_byte(config.SPEED_LIMIT), config.BACKWARD_BYTE
START = (CENTER + RIGHT) // 2  # a steering between the center and the right end
LEFT_ONCE = one_step_toward(CENTER, LEFT)
RIGHT_ONCE = one_step_toward(CENTER, RIGHT)

# Every row of the key table: the key, then steering and throttle after it,
# starting from a steering to the right and forward.
KEY_TABLE = [
    ("a", one_step_toward(START, LEFT), FORWARD), ("d", one_step_toward(START, RIGHT), FORWARD),
    ("c", CENTER, FORWARD), ("w", START, FORWARD), ("s", START, BACKWARD),
    (" ", START, STOPPED), ("x", CENTER, STOPPED),
]


def drive(source, link):
    """Drive by hand while nobody presses Ctrl+C."""
    drive_manually(source, link, threading.Event())


@pytest.mark.parametrize("key, steering, throttle", KEY_TABLE)
def test_each_key_does_what_the_key_table_says(key, steering, throttle):
    driver = ManualDriver(RecordingLink())
    driver.steering, driver.throttle = START, FORWARD
    driver.press(key)
    assert (driver.steering, driver.throttle) == (steering, throttle)


def test_new_driver_is_centered_and_stopped():
    driver = ManualDriver(RecordingLink())
    assert (driver.steering, driver.throttle) == (CENTER, STOPPED)


def test_forward_from_a_stop():
    driver = ManualDriver(RecordingLink())
    driver.press("w")
    assert driver.throttle == FORWARD


@pytest.mark.parametrize("swapped", [False, True], ids=["as now", "swapped bytes"])
@pytest.mark.parametrize("key, side", [("a", "LEFT"), ("d", "RIGHT")])
def test_steering_keys_go_in_small_steps_to_their_side(monkeypatch, swapped, key, side):
    """A car may need the smaller byte on the other side."""
    if swapped:
        monkeypatch.setattr(config, "STEERING_BYTE_LEFT", RIGHT)
        monkeypatch.setattr(config, "STEERING_BYTE_RIGHT", LEFT)
    limit = getattr(config, f"STEERING_BYTE_{side}")
    driver = ManualDriver(RecordingLink())
    values = [driver.steering]
    for _press in range(70):
        driver.press(key)
        values.append(driver.steering)

    assert values[1] == one_step_toward(CENTER, limit)
    assert values == sorted(values, reverse=limit < CENTER)
    assert all(abs(after - before) <= config.MANUAL_STEERING_STEP
               for before, after in zip(values, values[1:]))
    assert values[-1] == limit


@pytest.mark.parametrize("key", ["", "z", "p", "q", "1", chr(ESCAPE), "\r"])
def test_other_keys_change_nothing(key):
    link = RecordingLink()
    driver = ManualDriver(link)
    driver.steering, driver.throttle = START, FORWARD
    driver.press(key)
    assert (driver.steering, driver.throttle) == (START, FORWARD)
    assert link.packets == []


def test_plus_and_minus_change_the_speed_while_driving_forward():
    driver = ManualDriver(RecordingLink())
    driver.press("w")
    driver.press("+")
    assert driver.throttle == driver.forward_byte == FORWARD + config.MANUAL_THROTTLE_STEP
    driver.press("-")
    assert driver.throttle == driver.forward_byte == FORWARD


@pytest.mark.parametrize("before, throttle", [("", STOPPED), (" ", STOPPED), ("s", BACKWARD)])
def test_plus_never_starts_the_car(before, throttle):
    driver = ManualDriver(RecordingLink())
    driver.press(before)
    driver.press("+")
    assert driver.throttle == throttle
    driver.press("w")
    assert driver.throttle == FORWARD + config.MANUAL_THROTTLE_STEP


def test_plus_does_not_start_the_car_after_the_speed_was_lowered_to_zero():
    driver = ManualDriver(RecordingLink())
    for _press in range(200):
        driver.press("-")
    assert driver.forward_byte == STOPPED
    driver.press("+")
    assert driver.throttle == STOPPED


def test_speed_stops_at_the_maximum_and_says_so():
    driver = ManualDriver(RecordingLink())
    assert "MAXIMUM" not in driver.speed_text
    for _press in range(200):
        driver.press("+")
    assert driver.forward_byte == 255
    assert driver.speed_text == "speed 255 (0xFF)  100%  MAXIMUM"


def test_driver_repeats_the_current_command_and_stops_at_the_end():
    link = RecordingLink()
    driver = ManualDriver(link)
    driver.start()
    time.sleep(0.2)
    driver.press("w")
    driver.press("a")
    time.sleep(0.2)
    driver.stop()

    assert link.packets[0] == STOP_PACKET
    assert link.packets.count(build_packet(LEFT_ONCE, FORWARD)) >= 2
    assert_ends_stopped(link.packets)


@pytest.mark.parametrize("quit_key", [ord("q"), ord("Q"), ESCAPE])
def test_quit_keys_end_the_drive_with_a_stop(fake_window, capsys, quit_key):
    link = RecordingLink()
    press_at(fake_window, {2: ord("w"), 4: ord("d"), 20: quit_key})
    start = time.perf_counter()
    drive(FakeVideo(), link)

    assert time.perf_counter() - start < 3
    assert build_packet(RIGHT_ONCE, FORWARD) in link.packets
    assert_ends_stopped(link.packets)
    assert fake_window.closed_count == 1
    assert "ended" not in capsys.readouterr().out


def test_upper_case_keys_drive_too(fake_window):
    link = RecordingLink()
    press_at(fake_window, {2: ord("W"), 3: ord("A"), 20: ord("q")})
    drive(FakeVideo(), link)
    assert build_packet(LEFT_ONCE, FORWARD) in link.packets


def test_lost_stream_ends_the_drive_with_a_stop(fake_window, capsys):
    link = RecordingLink()
    press_at(fake_window, {2: ord("w")})
    drive(FakeVideo(limit=15, ends=True), link)

    assert_ends_stopped(link.packets)
    assert "The video stream ended" in capsys.readouterr().out


@pytest.mark.parametrize("number", [
    getattr(signal, signal_name) for signal_name in ("SIGINT", "SIGBREAK")
    if hasattr(signal, signal_name)
])
def test_ctrl_c_and_ctrl_break_end_the_drive_with_a_stop(fake_window, number):
    with stop_request() as stop_requested:
        def on_wait(window):
            if len(window.shown) == 2:
                window.keys.append(ord("w"))
            if len(window.shown) == 20:
                signal.raise_signal(number)

        fake_window.on_wait = on_wait
        link = RecordingLink()
        drive_manually(FakeVideo(), link, stop_requested)

    assert len(fake_window.shown) < 30
    assert_ends_stopped(link.packets)
    assert fake_window.closed_count == 1


def test_second_ctrl_c_does_not_cut_the_stop_short(fake_window):
    """Pressing Ctrl+C again while the car is being stopped is common."""

    class InterruptedLink(RecordingLink):
        interrupted = False

        def _transmit(self, packet):
            super()._transmit(packet)
            drove = any(sent != STOP_PACKET for sent in self.packets)
            if drove and not self.interrupted and self.packets[-3:] == [STOP_PACKET] * 3:
                self.interrupted = True
                signal.raise_signal(signal.SIGINT)
            return True

    link = InterruptedLink()
    with stop_request() as stop_requested:
        def on_wait(window):
            if len(window.shown) == 2:
                window.keys.append(ord("w"))
            if len(window.shown) == 20:
                signal.raise_signal(signal.SIGINT)

        fake_window.on_wait = on_wait
        drive_manually(FakeVideo(), link, stop_requested)
        packets_at_return = list(link.packets)

    assert link.interrupted
    assert_ends_stopped(packets_at_return)


def test_closing_the_window_ends_the_drive_with_a_stop(fake_window, monkeypatch):
    monkeypatch.setattr(cv2, "getWindowProperty",
                        lambda *arguments: 0.0 if len(fake_window.shown) >= 20 else 1.0)
    press_at(fake_window, {2: ord("w")})
    link = RecordingLink()
    drive(FakeVideo(), link)

    assert len(fake_window.shown) == 20
    assert_ends_stopped(link.packets)


def test_the_video_is_not_being_read_when_the_drive_returns(fake_window):
    """The caller closes the source next, which is not safe during a read."""

    class SlowVideo(FakeVideo):
        is_reading = False

        def read(self):
            self.is_reading = True
            time.sleep(0.2)
            frame = super().read()
            self.is_reading = False
            return frame

    press_at(fake_window, {10: ord("q")})
    video = SlowVideo()
    drive(video, RecordingLink())
    assert not video.is_reading


def test_commands_keep_their_rate_over_the_network_while_the_video_stalls(fake_window):
    """FR-003: the video stops after 5 frames and the window reacts slowly."""
    with UdpReceiver() as receiver:
        link = UdpLink("127.0.0.1", receiver.port)
        calls = []

        def slow_window(window):
            calls.append(None)
            time.sleep(0.3)
            window.keys.append(ord("q") if len(calls) == 6 else ord("w"))

        fake_window.on_wait = slow_window
        drive(FakeVideo(limit=5, stall=4.0), link)
        link.close()

    gap = longest_gap(receiver.times)
    assert gap < GAP_LIMIT, f"longest gap {gap:.3f} s"
    assert len(receiver.packets) >= 25
    assert_ends_stopped(receiver.packets)


def test_car_is_driven_and_stopped_again_after_a_short_network_error(fake_window, capsys):
    """FR-003 and FR-004: sending fails for 0.3 seconds."""
    link, network = dropping_link()

    def on_wait(window):
        if len(window.shown) == 2:
            window.keys.append(ord("w"))
        if len(window.shown) == 20:
            network.drop(0.3)
        if len(window.shown) == 100:
            window.keys.append(ord("q"))

    fake_window.on_wait = on_wait
    drive(FakeVideo(), link)

    after_outage = [packet for moment, packet in network.sent if moment >= network.outage[1]]
    assert len(after_outage) > STOP_COUNT, "driving did not go on after the outage"
    assert after_outage[-STOP_COUNT:] == [STOP_PACKET] * STOP_COUNT


def test_outage_at_the_quit_key_still_ends_with_stopped_packets(fake_window, capsys):
    """The network is gone when Q is pressed and returns 2 seconds later."""
    link, network = dropping_link()

    def on_wait(window):
        if len(window.shown) == 2:
            window.keys.append(ord("w"))
        if len(window.shown) == 20:
            network.drop(2.0)
            window.keys.append(ord("q"))

    fake_window.on_wait = on_wait
    drive(FakeVideo(), link)

    assert_ends_stopped(network.packets)
    assert network.sent[-STOP_COUNT][0] >= network.outage[1]
    assert "MAY STILL BE DRIVING" not in capsys.readouterr().out


def test_screenshot_key_saves_the_picture_on_the_screen(fake_window, monkeypatch, tmp_path,
                                                        capsys):
    """FR-006"""
    folder = tmp_path / "output"
    monkeypatch.setattr(config, "OUTPUT_FOLDER", folder)
    on_screen = []

    def on_wait(window):
        if len(window.shown) == 15:
            on_screen.append(window.shown[-1])
            window.keys.append(ord("p"))
        if len(window.shown) == 25:
            window.keys.append(ord("q"))

    fake_window.on_wait = on_wait
    drive(FakeVideo(), RecordingLink())

    files = list(folder.iterdir())
    assert len(files) == 1 and files[0].suffix == ".png"
    assert np.array_equal(cv2.imread(str(files[0])), on_screen[0])
    assert f"Saved {files[0]}" in capsys.readouterr().out


def test_two_screenshots_do_not_overwrite_each_other(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    picture = np.zeros((36, 64, 3), np.uint8)
    save_screenshot(picture)
    time.sleep(0.01)
    save_screenshot(picture)
    assert len(list(tmp_path.glob("*.png"))) == 2


def test_screenshot_that_cannot_be_written_is_an_error(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "OUTPUT_FOLDER", tmp_path)
    monkeypatch.setattr(cv2, "imwrite", lambda *arguments: False)
    with pytest.raises(OSError):
        save_screenshot(np.zeros((36, 64, 3), np.uint8))


@pytest.mark.parametrize("key_name", ["A", "D", "C", "W", "S", "+", "-", "SPACE", "X", "P", "Q", "ESC"])
def test_help_text_lists_every_key(key_name):
    """NFR-009: every key is in the key column of a line."""
    key_columns = [line.strip().split("  ")[0] for line in HELP_TEXT.splitlines()[1:]]
    assert key_name in " / ".join(key_columns).split(" / ")


def test_help_text_is_printed_at_start(fake_window, capsys):
    press_at(fake_window, {1: ord("q")})
    drive(FakeVideo(), RecordingLink())
    assert HELP_TEXT in capsys.readouterr().out


def test_window_shows_the_driving_keys_and_the_command(monkeypatch):
    written = []
    monkeypatch.setattr(cv2, "putText",
                        lambda picture, text, *arguments: written.append(text))
    driver = ManualDriver(RecordingLink())
    driver.press("w")
    draw_status(np.zeros((360, 640, 3), np.uint8), driver)

    assert written == [f"steering {CENTER}  throttle {FORWARD}", WINDOW_TEXT,
                       f"{driver.speed_text}   +/- change"]
    for key_name in ("A/D", "C ", "W/S", "SPACE", "X ", "P ", "Q "):
        assert key_name in WINDOW_TEXT


def test_window_text_fits_in_the_picture():
    (width, _height), _baseline = cv2.getTextSize(
        WINDOW_TEXT, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    assert 10 + width <= config.FRAME_WIDTH


@pytest.mark.parametrize("size", [(360, 640), (720, 1280)])
def test_status_is_drawn_on_a_copy_of_the_window_size(size):
    image = np.zeros((*size, 3), np.uint8)
    picture = draw_status(image, ManualDriver(RecordingLink()))
    assert picture.shape == (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3)
    assert picture.max() == 255
    assert image.max() == 0


def test_window_is_shown_before_the_first_frame(fake_window):
    press_at(fake_window, {1: ord("q")})
    drive(FakeVideo(limit=0, stall=0.5), RecordingLink())
    assert fake_window.shown[0].shape == (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3)
