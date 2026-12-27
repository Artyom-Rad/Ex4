import threading
from dataclasses import fields
import time

from frames import Frame, LatestSlot


def test_newest_item_replaces_the_older_one():
    slot = LatestSlot()
    for number in (1, 2, 3):
        slot.put(number)
    assert slot.take(timeout=0) == 3
    assert slot.replaced_count == 2


def test_item_is_taken_only_once():
    slot = LatestSlot()
    slot.put("frame")
    assert slot.take(timeout=0) == "frame"
    assert slot.take(timeout=0) is None
    slot.put("next")
    assert slot.replaced_count == 0


def test_empty_slot_waits_for_the_timeout():
    slot = LatestSlot()
    start = time.perf_counter()
    assert slot.take(timeout=0.1) is None
    assert time.perf_counter() - start >= 0.08


def test_zero_counts_as_an_item():
    slot = LatestSlot()
    slot.put(0)
    slot.put(0)
    assert slot.replaced_count == 1
    assert slot.take(timeout=0) == 0


def test_waiting_taker_wakes_up_on_put():
    slot = LatestSlot()
    sender = threading.Timer(0.05, slot.put, args=["late"])
    sender.start()
    start = time.perf_counter()
    assert slot.take(timeout=1.0) == "late"
    assert time.perf_counter() - start < 0.8
    sender.join()


def test_frame_carries_no_car_state():
    """A real camera does not know where the car is, so a frame must not either."""
    names = [field.name for field in fields(Frame)]
    assert names == ["number", "image", "captured_at", "received_at"]
