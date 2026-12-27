"""Frames, and the slot that hands only the newest item to the next stage."""

from __future__ import annotations

import threading
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Frame:
    number: int
    image: np.ndarray
    captured_at: float
    received_at: float


class LatestSlot:
    """Holds one item. A newer item replaces one that was not taken yet."""

    def __init__(self):
        self._condition = threading.Condition()
        self._item = None
        self._replaced_count = 0

    @property
    def replaced_count(self) -> int:
        """How many items were replaced before anyone took them."""
        with self._condition:
            return self._replaced_count

    def put(self, item) -> None:
        with self._condition:
            if self._item is not None:
                self._replaced_count += 1
            self._item = item
            self._condition.notify()

    def take(self, timeout: float):
        """Remove and return the newest item, or None if none came in time."""
        with self._condition:
            self._condition.wait_for(lambda: self._item is not None, timeout)
            item, self._item = self._item, None
            return item
