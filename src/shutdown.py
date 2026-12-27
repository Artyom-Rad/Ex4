"""Turns Ctrl+C into a request, so that it can never interrupt the stop of the car."""

from __future__ import annotations

import signal
import threading
from contextlib import contextmanager

STOP_SIGNALS = [signal.SIGINT]
if hasattr(signal, "SIGBREAK"):
    STOP_SIGNALS.append(signal.SIGBREAK)  # Ctrl+Break, on Windows only


@contextmanager
def stop_request():
    """Gives an event that is set by Ctrl+C. The program keeps running meanwhile."""
    requested = threading.Event()
    old_handlers = {number: signal.signal(number, lambda _number, _stack: requested.set())
                    for number in STOP_SIGNALS}
    try:
        yield requested
    finally:
        for number, handler in old_handlers.items():
            signal.signal(number, handler)
