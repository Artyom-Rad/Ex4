"""Finds the steering bytes at which the wheels of the real car stop turning further.

The operator watches the wheels and answers after every step. The motor is never
switched on here: every packet carries the stop byte as throttle.
"""

from __future__ import annotations

import signal

import config
from car_link import CarLink
from manual import BYTE_MAX, ManualDriver, step_toward
from shutdown import stop_request

INSTRUCTIONS = """Lift the car, so that you see the front wheels from above. The motor stays off.
After each step type y if the wheels turned FURTHER than before, or n if they did not.
Type n also if the steering buzzes or strains: then the wheels are at their end.
Ctrl+C centers the wheels and ends the test."""


def find_steering_ends(link: CarLink, ask=input) -> None:
    """Test the left side, then the right side, and print the bytes that were found."""
    print(INSTRUCTIONS)
    driver = ManualDriver(link)
    if hasattr(signal, "SIGBREAK"):  # on Windows, Ctrl+Break would end the program at once
        signal.signal(signal.SIGBREAK, signal.default_int_handler)
    driver.start()
    try:
        left = _find_end(driver, "left", config.STEERING_BYTE_LEFT, 0, ask)
        right = _find_end(driver, "right", config.STEERING_BYTE_RIGHT, BYTE_MAX, ask)
        print(f"Result: STEERING_BYTE_LEFT = 0x{left:02X}, STEERING_BYTE_RIGHT = 0x{right:02X}")
        print("Put new values into src/config.py, and then measure the turning radius again")
    finally:
        with stop_request():  # another Ctrl+C must not interrupt the centering
            driver.stop()


def _find_end(driver: ManualDriver, side: str, byte: int, last_byte: int, ask) -> int:
    """The last byte that turned the wheels further, starting from the byte in use."""
    driver.steering = byte
    question = f"{side}: 0x{byte:02X} ({byte}), full steering of today. Are the wheels turned?"
    if not _is_yes(question, ask):
        raise RuntimeError(f"The wheels did not turn to the {side}. Check the WiFi and the car.")
    while byte != last_byte:
        driver.steering = step_toward(byte, last_byte)
        if not _is_yes(f"{side}: 0x{driver.steering:02X} ({driver.steering}). Further?", ask):
            break
        byte = driver.steering
    driver.steering = config.CENTER_BYTE
    return byte


def _is_yes(question: str, ask) -> bool:
    """Ask until the answer is y or n, so that a wrong key does not end the search."""
    answer = ""
    while answer not in ("y", "n"):
        answer = ask(f"{question} y/n ").strip().lower()
    return answer == "y"
