"""The search for the ends of the steering, without the car."""

import time

import pytest

import config
from link_tools import STOP_COUNT, STOP_PACKET, RecordingLink
from steering_test import find_steering_ends


def run_test(answers):
    """Answer the questions one after the other. The link sends 20 packets per second."""
    link, remaining = RecordingLink(), iter(answers)

    def ask(question):
        time.sleep(0.12)
        answer = next(remaining)
        if isinstance(answer, BaseException):
            raise answer
        return answer

    try:
        find_steering_ends(link, ask)
    finally:
        assert link.packets[-STOP_COUNT:] == [STOP_PACKET] * STOP_COUNT
        # The motor stays off all the time.
        assert {packet[config.THROTTLE_OFFSET] for packet in link.packets} == {config.STOP_BYTE}
    return [packet[config.STEERING_OFFSET] for packet in link.packets]


def test_goes_one_step_at_a_time_and_ends_a_side_at_the_first_no(capsys):
    steering = run_test(["y", "y", "n", "y", "n"])
    assert {56, 52, 48, 200, 204} <= set(steering)
    assert min(steering) == 48 and max(steering) == 204
    assert "STEERING_BYTE_LEFT = 0x34, STEERING_BYTE_RIGHT = 0xC8" in capsys.readouterr().out


def test_stops_at_the_last_byte(capsys):
    run_test(["y", *["y"] * 14, "y", *["y"] * 14])
    assert "STEERING_BYTE_LEFT = 0x00, STEERING_BYTE_RIGHT = 0xFF" in capsys.readouterr().out


@pytest.mark.parametrize("problem", [KeyboardInterrupt, EOFError])
def test_interruption_centers_the_wheels(problem):
    with pytest.raises(problem):
        run_test(["y", problem()])


def test_other_answers_are_asked_again(capsys):
    steering = run_test(["y", "", "\u05d8", "y", "n", "y", "n"])
    assert min(steering) == 48
    assert "STEERING_BYTE_LEFT = 0x34" in capsys.readouterr().out


def test_ends_without_a_result_if_the_wheels_do_not_turn(capsys):
    with pytest.raises(RuntimeError):
        run_test(["n"])
    assert "Result" not in capsys.readouterr().out
