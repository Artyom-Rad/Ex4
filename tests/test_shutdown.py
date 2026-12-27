import signal

import pytest

from shutdown import stop_request


def press(number):
    """Raise the signal, but only if it cannot end the test run."""
    assert callable(signal.getsignal(number))
    assert signal.getsignal(number) not in (signal.SIG_DFL, signal.default_int_handler)
    signal.raise_signal(number)


def test_ctrl_c_sets_the_event_and_interrupts_nothing():
    with stop_request() as requested:
        assert not requested.is_set()
        press(signal.SIGINT)
        assert requested.wait(1.0)
        press(signal.SIGINT)  # a second one changes nothing
        assert requested.is_set()


@pytest.mark.skipif(not hasattr(signal, "SIGBREAK"), reason="Ctrl+Break is on Windows only")
def test_ctrl_break_works_like_ctrl_c():
    before = signal.getsignal(signal.SIGBREAK)
    with stop_request() as requested:
        press(signal.SIGBREAK)
        assert requested.wait(1.0)
        press(signal.SIGBREAK)
    assert signal.getsignal(signal.SIGBREAK) == before


def test_old_handlers_come_back_also_after_an_error():
    before = signal.getsignal(signal.SIGINT)
    with pytest.raises(RuntimeError):
        with stop_request():
            raise RuntimeError("the run failed")
    assert signal.getsignal(signal.SIGINT) is before
