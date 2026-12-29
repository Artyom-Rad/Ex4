"""STD category 5: too many commands, wrong commands and sudden changes."""

import threading
import time
import tracemalloc

import pytest

import config
from commands import STOP, Command
from simulator import Simulator
from std_tools import FakeTimeSimulator, is_finite
from track import load_track

pytestmark = pytest.mark.stress


@pytest.fixture(scope="module")
def track():
    return load_track("4")


def flood(simulator, rate, seconds, command_of):
    """Send at a fixed rate while the simulator takes a frame 30 times per second."""
    first = simulator.manual_time.now
    next_frame, most_waiting = 0.0, 0
    for number in range(round(rate * seconds)):
        simulator.manual_time.now = first + number / rate
        simulator.send(command_of(number))
        if number / rate >= next_frame:
            simulator.advance_to(simulator.manual_time.now)
            most_waiting = max(most_waiting, simulator.waiting_commands)
            next_frame += 1 / config.FRAME_RATE
    return most_waiting


@pytest.mark.parametrize("rate", [100, 1000, 5000])
def test_flood_of_commands(track, rate):
    """TC-STR-001: Up to 5000 commands per second are all handled, and the last one wins."""
    simulator = FakeTimeSimulator(track)
    most_waiting = flood(simulator, rate, 2.0, lambda number: Command(45 + number % 11, 20))
    last = Command(52, 30)
    simulator.send(last)
    simulator.run_to(simulator.manual_time.now + 0.5)
    # Only the commands of the delay and of one frame can wait.
    assert most_waiting <= rate * (config.COMMAND_DELAY + 2 / config.FRAME_RATE) + 1
    assert simulator.waiting_commands == 0
    assert simulator._command == last
    assert is_finite(simulator.state)


def test_backlog_after_a_stall_is_worked_off(track):
    """TC-STR-002: 100,000 waiting commands are used up in one step, in under a second."""
    simulator = FakeTimeSimulator(track)
    for number in range(100_000):
        simulator.send(Command(number % 101, 20))
    simulator.send(STOP)
    # The queue has no limit. This is noted as a limitation in the test report.
    assert simulator.waiting_commands == 100_001
    began = time.perf_counter()
    simulator.run_to(0.1)
    assert time.perf_counter() - began < 1.0
    assert simulator.waiting_commands == 0
    assert simulator.state.speed == 0


def test_flood_leaves_no_memory_behind(track):
    """TC-STR-003: 20,000 commands in 4 s of driving keep less than 1 MB of memory."""
    simulator = FakeTimeSimulator(track)
    flood(simulator, 1000, 0.5, lambda number: Command(50, 20))
    tracemalloc.start()
    try:
        before = tracemalloc.get_traced_memory()[0]
        flood(simulator, 5000, 4.0, lambda number: Command(45 + number % 11, 20))
        simulator.run_to(simulator.manual_time.now + 0.5)
        grown = tracemalloc.get_traced_memory()[0] - before
    finally:
        tracemalloc.stop()
    assert grown < 1_000_000


@pytest.mark.parametrize("payload", [(), (50,), ("50", 20), (None, 20), (50, None),
                                     ([50], 20), (50, {}), (b"50", 20)])
def test_malformed_values_make_no_command(payload):
    """TC-STR-004: Missing values and wrong types cannot become a command."""
    with pytest.raises((TypeError, ValueError)):
        Command(*payload)


@pytest.mark.parametrize("payload", [None, "50,20", (50, 20), {"wheel": 50, "speed": 20}],
                         ids=["none", "text", "tuple", "dict"])
def test_simulator_refuses_what_is_no_command(track, payload):
    """TC-STR-005: A wrong object is refused by send, and does not break the physics later."""
    simulator = FakeTimeSimulator(track)
    simulator.send(Command(50, 20))
    try:
        simulator.send(payload)
    except (TypeError, ValueError, AttributeError):
        return  # refused at the door, with the sender in the traceback
    try:
        simulator.run_to(0.5)
    except AttributeError as error:
        pytest.fail(f"send() accepted {payload!r}, and the physics crashed later: {error}")


@pytest.mark.parametrize("rate", [30, 1000])
def test_full_left_and_full_right_in_turn(track, rate):
    """TC-STR-006: Alternating full steering keeps the state finite and the car on course."""
    simulator = FakeTimeSimulator(track)
    start = simulator.state.heading
    flood(simulator, rate, 3.0, lambda number: Command(100 * (number % 2), 20))
    assert is_finite(simulator.state)
    # Right is tighter than left, so a slow turn to the right is left over.
    assert abs(simulator.state.heading - start) < 3.0 * 33.0 / 11.3


@pytest.mark.parametrize("rate", [30, 1000])
def test_stop_and_full_speed_in_turn(track, rate):
    """TC-STR-007: Alternating 0 and 100 keeps the speed between 0 and 95 cm/s."""
    simulator, speeds = FakeTimeSimulator(track), []
    real_advance = simulator.advance_to
    simulator.advance_to = lambda moment: (real_advance(moment),
                                           speeds.append(simulator.state.speed))
    flood(simulator, rate, 3.0, lambda number: Command(50, 100 * (number % 2)))
    assert is_finite(simulator.state)
    assert 0 <= min(speeds) and max(speeds) <= 95.0


def test_many_threads_send_while_the_car_drives(track):
    """TC-STR-008: Four threads send without a pause, and frames still arrive in order."""
    simulator, finished, counts, errors = Simulator(track), threading.Event(), [0] * 4, []

    def hammer(index):
        try:
            while not finished.is_set():
                simulator.send(Command(50, 20))
                counts[index] += 1
                time.sleep(0.0005)
        except Exception as error:
            errors.append(error)

    threads = [threading.Thread(target=hammer, args=(index,)) for index in range(4)]
    for thread in threads:
        thread.start()
    try:
        frames = [simulator.read() for _number in range(20)]
    finally:
        finished.set()
        for thread in threads:
            thread.join()
    assert errors == []
    assert sum(counts) > 200
    assert [frame.number for frame in frames] == list(range(1, 21))
    simulator.advance_to(time.perf_counter() + 1.0)
    assert len(simulator._sent_commands) == 0
