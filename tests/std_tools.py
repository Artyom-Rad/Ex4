"""Tools for the tests that belong to docs/STD.md. The TC numbers are explained there."""

import math

import config
from commands import Command
from simulator import Simulator

BOARDS = ("1", "2", "4", "5", "printed", "white")


class ManualTime:
    """A clock that moves only when a test moves it."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class FakeTimeSimulator(Simulator):
    """The real simulator with a clock that the test controls."""

    def __init__(self, track, start_distance=0.0):
        self.manual_time = ManualTime()
        super().__init__(track, start_distance, clock=self.manual_time)

    def run_to(self, moment, rate=100.0):
        """Advance in equal steps, and keep the clock and the car at the same time."""
        first, count = self.manual_time.now, round((moment - self.manual_time.now) * rate)
        for number in range(1, count + 1):
            self.manual_time.now = first + number / rate
            self.advance_to(self.manual_time.now)
        return self

    @property
    def waiting_commands(self):
        return len(self._sent_commands)


def is_finite(state):
    return all(math.isfinite(value) for value in (
        state.position_x, state.position_y, state.heading, state.speed))


def inject(simulator, change=lambda command: command, extra_delay=lambda: 0.0,
           is_lost=lambda: False):
    """Put a faulty link between the program and the simulated car.

    The program does not know about the fault. Changing config.COMMAND_DELAY instead
    would also tell the controller, which plans with that value.
    """
    clock = simulator._clock

    def send(command):
        if is_lost():
            return
        arrival = clock() + config.COMMAND_DELAY + extra_delay()
        with simulator._lock:
            simulator._sent_commands.append((arrival, change(command)))

    simulator.send = send
    return simulator


def with_offset(steering=0.0, speed_scale=1.0):
    return lambda command: Command(command.steering + steering, command.speed * speed_scale)
