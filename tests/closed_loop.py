"""A deterministic closed loop: simulator, camera, detector and controller.

There are no threads and no waiting. A fake clock moves from frame to frame, and
each command is sent at the time the real pipeline would send it.
"""

from dataclasses import dataclass

import numpy as np

import config
from controller import Controller, DrivingState
from detection import LineDetector
from simulator import SimulatedCamera, Simulator

PROCESSING_TIME = 0.02  # from the arrival of a frame to the command
ALL_WHEELS = 4


def assert_never_fully_outside(loop):
    """A weaker check than the lane rule, for drives with a fault such as covered dashes."""
    outside = [step for step in loop.steps if step.wheels_outside >= ALL_WHEELS]
    assert not outside, (
        f"board {loop.track.name}: all wheels outside in {len(outside)} frames, "
        f"first at {outside[0].distance:.0f} cm")


# FR-008: at most two wheels cross a border at the same time, for up to about one second.
WHEELS_ALLOWED = 2
SECONDS_ALLOWED = 1.0
# Known limit: the dashed line in the left half turn of board 1 has a radius of about 13 cm,
# and the car needs 16 cm. It swings out, and a third wheel crosses for about 0.2 seconds.
MORE_WHEELS_ALLOWED = {"1": 3}
SECONDS_WITH_MORE_WHEELS = 0.4  # for all of them together, in one lap


def times_outside(loop):
    """(first distance, seconds, most wheels) of each time that wheels were outside."""
    departures, was_outside = [], False
    for step in loop.steps:
        if step.wheels_outside:
            if not was_outside:
                departures.append([step.distance, 0.0, 0])
            departures[-1][1] += 1 / config.FRAME_RATE
            departures[-1][2] = max(departures[-1][2], step.wheels_outside)
        was_outside = step.wheels_outside > 0
    return departures


def assert_lane_rule(loop):
    """FR-008, with the known limit of board 1."""
    most = MORE_WHEELS_ALLOWED.get(loop.track.name, WHEELS_ALLOWED)
    broken = [(round(distance), round(seconds, 2), wheels)
              for distance, seconds, wheels in times_outside(loop)
              if wheels > most or seconds > SECONDS_ALLOWED + 0.5 / config.FRAME_RATE]
    assert not broken, (f"board {loop.track.name}: (at cm, seconds, wheels outside) {broken}")
    seconds_with_more = sum(step.wheels_outside > WHEELS_ALLOWED
                            for step in loop.steps) / config.FRAME_RATE
    assert seconds_with_more <= SECONDS_WITH_MORE_WHEELS


@dataclass(frozen=True)
class Step:
    """What happened with one frame."""

    captured_at: float
    effect_time: float  # when the command of this frame reaches the car
    distance: float  # of the car along the track at the capture, not wrapped
    state: DrivingState
    speed: float
    steering: float
    remembered_distance: object  # to the next remembered turn, or None
    left_lane_count: int
    wheels_outside: int  # how many wheels are over a border line at the capture


class ClosedLoop:
    def __init__(self, track, start_distance=0.0, turn_speed=config.TURN_SPEED,
                 straight_speed=config.STRAIGHT_SPEED, change_image=None):
        """change_image(loop, image) can replace the picture that the detector gets."""
        self.now = 0.0
        self.track = track
        self.simulator = Simulator(track, start_distance, clock=lambda: self.now)
        self.controller = Controller(turn_speed, straight_speed)
        self.distance = start_distance
        self.steps = []
        self._camera = SimulatedCamera(track)
        self._detector = LineDetector()
        self._change_image = change_image
        self._frame_number = 0

    def step(self) -> Step:
        captured_at = self._frame_number / config.FRAME_RATE
        self._frame_number += 1
        self.now = captured_at
        self.simulator.advance_to(captured_at)
        self._follow_distance()
        wheels_outside = sum(not self.track.contains(wheel[np.newaxis])
                             for wheel in self.simulator.state.wheel_points())

        image = self._camera.render(self.simulator.state)
        if self._change_image is not None:
            image = self._change_image(self, image)
        decided_at = captured_at + config.VIDEO_DELAY + PROCESSING_TIME
        command = self.controller.decide(self._detector.detect(image), captured_at, decided_at)
        self.now = decided_at
        self.simulator.send(command)

        self.steps.append(Step(
            captured_at, decided_at + config.COMMAND_DELAY, self.distance,
            self.controller.state, command.speed, command.steering,
            self.controller.lap_tracker.distance_to_remembered_turn(),
            self.simulator.left_lane_count, wheels_outside))
        return self.steps[-1]

    def run_until(self, is_done, time_limit):
        """Drive until is_done(loop) is true or the simulated time is over."""
        while not is_done(self) and self._frame_number < time_limit * config.FRAME_RATE:
            self.step()
        return self

    def run_to_distance(self, distance, time_limit):
        return self.run_until(lambda loop: loop.distance >= distance, time_limit)

    def _follow_distance(self):
        position = (self.simulator.state.position_x, self.simulator.state.position_y)
        lap = self.track.lap_length
        change = self.track.distance_of(position) - self.distance
        self.distance += float(np.mod(change + lap / 2, lap) - lap / 2)


def gray_picture(image):
    """A picture without any line."""
    return np.full_like(image, 200)


TURN_WINDOW = 6.0  # cm over which the direction of the track is compared
TURN_CHANGE = 15.0  # degrees over the window that make a turn
TURN_TOTAL = 30.0  # smaller turns are only wiggles of the drawing


def true_turns(track):
    """(start distance, end distance, degrees) of each turn, from the geometry.

    Degrees are positive to the right. No turn of the boards crosses distance zero.
    """
    distances = np.arange(0.0, track.lap_length, 1.0)
    headings = np.degrees(np.unwrap([track.heading_at(distance) for distance in distances]))
    half = int(TURN_WINDOW / 2)
    change = np.zeros(len(distances))
    change[half:-half] = headings[2 * half:] - headings[:-2 * half]
    side = np.where(np.abs(change) >= TURN_CHANGE, np.sign(change), 0)
    edges = np.flatnonzero(np.diff(side)) + 1
    turns = []
    for first, after in zip(edges[:-1], edges[1:]):
        degrees = headings[after] - headings[first]
        if side[first] == 0:
            continue
        start, end = float(distances[first]), float(distances[after])
        # A short straight spot inside a turn does not make two turns of it.
        if turns and start - turns[-1][1] < TURN_WINDOW and degrees * turns[-1][2] > 0:
            start = turns[-1][0]
            degrees += turns.pop()[2]
        turns.append((start, end, float(degrees)))
    return [turn for turn in turns if abs(turn[2]) >= TURN_TOTAL]
