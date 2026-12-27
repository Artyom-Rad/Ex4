"""Finds the turns and the laps of a run, and remembers the track after one lap.

The car does not report where it is, so everything here uses the estimated motion.
A lap is measured from the start of the first turn to the start of the same turn.
On a closed clockwise track the car has then turned 360 degrees to the right.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

import config
from car_model import CarState


@dataclass
class Turn:
    """Distances are driven since the start of the run, in cm. Headings are in radians."""

    direction: str  # "left" or "right"
    start_time: float
    start_distance: float
    start_heading: float
    end_time: float
    end_distance: float
    end_heading: float
    lap: int = 0
    slowed_by_memory: bool = False  # the track memory held the speed down before it

    @property
    def degrees(self) -> float:
        """Size of the turn, positive to the right."""
        return math.degrees(self.end_heading - self.start_heading)


class LapTracker:
    def __init__(self):
        self.turns = []
        self.lap_times = []
        self.remembered_turns = []  # the turns of the first full lap
        self.driven_distance = 0.0
        self._remembered_lap_length = 0.0
        self._previous_state = None
        self._recent = deque()  # time, distance and heading over the last few cm
        self._open_turn = None  # may still prove to be only a correction
        self._memory_was_used = False
        self._lap_start = None  # the first turn of the current lap

    @property
    def lap_count(self) -> int:
        return len(self.lap_times)

    def update(self, now: float, state: CarState) -> None:
        """Add the estimated state of the car at a new moment."""
        if self._previous_state is not None:
            self.driven_distance += math.hypot(
                state.position_x - self._previous_state.position_x,
                state.position_y - self._previous_state.position_y)
        self._previous_state = state
        self._recent.append((now, self.driven_distance, state.heading))
        while self.driven_distance - self._recent[0][1] > config.TURN_WINDOW:
            self._recent.popleft()

        direction = self._turning_direction()
        if direction is None:
            self._open_turn = None
            return
        if self._open_turn is None or self._open_turn.direction != direction:
            self._open_turn = self._continued_turn(direction) or Turn(
                direction, *self._recent[0], *self._recent[-1])
        turn = self._open_turn
        turn.end_time, turn.end_distance, turn.end_heading = self._recent[-1]
        # Small corrections of the steering are not turns.
        if turn.lap == 0 and abs(turn.degrees) >= config.TURN_DEGREES_MIN:
            self._add_turn(turn)

    def note_memory_use(self) -> None:
        """The car would have sped up now, if the memory did not know a turn ahead."""
        self._memory_was_used = True

    def distance_to_remembered_turn(self) -> Optional[float]:
        """Distance to the next turn according to the first lap, if it is known."""
        if not self.remembered_turns:
            return None
        in_lap = self.driven_distance - self._lap_start.start_distance
        first_start = self.remembered_turns[0].start_distance
        return min((turn.start_distance - first_start - in_lap) % self._remembered_lap_length
                   for turn in self.remembered_turns)

    def _turning_direction(self) -> Optional[str]:
        change = math.degrees(self._recent[-1][2] - self._recent[0][2])
        if abs(change) < config.TURN_WINDOW_DEGREES:
            return None
        return "right" if change > 0 else "left"

    def _continued_turn(self, direction: str) -> Optional[Turn]:
        """The last turn, if the car only drove straight for a moment within it."""
        if self.turns and self.turns[-1].direction == direction:
            if self._recent[0][1] - self.turns[-1].end_distance < config.TURN_WINDOW:
                return self.turns[-1]
        return None

    def _add_turn(self, turn: Turn) -> None:
        if self._lap_start is None:
            self._lap_start = turn
        turned = math.degrees(turn.start_heading - self._lap_start.start_heading)
        if turned > config.LAP_DEGREES:
            self.lap_times.append(turn.start_time - self._lap_start.start_time)
            if not self.remembered_turns:
                self.remembered_turns = list(self.turns)
                self._remembered_lap_length = (
                    turn.start_distance - self._lap_start.start_distance)
            self._lap_start = turn
        turn.lap = self.lap_count + 1
        turn.slowed_by_memory = self._memory_was_used
        self._memory_was_used = False
        self.turns.append(turn)
