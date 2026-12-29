"""Chooses the steering by comparing many short drives.

A drive is a list of steering choices: left, straight or right in each of 5 parts,
so there are 3 ** 5 = 243 drives. The car model tells where each one leads. The best
drive stays away from the borders, follows the line and gets far. Only its first
choice is used, because the next frame starts a new plan.
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

import config
from car_model import CarState, next_speed, real_speed
from commands import (largest_wheel_degrees, speed_kept_in_turn, steering_from_degrees,
                      tightest_radius)
from local_map import LocalMap

# Shares of the largest steering angle: -1 is full left and 1 is full right.
CHOICES = np.array(list(itertools.product((-1.0, 0.0, 1.0), repeat=config.PLAN_PARTS)))
WHEELS = CarState(0.0, 0.0, 0.0).wheel_points()


@dataclass(frozen=True)
class Drives:
    """Where each drive leads. One row for each drive and one column for each step."""

    forward: np.ndarray
    right: np.ndarray
    heading: np.ndarray
    step_length: np.ndarray  # the mean distance between two steps of each drive, in cm


class Planner:
    def __init__(self):
        self._last_choice = 0.0
        self._turn_frames = 0  # frames in a row with the same full steering
        self._wanted_straight = False  # the last frame already wanted to end the turn

    def plan(self, local_map: LocalMap, car: CarState, speed_command: float,
             speed_factor: float = 1.0, turn_side: float = 0.0) -> float:
        """The steering, from 0 to 100, with which the best drive begins.

        A long turn is ended only if two frames in a row want it.

        turn_side is -1 or 1 while a left or right turn is finished without the dashed
        line. The line ahead is only a guess then, so the car just goes on turning.
        """
        borders = local_map.borders_from(car)
        line = local_map.line_from(car, borders)
        if line is None and not len(borders):
            self._last_choice = 0.0  # nothing is known, so do not go on turning
        drives = _simulate_drives(car.speed, speed_factor * real_speed(speed_command))
        changes = (np.abs(np.diff(CHOICES, axis=1)).sum(axis=1)
                   + np.abs(CHOICES[:, 0] - self._last_choice))
        cost = (_border_cost(drives, borders)
                + _line_cost(drives, line)
                + config.PLAN_CHANGE_WEIGHT * changes)
        if turn_side:
            cost[CHOICES[:, 0] != turn_side] = np.inf
        choice = CHOICES[np.argmin(cost), 0]
        # The wheels need a moment to turn back, so one wrong frame would spoil a turn.
        # A short correction may end at once, or the car would weave.
        wants_straight = choice == 0 and self._turn_frames >= config.PLAN_TURN_FRAMES
        if wants_straight and not self._wanted_straight:
            choice = self._last_choice
        self._wanted_straight = wants_straight
        self._turn_frames = (0 if choice == 0 else
                             self._turn_frames + 1 if choice == self._last_choice else 1)
        self._last_choice = choice
        return steering_from_degrees(
            self._last_choice * largest_wheel_degrees(is_left=self._last_choice < 0))


def _simulate_drives(speed: float, target_speed: float) -> Drives:
    """Drive all the choices at once, starting at (0, 0) and looking forward."""
    duration = min(config.PLAN_TIME_MAX,
                   config.PLAN_DISTANCE / max(target_speed, config.PLAN_SPEED_MIN))
    count = int(duration / config.PLAN_STEP)
    # Which of the 5 choices is used in each step.
    shares = CHOICES[:, np.arange(count) * config.PLAN_PARTS // count]
    targets = target_speed * speed_kept_in_turn(shares)
    speeds = np.empty(shares.shape)
    for step in range(count):
        speed = next_speed(speed, targets[:, step], config.PLAN_STEP)
        speeds[:, step] = speed
    lengths = speeds * config.PLAN_STEP

    left, right = 1 / tightest_radius(True, speeds), 1 / tightest_radius(False, speeds)
    # 32-bit numbers are exact enough here, and the plan has to be ready quickly.
    turns = (np.where(shares < 0, shares * left, shares * right) * lengths).astype(np.float32)
    lengths = lengths.astype(np.float32)
    heading = np.cumsum(turns, axis=1)
    middle_heading = heading - turns / 2
    return Drives(np.cumsum(np.cos(middle_heading) * lengths, axis=1),
                  np.cumsum(np.sin(middle_heading) * lengths, axis=1),
                  heading, lengths.mean(axis=1))


def _border_cost(drives: Drives, borders: np.ndarray) -> np.ndarray:
    """High for drives with a wheel close to a border, and higher for crossing it."""
    scale, half = config.PLAN_PIXELS_PER_CM, config.PLAN_VIEW_SIDE
    size = 2 * half * scale
    # A picture of the ground in which every pixel holds the distance to a border.
    is_free = np.full((size, size), 255, np.uint8)
    pixels = np.round((borders + half) * scale).astype(int)
    pixels = pixels[((pixels >= 0) & (pixels < size)).all(axis=1)]
    is_free[pixels[:, 1], pixels[:, 0]] = 0
    distances = cv2.distanceTransform(is_free, cv2.DIST_L2, 5) / scale

    cosine, sine = np.cos(drives.heading), np.sin(drives.heading)
    clearance = np.full(drives.forward.shape, np.inf, np.float32)
    for wheel_forward, wheel_right in WHEELS:
        forward = drives.forward + wheel_forward * cosine - wheel_right * sine
        right = drives.right + wheel_forward * sine + wheel_right * cosine
        columns = np.clip((forward + half) * scale, 0, size - 1).astype(int)
        rows = np.clip((right + half) * scale, 0, size - 1).astype(int)
        clearance = np.minimum(clearance, distances[rows, columns])
    too_close = np.maximum(0.0, config.PLAN_CLEARANCE - clearance) ** 2
    crossing = config.PLAN_CROSSING_COST * (clearance < config.PLAN_CROSSING_DISTANCE)
    return (too_close + crossing).sum(axis=1) * drives.step_length


def _line_cost(drives: Drives, line: Optional[np.ndarray]) -> np.ndarray:
    """High for drives that leave the line, end in another direction, or get less far."""
    if line is None:
        return np.zeros(len(CHOICES))
    line = line.astype(np.float32)
    every = config.PLAN_LINE_STEP  # comparing every step with the line would be slow
    gaps = ((drives.forward[:, ::every, np.newaxis] - line[:, 0]) ** 2
            + (drives.right[:, ::every, np.newaxis] - line[:, 1]) ** 2)
    nearest = gaps.argmin(axis=2)
    offsets = np.sqrt(gaps.min(axis=2))
    far_off = np.maximum(0.0, offsets - config.PLAN_OFFSET_FREE) ** 2
    offset_cost = ((offsets ** 2 + config.PLAN_FAR_OFF_FACTOR * far_off).sum(axis=1)
                   * every * drives.step_length)

    reached = nearest[:, -1]  # the line has a point for each cm
    steps = np.diff(line, axis=0)
    line_headings = np.arctan2(steps[:, 1], steps[:, 0])
    turn_left_over = (line_headings[np.minimum(reached, len(line_headings) - 1)]
                      - drives.heading[:, ::every][:, -1])
    turn_left_over = (turn_left_over + np.pi) % (2 * np.pi) - np.pi
    return (config.PLAN_OFFSET_WEIGHT * offset_cost
            + config.PLAN_HEADING_WEIGHT * turn_left_over ** 2
            - config.PLAN_PROGRESS_WEIGHT * reached)
