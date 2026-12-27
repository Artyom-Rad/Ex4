# Training mechanism

**"Training" here means automatic tuning of the settings in `src/config.py`, scored
by the benchmark.** There is no neural network. This document defines the mechanism. It
is not built. The present values were tuned by hand in the simulator.

## What is tuned

| Group | Settings | Judged on |
|---|---|---|
| Vision | `LINE_DARKNESS`, `BOARD_BRIGHTNESS`, `BLUE_INK`, `DASH_COST_MAX`, `CHAIN_ANGLE_MAX` | Simulator frames, real videos |
| Steering | `PLAN_CLEARANCE`, `PLAN_OFFSET_WEIGHT`, `PLAN_PROGRESS_WEIGHT`, `PLAN_CHANGE_WEIGHT` | Simulator drives |
| Speed | `TURN_SPEED`, `BRAKING_DISTANCE`, `TURN_ANGLE` | Simulator drives |

Each setting has a lowest and a highest allowed value. Measurements of the car, camera
and boards are never tuned, because that would hide a wrong measurement.

## Score

A set of values is accepted only if:

1. The car never leaves the lane.
2. At least 95% of the test frames with a visible dash are marked correctly, and at most
   one point less than with the best values so far.
3. The p95 processing time is at most 10% above that of the present values.

Among the accepted sets, the most full laps in 60 seconds wins. If two are equal, the
larger smallest distance between a wheel and a border line decides.

"Marked correctly" means that the orange and blue dots are close to known positions.
Line visibility alone is not enough: on video 12, which shows another track, the program
reports a line in most frames and marks the wrong ones.

## Data

| Use | Simulator | Real videos |
|---|---|---|
| Tuning | Boards 1 and 2 | `7.mp4`, `17.mp4` |
| Final check only | Board 4 | `8.mp4`, new recordings, also of a pink board |

If the final check is clearly worse, the values fit only the tuning data and are
rejected. Drives are repeated with other light, video delay, speed and turning radius of
the simulated car, while the controller keeps its own values. The worst repetition counts.

## Procedure

1. Record the result of the present values.
2. Tune one group at a time: vision, then steering, then speed.
3. Try random values inside the limits, with drives of 15 seconds.
4. Search near the best few in smaller steps, with drives of 60 seconds.
5. Stop when 30 tries in a row bring no better result.
6. Run the final check once, and save the old and new values with their results.

The benchmark already gives laps, lane exits and processing time. The tuning also needs
frames with known line positions, the distance from the wheels to the borders, and a
simulated car whose values differ from those of the controller.

## On the real car

A recorded video can judge vision only, because its car does not react to our commands.
On the track, steering and speed are changed by hand, one at a time, starting at low
speed. When a TEMPORARY value is measured, it is replaced and the tuning is repeated.
