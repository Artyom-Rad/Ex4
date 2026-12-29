# Training mechanism

**"Training" here means automatic tuning of the settings in `src/config.py`, scored
by the benchmark.** There is no neural network. This document defines the mechanism. The automatic
search is not built. The present values were tuned by hand with the same loop, see "What was really done".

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

1. The car keeps the rule of the SRS (FR-008): at most two wheels cross a border, for up to about a second.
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

## The benchmark

`python src/main.py benchmark` runs the same test every time, so two versions can be compared.

| | In the simulator | On real videos |
|---|---|---|
| Runs | 60 simulated seconds on each of the six boards | Every video in `videos/` |
| Measures | Full laps, times the car left the lane, line visibility, processing time | Line visibility, visible borders, processing time |
| Cannot show | Slipping, a weak battery, real light | Driving, because the recorded car does not follow the commands |

The column `left_lane` counts every time that a wheel crosses a border. That is stricter than FR-008.
Two runs of one version give the same laps and detections. The last results are in
[framework-results.md](framework-results.md).

## What was really done

The loop was the one above, with a person in place of the random search: drive, look at the recording, find
the cause, change one thing, and run the benchmark and the tests again. One rule was not kept: board 4 was
also used for tuning. So the only independent check was the real car.

| What was learned | Where it came from | What changed |
|---|---|---|
| The formula from the slope could not follow narrow turns | Simulator, with the measured turning radii | The planner that compares 243 short drives |
| Drives of 36 cm were too short for the half turns | Simulator, boards 2 and 4 | `PLAN_DISTANCE` 36 to 44 |
| Commands came too late | Flashing screen filmed by the camera of the car | `VIDEO_DELAY` 0.125 s and `COMMAND_DELAY` 0.035 s, used in the plan |
| The car was faster in turns than measured in circles | Drive on board 1, filmed from above | `REAL_SPEEDS`, `FULL_TURN_SPEED_LEFT` and `FULL_TURN_SPEED_RIGHT` |
| The motor almost stalls at speed 15 | Two filmed drives | Turn and straight speed 20 |
| A scribble in a corner looked like a dash | Recording of board 4, 28 December | False dashes are removed with the remembered borders |
| Far borders broke into pieces that looked like dashes | Recordings of board 5 | `BORDER_GAP_MAX` and the other `BORDER_` settings |

The final check was the real car on three boards on 29 December 2026: 6, 5 and 5 full laps in a minute.
