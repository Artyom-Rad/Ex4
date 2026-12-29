# The car after the measurements

What was measured on the real car, how, and where the program uses it. The values are in
`src/config.py`. They come from section 5.4 of the SRS, from two videos of 26 December 2026 (turns at speed
20 with the new steering ends), and from the drives of 27 and 28 December.

## Speed

`byte = 128 + speed * 127 / 100`: 20 gives `0x99`, 60 gives `0xCC` and 100 gives `0xFF`.

The real speed does not grow evenly with the command. The car drives 33 cm/s at 20, about 73 at 60 and
only 95 at 100. So `real_speed` uses a table (`REAL_SPEEDS`) with straight lines between the points. At 15
the car drives only 17 cm/s, and 10 to 15 in turns, because the motor almost stalls. That is why we race
at 20.

Full steering slows the car only a little: 31.6 cm/s to the left and 30 to the right
(`speed_kept_in_turn`).

**How was it measured?** From a real drive on board 1 on 27 December. Every frame of a video from above
was straightened by the board, which gives the position of the car in cm. Then we searched for the speeds
and radii that explain the path from the commands that were sent. The radii came out as 15.9 and 11.7 cm,
almost as measured before.

**Why were the earlier numbers (26 and 21 cm/s) misleading?** They came from full circles, in which the car
slows down more. The turns of a board are too short for that. The planner believed that the car was slower,
began its turns late, and the car left the track.

**Speeding up and braking:** it takes 0.33 s to close 63% of the difference when speeding up, and only
0.07 s when braking (`next_speed`). Measured in videos from above, next to a ruler.

## Motion measured by the camera (`camera_motion.py`)

The real speed changes from drive to drive, so a fixed number in the config is not enough.

**Turning:** when the car turns right, the room above the horizon moves left in the picture. The room is
compared between two frames (phase correlation), and the shift is divided by 2.5 pixels per degree.

**Speed:** the lines of a frame from about 0.12 s ago are moved back by 44 distances, from 0 to 10.75 cm.
The distance at which they lie best on the lines of the newest frame was driven. Distance divided by time
is the speed.

**Why is there not always a speed?** A straight border looks the same after any distance. Only dashes and
turns tell something. If the match is not clear, the estimate is kept.

**Correcting the estimate (`MotionEstimate.correct`):** the picture arrives late. So the position is
corrected at the time the picture was taken, and the commands sent since then are applied again.
`speed_factor` remembers whether the car is faster or slower than the table, and the planner uses it.

**Checked against videos from above:** the correlation of the turning rate is 0.96 and 0.97, and the median
error of the speed is 4.0 and 2.4 cm/s.

## When the line disappears, or the car leaves the lane (28 December)

On 28 December the car did well on the long white board but left boards 1 and 4. Comparing the video from
above with the commands showed the reasons, and each one was corrected:

1. **Continuing the line** (`_continuation` in `local_map.py`). In the middle of a sharp turn the dashes
   leave the picture. The line used to go on at the angle of the last dash and ran into the border. The
   planner sent "straight" for 5 frames, and the car left the lane. Now many arcs are tried, and the one that
   stays between the remembered borders is used. An arc that crossed a border counts as bad from there on.
2. **Holding a turn** (`turn_side` in `planner.py`). In the state `FINISH_TURN`, while the car really turns
   (more than 12 degrees in a quarter of a second), only steering to the same side is allowed. The side comes
   from the measured turn and not from the last command, so that a mistake is not held.
3. **False dashes** (`without_false_dashes`). A scribble in the corner of board 4 looked like a dash, and the
   car turned to it. Now a dash is refused if it lies on a remembered border, or if the way to it crosses one.
   Only borders seen from close by are trusted, because far dashes run together and look like a border. A car
   on a border looks only from the remembered line, because from there no border lies between it and the edge
   of the board, which also looks like dashes.
4. **Outside the lane** (`_note_lane` in `controller.py`). The car is outside if a remembered border lies
   between it and the remembered line, in 3 frames in a row. It tries to come back for 1.5 s and then stops. It
   drives on only after 3 frames that look like our lane: dashes between two borders.
5. **Jumps of the speed** (`_corrected_speed` in `car_model.py`). Sometimes the camera matched the wrong dash
   and measured 1 instead of 26 cm/s. A speed that is far from the estimate and also from the last measurement
   does not count, unless it repeats 7 times in a row.
6. **A slow start** (`warm_up` in `main.py`). The first calculations are slow, so the first frames were too
   old and stops were sent. Now some simulated frames are calculated before the video is opened.

**Not solved:** in the left half turn of board 1 the car leaves the lane. In the simulator 2 to 3
wheels are outside for about 0.8 s in each lap, and in one of six laps all four for a moment. The dashed line bends there with a radius of about 13 cm, and
the car needs about 16. Another way into the turn might avoid it, but that was not tried.

## Delays (27 December, `latency-test`)

| | Value | How it was measured |
|---|---|---|
| Video | 0.125 s | 60 flashes of the screen, medians 0.122 and 0.128 |
| Command | 0.035 s | Video at 240 frames per second: the wheels are half way when the screen changes |

**Why does a small error in the delay of the screen not matter?** It is added to one delay and taken from
the other, and the controller uses their sum: 0.16 s.

## Turns

| | Left | Right |
|---|---|---|
| Speed 20 | 16 cm | 11.5 cm |
| Speed 60, with the old steering ends | 22.5 cm | 17 cm |

The radius was measured to the middle of the car. The model uses the rear axle, 2 cm further back. By
Pythagoras: `sqrt(16² - 2²) = 15.9`.

The largest angle is `atan(4 / 15.9) = 14.1` degrees to the left and 19.5 to the right. **Example:** wheel 45
is 9 degrees to the left. `9 / 14.1 = 0.636`, so the byte is `128 - 0.636 * 72 = 82`.

The ends are `0x38` and `0xC8`, from `steering-test`.

## Camera

The horizon is 12.5 rows below the middle of the picture, and the tilt is 2.5 degrees. So there are 5 pixels
for each degree in the middle. With 5 pixels everywhere, 55 degrees would reach only pixel 275, but they are at
the edge of the picture, at pixel 320. So the scale grows toward the sides (`_bend`). This corrects the
distortion of the lens.

**Check:** row 233 comes out 20.0 cm in front of the front wheels, as measured.

## Safety

`SPEED_LIMIT = 20`. `drive` refuses a higher speed, and `CarLink.send` limits it again before sending. Manual
driving starts at the limit, and only the `+` key raises it.
