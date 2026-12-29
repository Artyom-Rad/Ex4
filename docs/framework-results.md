# Results of the framework

What the framework reached, measured on three races of the real car on 29 December 2026.
The files of every race are in [races/](../races/README.md).

## Summary

The program drives the car by its own camera and without a person. It drove a full minute on each
of three boards, with one set of settings, and did not stop for good on any of them.

| Race | Board | Full laps in 1 minute | Lap time | Border crossings | Speed | Wheel |
|---|---|---|---|---|---|---|
| 1 | Printed white board | **6** | 8.4 to 10.6 s | None | 20 | 42.1 to 60.8 |
| 2 | Long white board | **5** | 10.8 to 12.0 s | 2 | 20 | 42.1 to 60.8 |
| 3 | Pink board 5, the difficult one | **5** | 10.4 to 11.0 s | 11 | 20 | 42.1 to 60.8 |

- **The goal was one full lap in under a minute.** Every board was driven at least five times.
- **Laps were counted on the phone videos**, not taken from the program. A lap ends where the car
  first started to move.
- The wheel used only three values: 42.1 is full left, 50 straight and 60.8 full right. These are the
  ends that the wheels really reach. There is no steering trim.
- Speed 20 is about 33 cm/s. It was the same on straights and in turns.

## The videos

| | Race 1, printed board | Race 2, long white board | Race 3, pink board 5 |
|---|---|---|---|
| Filmed from above | [phone.mp4](../races/race1_printed_board/phone.mp4) | [phone.mp4](../races/race2_long_white_board/phone.mp4) | [phone.mp4](../races/race3_pink_board_5/phone.mp4) |
| Camera of the car | [original.mp4](../races/race1_printed_board/original.mp4) | [original.mp4](../races/race2_long_white_board/original.mp4) | [original.mp4](../races/race3_pink_board_5/original.mp4) |
| With the overlay | [overlay.mp4](../races/race1_printed_board/overlay.mp4) | [overlay.mp4](../races/race2_long_white_board/overlay.mp4) | [overlay.mp4](../races/race3_pink_board_5/overlay.mp4) |
| Commands | [frames.csv](../races/race1_printed_board/frames.csv) | [frames.csv](../races/race2_long_white_board/frames.csv) | [frames.csv](../races/race3_pink_board_5/frames.csv) |

## Laps: the phone against the program

The program also estimates the laps from its own motion. The estimate differs from the video on two
boards, and **the phone video decides**.

| Race | Phone video | `summary.txt` | Why they differ |
|---|---|---|---|
| 1 | 6 | 6 | Equal |
| 2 | 5 | 4 | The program counts from the start of the first turn, which came about 2 s after the start of the run. The fifth lap was complete on the video, but its first turn had not begun again. |
| 3 | 5 | 6 | The program ends a lap when it has turned 300 degrees and a new turn begins. After 51.7 s it took two left corrections for new laps, so it counted laps of 7.3 and 6.2 s. Real ones took about 11 s. |

The rows are in `turns.csv` of each race.

## Leaving the lane

The rule (SRS, FR-008): at most two wheels over a border, for up to about one second, and the car
comes back by itself. All frames of the phone videos were checked, ten for each second. The number
of wheels was read by eye, because the car is higher than the board and hides a part of it.

**Race 1, printed board:** no crossing.

**Race 2, long white board:**

| Phone video | Where | Wheels over the line | About how long |
|---|---|---|---|
| 0:08.8 | Before the top turn, inner border | 2 | 0.4 s |
| 0:20.4 | The same place | 2 | 0.4 s |

Both are inside the rule. In the other laps the car passes this place close to the border, but inside.

**Race 3, pink board 5:**

| Phone video | Where | Wheels over the line | About how long |
|---|---|---|---|
| 0:06.4 | Left turn in the middle, inner border | 2 | 0.9 s |
| 0:08.5 | Top left turn, inner border | 1 to 2 | 0.2 s |
| 0:09.2 | Top left turn, outer border | 2, and the other two on the line | 0.7 s |
| 0:15.8 | Bottom left turn, outer border | 2 | 0.5 s |
| 0:20.2 | Top left turn, outer border | 1 to 2 | 0.3 s |
| 0:30.9 | Top left turn, outer border | 2 | 0.5 s |
| 0:41.9 | Top left turn, outer border | 2 | 0.3 s |
| 0:47.2 | Bottom left turn, inner border | 1 to 2 | 0.4 s |
| **0:48.0** | Bottom left turn, outer border | **up to 3 for a moment** | 0.9 s |
| 0:52.2 | Top left turn, outer border | 2 | 0.3 s |
| 0:53.2 | Before the top right turn, inner border | 2 | 0.5 s |

The car came back by itself every time. Ten crossings are inside the rule. The one at 0:48, in the
fifth lap, breaks it for a moment, because a third wheel crossed. A judge who counts only laps
inside the rule would count four laps in race 3.

## Why board 5 is difficult

- Its turns are narrow. In the half turns to the right the dashed line has a radius of about 9 cm, and
  the car needs 11.5 cm. In the left turns it bends with 10 to 15 cm, and the car needs 16 cm. These
  radii were measured at speed 20, to the middle of the car.
- In the narrow turns the dashes leave the picture. The program saw the dashed line in 86.7% of the
  frames, against 96.2% and 99.9% on the other boards. The longest gap was about 0.8 seconds. It
  finished these turns with the lines it remembered.

**Expected improvements. None of them was tested:**

- The drive could be smoother, but that depends on the hardware, mainly on the turning radius of the
  car, which is large for the narrow turns of this board.
- A lower speed could also make the drive smoother, at the cost of fewer laps in a minute. The motor
  of this car almost stalls at speed 15, so there is little room below 20.
- Stronger hardware could also make it smoother.

## Speed of the program

End-to-end is the time from taking a frame to sending the command that is based on it.

| Race | Median | 95% of the frames | 99% of the frames | Dropped frames | Frames without a command |
|---|---|---|---|---|---|
| 1 | 193 ms | 257 ms | 278 ms | 5 of 1480 | 176 |
| 2 | 188 ms | 241 ms | 269 ms | 16 of 1479 | 113 |
| 3 | 168 ms | 232 ms | 260 ms | 4 of 1480 | 59 |

- The WiFi video link takes about 134 ms of this. It is the largest part, and software on the
  computer cannot shorten it.
- A frame older than 300 ms is never used. If no newer one is ready, the car gets a stop. This
  happened in 17, 30 and 7 of the recorded frames. The longest stop was about 0.6 s, at 12.0 s of
  race 2.

## Simulator against the real car

The same program drove 60 simulated seconds on every board. The real numbers are from the phone videos.

| Board | Laps in the simulator | Laps of the real car | Border crossings in the simulator | Most wheels outside |
|---|---|---|---|---|
| Printed | 7.4 | 6.4 | None | 0 |
| Long white | 5.9 | 5.1 | None | 0 |
| Pink 5 | 6.3 | 5.5 | 12, up to 0.7 s | 2 |
| Pink 2 | 6.3 | Not raced | 12, up to 0.7 s | 2 |
| Pink 4 | 6.4 | Not raced | 12, up to 0.9 s | 2 |
| White 1 | 6.1 | Not raced | 6, up to 0.9 s | 3, and 4 in one lap |

- **The simulated car is about 15% faster.** It never slows down for a short stop, and a new frame arrives
  30 times a second instead of 25. These are probable reasons. They were not measured one by one.
- **The simulator showed where board 5 is hard.** It crosses the borders there about twice in each lap, and so does
  the real car: 11 times in 5.5 laps. On the printed board neither of them crosses.
- **Known limit, white board 1.** In its left half turn the dashed line has a radius of about 13 cm, and the
  car needs about 16. That is the main reason why it swings out there. A rough calculation shows that the lane
  is wide enough for another way into the turn, but that was not tried.
- `benchmark` counts a lap only if no wheel ever crosses a border. By that stricter count it reports 7 laps on
  the printed board, 5 on the long white one, and none on the others.

**On recorded videos** the benchmark measures only what the program sees:

| Video | Dashed line seen | Borders seen | Time for a frame, median and 95% |
|---|---|---|---|
| `7.mp4`, white board 1 | 100.0% | 100.0% | 47 and 73 ms |
| `8.mp4`, white board 1 | 99.9% | 99.9% | 43 and 65 ms |
| `17.mp4`, white board 1 | 97.0% | 95.2% | 39 and 68 ms |
| `12.mp4`, another track with white dashes on a dark road | 89.0%, not reliable | 10.1% | 20 and 49 ms |

The times come from an old laptop (i5-3340M) that ran two measurements at once.

## Which parts of the assignment this shows

| Item | Result |
|---|---|
| Races with everything recorded (9) | Three races, each with the original video, the overlay video, `frames.csv` with time, frame, wheel and speed for every frame, and a phone video from above |
| Recorded demo (10) | These three videos are the recorded demo |
| Conclusion (11) | This document |

**About the recordings:**

- `original.mp4` and `overlay.mp4` play 1.2 times too fast. The camera reports 30 frames per second,
  and about 25 arrived. So 59 seconds of driving play in 49. The times in `frames.csv` are correct,
  and row number *n* always belongs to frame number *n* of the video.
- These runs have no `metadata.json`. The program saves it since a later commit of the same day.

## Conclusion

1. **It works.** One program with one set of settings drove three different boards, white and pink,
   with 5 to 6 full laps in a minute.
2. **Planning with the real turning radius made the difference.** The first version steered by the
   slope of the next dash and could not follow narrow turns. Comparing 243 short drives with a model of
   this car can.
3. **Late frames matter as much as finding the line.** At 33 cm/s the car drives about 6 cm before a
   command from a frame arrives. The program plans from where the car will be.
4. **The limit now is the car.** It never left the lane on the printed board, and twice for a moment on the long
   white one. In the narrow turns of board 5 it uses the space beyond the border in every lap.
5. **What we would do next:** measure whether the car stops without commands, try another way into the
   narrow turns, and test a faster straight speed.
