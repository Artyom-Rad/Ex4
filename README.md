# Race Ex4: autonomous track car

A small WiFi camera car that drives itself along a dashed line on hand-drawn
tracks, and a simulator of the car and the tracks.

**Status:** step 6 of 7. The steering is planned with the turning radii that were
measured last, see [docs/measured-car.md](docs/measured-car.md). The car drives by what its
camera sees, and every run is saved. The real car has driven by itself. It does well on the
long white board, but it left boards #1 and 4 on 28 December. The causes were found in the
recordings and corrected. The corrected program has not driven the real car yet.
[docs/acceptance.md](docs/acceptance.md) shows what is done and what is open.
The plan is in [docs/plan.md](docs/plan.md).

## The problem

The car has a camera on its roof and no computer of its own that can drive.
It sends video to a computer over WiFi, and the computer sends back steering
and speed. The software has to:

1. Find the dashed line and the two border lines in each video frame, on white
   and on pink boards, in changing light.
2. Steer along the dashed line without crossing a border line.
3. Complete as many clockwise laps as possible in one minute: fast on straights,
   slower before turns.
4. Act only on fresh frames, because a late command steers the car by an old
   picture.
5. Recover when the dashed line disappears, and stop when there is nothing to
   follow.
6. Save enough data from every run to find out what went wrong.

## Scope

### Included

- Line detection with classic computer vision, one algorithm for every track.
- A video overlay: lane center, yellow line, limit line, four dots, steering
  (0-100) and speed.
- Steering, recovery, speed control and lap counting.
- A simulator with the four boards from the pictures in `Race Ex4.docx`.
- For each run: original video, overlay video, frame CSV and turns CSV, plus
  line visibility and a latency report.
- A fixed benchmark for the simulator and for real videos.
- A document that defines the training mechanism (automatic parameter tuning).
  The tuning itself is not built.
- The link to the real car, with a dry-run mode that sends nothing.
- Manual keyboard driving, as an option.

### Not included

- AI models, reinforcement learning or any other model training.
- Depth estimation, obstacle detection and mapping for finding the way home.
- Reverse in autonomous driving.
- Support for other car models, and changes to the car's hardware or firmware.

The testing strategy will be written later.

## The car and the tracks

- The car is an RCFPV, model 6401. The address, port and packet layout come from the
  reference repository
  [naomital/my-car-control](https://github.com/naomital/my-car-control). Driving forward
  and steering were tested on our car.
- Steering is 0 to 100: 50 is straight, 25 is 45 degrees left, 75 is 45 degrees
  right. This is the wanted direction. The wheels reach only about 14 degrees left
  (42.1 on the scale) and 19.5 degrees right (60.8). Beyond that the car gets the
  outermost byte of that side.
- There are four boards: white #1, pink 2 and pink 4, each 70 x 100 cm, and a
  long white board without a number, 60 x 160 cm. The lines are black,
  about 0.5 cm wide, with dashes of 1 to 7 cm.
- Measured: 95 cm/s at speed 100 (byte `0xFF`), about 33 cm/s at speed 20 (`0x99`) and only
  about 17 cm/s at speed 15.
  The turning radius, to the middle of the car, is 16 cm left and 11.5 cm right at speed 20,
  and grows with the speed. The lens is 3 cm high, tilted 2.5 degrees upward and 110
  degrees wide.
- `SPEED_LIMIT` in `src/config.py` is the highest speed the program sends by itself. Raise
  it only after a clean lap.

## Values that are not measured yet

These values are placeholders, marked TEMPORARY in `src/config.py`. A result that
depends on them says nothing certain about the real car.

| Value | Placeholder | Status |
|---|---|---|
| Distance from rear axle to lens | 3 cm | Assumed |
| Delay of the computer screen in latency-test | 0.03 s | Assumed. It moves time between the video delay and the command delay, and their sum stays the same. |
| Noise in the simulated picture | 3 gray levels | Chosen by eye |
| Lane width when only one border is visible | 12 cm | Assumed |
| Lane widths of boards #1 and 4 | Taken from the pictures | Not measured, about 10 to 14 cm |

The turning radius is measured from the center of the circle to the middle of the car.

## Run the simulator

```powershell
python src/main.py simulate --board 2      # or 1, 4, white
```

Any key in the window stops the run. Options:
`--seconds`, `--turn-speed` and `--straight-speed` (0 to 100), and `--no-window`. The
tests run with `python -m pytest -q`.

### Files of a run

Each run gets a folder in `output/`:

| File | Content |
|---|---|
| `original.mp4` | Every frame that arrived |
| `overlay.mp4` | The same frames with the lines, the dots, steering and speed |
| `frames.csv` | One row for each frame: `time`, `frame`, `wheel`, `speed`. A processed frame has the command that was sent because of it. A skipped frame has the command that was in force when it arrived. |
| `turns.csv` | One row for each turn: number, lap, direction, size in degrees, start and end in seconds and in driven cm, and whether the track memory held the speed down before it |
| `timing.csv` | When each stage finished with each processed frame, and whether it saw the dashed line |
| `summary.txt` | Line visibility, latency percentiles, dropped frames, turns and laps |
| `metadata.json` | The settings of the run: mode, board, speeds, delays, noise seed and versions |

Times are in seconds from the first frame. Times in the CSV files are exact, while the
videos play at a constant rate: the one that the camera reports. If the computer is too slow
for the simulator, its videos get the mean rate that was really reached.

`simulate` follows the real clock, so two runs differ a little. With `--fixed-step` it uses a
simulated clock and shows no window, and equal runs save equal commands.

### How it steers

The car plans a short way ahead for every frame:

1. **Remember.** The dashes and border lines of the last 1.8 seconds are kept, because in
   a narrow turn the lines beside the car are already outside the picture. If the dashes
   end, the line goes on as an arc that stays between the remembered borders. A dash that
   lies on a remembered border or behind one is ignored.
2. **Try.** A drive of about 44 cm has 5 parts, and each part is full left, straight or
   full right. That gives 3⁵ = 243 drives. The car model tells where each one leads.
3. **Score.** A drive costs more if a wheel comes closer than 2.5 cm to a border, if it is
   far from the dashed line, if it ends in another direction than the line, and if the
   steering changes often. Getting farther along the line costs less.
4. **Act.** Only the first part of the cheapest drive is used. The next frame plans again.

The plan starts where the car will be when the command takes effect. For that the program
has to know how the car moves. The commands tell it at once, but not exactly, because the
real speed changes. So the camera corrects it, up to the time of the newest frame:

- **Turning:** when the car turns right, the room above the horizon moves left in the picture.
- **Speed:** the lines of a frame from about 0.12 s ago are moved back until they lie on the
  lines of the newest frame. If the lines do not show the distance, the estimate is kept.

The orange and blue
dots are shown on the video, but the steering does not come from the slope between them.

| State | When | What the car does |
|---|---|---|
| Follow | The dashed line is close | Plans along the dashed line |
| Finish turn | The line is lost in a turn | Plans with the lines it remembers, for up to 1 s, or 0.5 s without any line |
| Align | Only border lines are visible | Plans along the center between them |
| Stopped | Nothing to follow | Stops, and drives on when a line is visible again |
| Stopped | Outside the lane for 1.5 s | Stops, and drives on only when dashes between two borders are visible |

### Turns and laps

The turns, the track memory and one of the two lap counts come from this estimated
movement, because the car does not report its position. In the simulator the true
number of laps is printed next to it. On the real car, check the laps on the video.

## Drive the real car

Read [docs/race-day.md](docs/race-day.md) first.

```powershell
python src/main.py latency-test      # how late the video is, motor off, needs the car
python src/main.py steering-test     # how far the wheels turn, motor off, dry run
python src/main.py manual            # keyboard, dry run
python src/main.py drive             # by itself, dry run
python src/main.py drive --send      # by itself, really drives the car
```

Without `--send` the packets are printed and nothing is sent. Both modes need the video
stream of the car. To try them without a car, add `--video videos/7.mp4`. Such a run can
never send.

| Key in manual mode | Action |
|---|---|
| A / D | Steer left / right |
| C | Center the steering |
| W / S | Drive forward / backward |
| + / - | Raise / lower the forward speed, also while driving. The picture shows the value and `MAXIMUM` at the end of the range. |
| Space | Stop, keep the steering |
| X | Stop and center the steering |
| P | Save a screenshot in `output/` |
| Q / Esc | Quit and stop the car |

In `drive`, any key in the video window stops the car.

## Find the lines in videos

```powershell
python src/main.py video videos/7.mp4 videos/8.mp4 videos/12.mp4 videos/17.mp4
```

This saves each video with the overlay, and a CSV with the steering and speed that the
program would command, in `output/` and prints in how many frames a
line was found. Video 12 shows a different track, with white dashes on a dark road.
Lines found there are not reliable.

| Color | Meaning |
|---|---|
| Yellow line | The dashed line |
| Green dot | The point of the yellow line closest to the car. The front of the car is below the picture, so the dot is at the lowest visible point. |
| Orange and blue dots | Near and far end of the next dash |
| Pink line | The limit up to which dashes are used for steering, 25 cm from the rear axle |
| Red dot | The farthest visible point of the track, only beyond the limit |
| Light blue line | Center of the lane |
| Small dark red dots | Points found on the border lines |

## Benchmark

```powershell
python src/main.py benchmark
```

This drives 60 simulated seconds on every board, runs detection on every video in
`videos/`, and saves `benchmark.csv`. It takes several minutes. Two runs of the same
version give the same laps and detections. Only the processing times change. The full
latency, with the video link, is in the `summary.txt` of a run.

## Requirements

Python 3.8 or later, with `opencv-python`, `numpy` and `pytest`.

## Folders

| Path | Content |
|---|---|
| `src/` | Source code. Board geometry is in `src/tracks/`. |
| `tests/` | Automated tests |
| `docs/` | Plan, measurements, reviews and race-day checklist |
| `output/` | Files saved by runs |
| `videos/`, `my-car-control/` | Inputs and reference, not changed by this project |
