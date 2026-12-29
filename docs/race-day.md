# Race day checklist

You run the car. Without `--send` the program only prints packets and sends nothing.
Stop at the first step that fails, and do not go on to the next part.

## Safety rules

- Know the power switch of the car. While it can drive, one person stands next to it,
  ready to lift it and switch it off.
- **Any key in the video window** stops an autonomous drive. Click the window first.
  Ctrl+C in the terminal works too.
- Never close the terminal while the car drives, and switch off the sleep mode of the
  laptop. A program that is killed cannot send a stop.
- The program prints "THE CAR MAY STILL BE DRIVING": switch the car off by hand.

## 1. Before the day: does the link work?

Forward and steering already worked on our car. Check the rest with the **wheels in the
air**.

- [ ] Charge the car and the laptop. Close other programs, because they slow down vision.
- [ ] Connect the computer to the WiFi network of the car.
- [ ] Open `rtsp://172.16.11.1/live/ch00_1` in VLC. No picture: find the right address and
      change `STREAM_ADDRESS` in `src/config.py`.
- [ ] In VLC, open Tools > Codec Information and note the codec: ____________
- [ ] See the camera without sending anything: `python src/main.py manual`
- [ ] Send for the first time: `python src/main.py manual --send`
  - [ ] A turns the wheels left, D right, and C centers them. Left and right are swapped:
        swap `STEERING_BYTE_LEFT` and `STEERING_BYTE_RIGHT`.
  - [ ] W drives forward, S backward, and SPACE stops. Q quits and stops the car.
  - [ ] Press W, then switch off the WiFi of the computer. Do the wheels stop by
        themselves? Yes / No. **If not, do not drive the car near people.**

## 2. Before the day: measure

Change the values in `src/config.py`. Only `CAMERA_FORWARD` is still assumed, and `FRESHNESS_WINDOW` is
chosen. The others were measured, and are needed again only if the car changes.

| Setting | How to measure |
|---|---|
| `STEERING_BYTE_LEFT`, `STEERING_BYTE_RIGHT` | Hold the car up, so that you see the front wheels. Try `python src/main.py steering-test` first, and then `python src/main.py steering-test --send`. The motor stays off. |
| `TURNING_RADII_LEFT`, `TURNING_RADII_RIGHT` | Needed again if the steering bytes change. In manual mode, press A or D until the steering no longer changes, drive a full circle at speed 20, and film it from above. Half the diameter of the path of the middle of the car. |
| `VIDEO_DELAY` | `python src/main.py latency-test`. Hold the car with its camera about 10 cm from the middle of the screen. The screen changes between black and white 30 times, and the result is printed. |
| `COMMAND_DELAY` | `python src/main.py latency-test --send`. The motor stays off. Film the screen and the front wheels together with a phone, in slow motion if possible. It is the time from the change of the screen to the turn of the wheels, plus `SCREEN_DELAY`. |
| `FRESHNESS_WINDOW` | Not measured but chosen: `VIDEO_DELAY` plus the p99 of vision and of command in `summary.txt`, plus about 0.05. If it is too small, the car never drives. |
| `CAMERA_FORWARD` | Ruler: from the rear axle to the lens |
| Check of the camera | Lay a strip of paper of 44 cm across the car's way, 25 cm in front of the rear axle, with its middle in front of the car. Run `python src/main.py drive`. The pink line has to cover the strip. |

`TYPICAL_LANE_WIDTH` can stay as it is. For `SPEED_UP_TIME` and `SLOW_DOWN_TIME`, film a start
and a stop from above, next to a ruler.

- [ ] Run `python -m pytest -q` and `python src/main.py benchmark`. If board 2 or 4 shows
      a lane exit, lower `TURN_SPEED` in `src/config.py`.
- [x] Record a short video on a pink board. Done: race 3 is on pink board 5.

## 3. Before the day: first drives by itself

- [ ] Dry run on the track, moving the car by hand: `python src/main.py drive --seconds 20`
      The yellow line follows the dashes. Steering is below 50 in left turns and above 50
      in right turns.
- [ ] First real drive: `python src/main.py drive --send --seconds 20`
      It drives at speed 20. Begin on the long white board, which leaves the most room for errors in the
      simulator. Keep a finger on the keyboard: any key stops the car.
- [ ] After a clean lap, raise `SPEED_LIMIT` in `src/config.py` by 5, and then the straight
      speed. Raise the turn speed last. Go one step back when the car touches a line.
- [ ] Best turn / straight speed: #1 ____ / ____  2 ____ / ____  4 ____ / ____  5 20 / 20

## 4. The races

For every race:

- [ ] The board is flat and clean, with even light and no strong reflections.
- [ ] The car stands on the dashed line of a long straight, facing **clockwise**.
- [ ] A phone films the whole board from above. It is the proof for the lap count.
- [ ] Start: `python src/main.py drive --send --turn-speed __ --straight-speed __`
      It stops after 60 seconds.
- [ ] Wait for "Saved in ...". Check that the folder holds `original.mp4`, `overlay.mp4`,
      `frames.csv`, `turns.csv`, `timing.csv`, `summary.txt` and `metadata.json`, and that both videos play.
- [ ] Rename the folder, for example `race1_board2`, and copy it to a second place.

| Race | Board | Turn / straight speed | Laps on the phone video | Lane exits | Notes |
|---|---|---|---|---|---|
| 1 | Printed white | 20 / 20 | 6 | None | `races/race1_printed_board` |
| 2 | Long white | 20 / 20 | 5 | 2 crossings, two wheels | `races/race2_long_white_board` |
| 3 | Pink 5 | 20 / 20 | 5 | 11 crossings, once three wheels | `races/race3_pink_board_5` |

The lap count in `summary.txt` is an estimate from the commands and the camera. The phone video decides.

## 5. A demo

The team hands in the three recorded races as the recorded demo. For a live one:

- [ ] Come early, and repeat a slow drive in the room, because the light is different.
- [ ] Show the simulator (`python src/main.py simulate --board 5 --seconds 20`), then the
      real car for one minute, then the overlay video and `frames.csv` of that run.
- [ ] Somebody films the demo.
- [ ] Plan B without a car: the simulator, and `python src/main.py drive --video videos/7.mp4`

## If something goes wrong

| Problem | Try |
|---|---|
| "Could not open the video stream" | WiFi network of the car? Address? Does VLC show the picture? |
| The car does not drive, and `summary.txt` shows many frames without a command | `FRESHNESS_WINDOW` is too small, or the video is slow |
| It reacts late, or cuts corners | Measure `VIDEO_DELAY` again. Lower the turn speed. |
| It swings from side to side | Raise `PLAN_CHANGE_WEIGHT` from 0.25 to 0.5 |
| It loses the line | Look at `overlay.mp4`. Change the light before the color rules. |

After the races, copy the run folders to `races/`, and write the results into
[framework-results.md](framework-results.md).
