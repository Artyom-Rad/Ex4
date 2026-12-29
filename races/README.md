# The recorded races

Three races of the real car, driving by itself for one minute, on 29 December 2026. They are also the
recorded demo of the project. The analysis is in
[docs/framework-results.md](../docs/framework-results.md).

| # | Folder | Board | Full laps in 1 minute | Laps in `summary.txt` (estimate) | Run folder on our computer |
|---|---|---|---|---|---|
| 1 | [race1_printed_board](race1_printed_board/) | Printed white board, 70 x 100 cm | **6** | 6 | `20261229_200346_car` |
| 2 | [race2_long_white_board](race2_long_white_board/) | Long white board, 60 x 160 cm | **5** | 4 | `20261229_200549_car` |
| 3 | [race3_pink_board_5](race3_pink_board_5/) | Pink board 5, 70 x 100 cm, the difficult one | **5** | 6 | `20261229_195845_car` |

**The laps were counted on the phone videos.** Where `summary.txt` differs, the phone video decides.
The program only estimates its laps from its own motion.

All three races: speed 20 on straights and in turns, wheel between 42.1 and 60.8 (50 is straight), no
steering trim.

## The files of a race

| File | Content |
|---|---|
| `phone.mp4` | The whole race, filmed from above with a phone |
| `original.mp4` | Every frame that arrived from the camera of the car |
| `overlay.mp4` | The same frames with the yellow line, the lane center, the dots, wheel and speed |
| `frames.csv` | One row for each frame of `original.mp4`: `time` in seconds, `frame`, `wheel` (0 to 100), `speed` (0 to 100) |
| `turns.csv` | One row for each turn that the program noticed: lap, direction, degrees, start and end in seconds and in cm |
| `timing.csv` | For each processed frame: when it was taken, received, processed and answered, and whether the dashed line was seen (1) or not (0) |
| `summary.txt` | Line visibility, delays, dropped frames, turns and estimated laps |
| `preview.gif` | One lap for the README: phone on the left, overlay on the right. The two are lined up only roughly. |

## Good to know

- **CSV and TXT files are exact copies** of what the program saved.
- **The videos were compressed** to H.264, so that they are small and play in a browser. The phone
  videos were also made smaller, from 3840 x 2160 at 60 frames per second to 1920 x 1080 at 30.
  `original.mp4` and `overlay.mp4` kept every frame, so frame *n* still belongs to row *n* of
  `frames.csv`.
- **No video has sound.** The place and time that the phone stores in a video were removed too.
- **`original.mp4` and `overlay.mp4` play 1.2 times too fast.** The camera reports 30 frames per
  second, but about 25 arrived. So 59 seconds play in 49. The times in `frames.csv` are correct.
- **Rows with speed 0** are short stops for safety: the newest frame was older than 0.3 seconds.
- **There is no `metadata.json`.** These races were driven before the program began to save it, about an
  hour and a half later on the same day. It is missing and was not made up afterwards.
- The clock of the phone is one hour ahead of the clock of the computer.
