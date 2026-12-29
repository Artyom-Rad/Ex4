# Acceptance

The status of every assignment item and every requirement on 30 December 2026, after the three recorded
races of the real car.

| Result | Meaning |
|---|---|
| Pass | The criterion was checked by a test, a run or a race |
| Simulator | The criterion was met in the simulator. It was not checked separately on the real track. |
| Partly | Part of the criterion is open or was not met, as noted |
| Open | Not done or not known |

## Assignment

The line numbers are those of the assignment file.

| Line | Item | Result | Proof |
|---|---|---|---|
| 2 | Repository, problem and scope | Pass | [README.md](../README.md) |
| 3 | SRS | Pass | [SRS.docx](../SRS.docx), version 1.0 |
| 4 | Review of related simulations | Pass | [simulation-review.md](simulation-review.md) |
| 5 | Simulation close to the real car | Pass | `src/simulator.py`: six boards, with the measured speeds, radii, delays and camera. The differences are in [framework-results.md](framework-results.md). |
| 6 | Control loop in the simulation | Pass | `python src/main.py simulate`. A lap on all six boards, see FR-008. |
| 7 | Overlay with lane center, wheel and speed on a given video | Pass | `python src/main.py video`, also with a button to upload a video |
| 8 | Training mechanism and benchmark | Pass | [training-mechanism.md](training-mechanism.md), `python src/main.py benchmark`. The automatic search is defined and not built. |
| 9 | Testing strategy | Pass | [STP.md](STP.md), [STD.md](STD.md), [test-report.md](test-report.md) |
| 10 | Races with full recording | Pass | [races/](../races/README.md): original video, overlay video and CSV for every frame |
| 11 | "Perform a well-recorded demo in class" | Decided by the team | The three recorded races are handed in as the recorded demo. There is no other recording of a demo. |
| 12 | Conclusion | Pass | [framework-results.md](framework-results.md) |

## Functional requirements

| ID | Requirement | Result | Evidence or what is open |
|---|---|---|---|
| FR-001 | Video from the car | Pass | The stream opened in all three races. Without a stream the address is reported and nothing is sent. |
| FR-002 | Drive command | Pass | Packets are identical, byte for byte, to those of the reference script, and the car drove by them. Speed 100 is 0xFF. |
| FR-003 | Repeated command | Pass | 20 repeats per second, also while the video stalls. Checked over the network inside the computer. |
| FR-004 | Safe stop | Pass | 10 stop packets after quit, lost stream and Ctrl+C. Without a network it keeps trying for 10 seconds and then warns. |
| FR-005 | Manual driving | Partly | Every key gives the right packet. Forward and steering were tried on the car, the other keys are not written down. |
| FR-006 | Screenshot | Pass | Saved in `output/` instead of `assets/`, by the user's decision |
| FR-007 | Autonomous driving | Pass | Three races of a minute. No manual command exists in this mode. |
| FR-008 | Staying on the track | Partly | Races: no crossing on the printed board, 2 on the long white one, 11 on pink board 5. All but one are inside the rule: at 0:48 on board 5 a third wheel crossed for a moment. Simulator: inside the rule on boards 2, 4, 5, printed and white. On board 1 a third wheel crosses for about 0.2 seconds in the left half turn, and in one of six laps all four for a moment, mainly because the car turns more widely than the line. The lists are in framework-results.md. |
| FR-009 | Lines and board color | Partly | All simulator test frames with a whole dash in view. By eye 58 of 60 real frames of a white board. In the races the dashed line was seen in 96.2, 99.9 and 86.7% of all frames, including those with no dash in the picture. The rate on real pink frames with a dash in view was not counted. |
| FR-010 | Color rules | Pass | Documented in `src/config.py` |
| FR-011 | Dash sizes | Pass | 1 cm, 7 cm and curved dash |
| FR-012 | Steering scale | Pass | Always 0 to 100. Converted to the byte for each side, limited to 14 degrees left and 19.5 right. |
| FR-013 | Steering from the planned path | Pass | The planner replaced the slope, approved by the lecturer. The dots are still found and shown. |
| FR-014 | Left and right turns | Partly | All turns of the three races were driven. See FR-008 for the crossings. |
| FR-015 | Recovery by the border lines | Simulator | On a straight and for half a lap without dashes. On a whole lap of board 2 without any dash the car can leave the lane. |
| FR-016 | Finishing a turn without the line | Partly | Simulator: 12 cm of dashes covered in the middle of every turn, and 0.4 seconds without a picture. On board 5 the real car finished turns with the dashes out of the picture for up to 0.8 seconds, with the crossings of FR-008. |
| FR-017 | Laps in one minute | Pass | 6, 5 and 5 full laps in a minute, counted on the phone videos |
| FR-018 | Changing speed | Partly | Slower before turns if the straight speed is higher. Both are 20 by default, because the car almost stalls at 15. Straights up to about 40 cm between two turns are driven at turn speed, so the speed does not drop there. |
| FR-019 | Turn speed setting | Pass | `--turn-speed` |
| FR-020 | Track memory | Simulator | `turns.csv` shows its use from lap 2 |
| FR-021 | Yellow line | Pass | At most 1.5 cm from the dashed line in the simulator |
| FR-022 | Green dot | Pass | At the lowest visible point of the yellow line, because the car front is below the picture |
| FR-023 | Orange dot | Pass | Within 1 cm in the simulator, checked by eye on real frames |
| FR-024 | Blue dot | Pass | As FR-023 |
| FR-025 | Red dot and limit line | Pass | |
| FR-026 | Steering value on screen | Pass | The last command that was sent |
| FR-027 | Newest frame only | Pass | |
| FR-028 | Waiting for a new frame | Pass | |
| FR-029 | No control from old frames | Pass | Window 0.3 seconds, from the measured delay |
| FR-030 | Separate stages | Pass | Three threads, and one for recording |
| FR-031 | Time stamps | Partly | The car sends no time of capture, so it is estimated with `VIDEO_DELAY` |
| FR-032 | Latency report | Pass | `summary.txt`, equal to a recalculation from `timing.csv` |
| FR-033 | Line visibility | Pass | As FR-032 |
| FR-034 | Turns file | Pass | One row for each turn |
| FR-035 | Run recording | Pass | Equal number of frames. Frames wider than 1280 are shrunk. |
| FR-036 | Simulated car and track | Partly | Sizes as in the document. Speed, radii, camera, delays and acceleration are measured. No sliding, flipping or stall at low speed. |
| FR-037 | Tracks from the pictures | Partly | The four boards of the pictures, and boards 5 and printed from photos. Boards 2 and white have the written lane widths. The road signs are not drawn. |
| FR-038 | Lane center and speed on the video | Pass | |
| FR-039 | Frame file | Pass | One row for each frame of the original video |
| FR-040 | Benchmark | Pass | Two full runs gave the same laps and detections |

## Non-functional requirements

| ID | Requirement | Result | Evidence or what is open |
|---|---|---|---|
| NFR-001 | End-to-end latency | Pass | Races: median 168 to 193 ms, 99% below 278 ms. About 134 ms of it is the WiFi video link. |
| NFR-002 | Small buffers | Partly | Between the stages: 1 frame. FFmpeg gets `nobuffer` and one decoding thread. OpenCV does not support setting the buffer size of this stream type. Buffers inside the car are unknown. |
| NFR-003 | Resolution and region | Partly | 320 x 180 is enough. 240 x 135 did equally well in the simulator, so the smallest size is not proven. |
| NFR-004 | Model precision and runtime | Not needed | No model is used |
| NFR-005 | Video encoding | Open | The codec of the stream was not read. See docs/race-day.md. |
| NFR-006 | Physical link | Partly | The car is known to work over WiFi only. The port on its bottom looks like a charging port and was not checked. |
| NFR-007 | Network transport | Partly | Commands use UDP. The program asks for video over UDP, which a test server confirmed. The answer of the car is open. |
| NFR-008 | Lighting | Partly | Passes with changed light in the simulator. The real recordings show different rooms and three boards. Light that changes during a drive was not recorded. |
| NFR-009 | Controls shown | Pass | At start and in the window |
| NFR-010 | Readable code | Pass | Code review |
| NFR-011 | Comments | Pass | Code review. Comments were completed on 30 December. |
| NFR-012 | Meaningful names | Pass | Scan for one-letter names, and code review |
| NFR-013 | No idle code | Pass | Scan for unused names, and code review |

## What is still open

1. Whether the car stops by itself when no commands arrive was not measured, see `race-day.md`.
2. The codec of the video stream (NFR-005), and a drive in changing light (NFR-008).
3. Boards 1, 2 and 4 were not raced again with the final program. On 28 December an earlier version left
   boards 1 and 4.
4. The automatic search of the training mechanism is not built, by decision.
