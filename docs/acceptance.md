# Acceptance

Result for every assignment item and every requirement, as of step 6. Updated
after the car was measured. Driving forward and steering were tested on the real car, but
**it has not driven by itself yet.** "Simulator" results still depend on assumed delays.

| Result | Meaning |
|---|---|
| Pass | The criterion was checked by a test or a run, without the car |
| Simulator | The criterion was met in the simulator. The real track is still open. |
| Partly | Part of the criterion is open, as noted |
| Open | Needs the car, or was not done |

## Assignment

| Line | Item | Result | Note |
|---|---|---|---|
| 2 | Repository, problem and scope | Pass | README.md, and the repository on GitHub |
| 3 | SRS | Pass | Updated with the measurements of the car |
| 4 | Review of related simulations | Pass | docs/simulation-review.md |
| 5 | Simulation close to the real car | Partly | Built for boards #1, 2 and 4. The board without a number waits for its size. |
| 6 | Control loop in the simulation | Partly | The planner drives all three boards, see FR-008. |
| 7 | Overlay with lane center, wheel and speed | Pass | On the simulator and on recorded videos |
| 8 | Training mechanism and benchmark | Pass | docs/training-mechanism.md defines the mechanism. It is not built, by decision. |
| 9 | Testing strategy | Open | Postponed by the user. Needed before the hand-in. |
| 10 | Races with full recording | Open | The recording works. The user drives the races. |
| 11 | Recorded demo in class | Open | docs/race-day.md, part 5 |
| 12 | Conclusion | Open | Step 7, after the races |

## Functional requirements

| ID | Requirement | Result | Evidence or what is open |
|---|---|---|---|
| FR-001 | Video from the car | Partly | No stream: the address is reported and nothing is sent. Opening the real stream is open. |
| FR-002 | Drive command | Partly | Packets are identical, byte for byte, to those of the reference script. Forward and steering work on our car. Speed 100 is 0xFF. |
| FR-003 | Repeated command | Pass | 20 repeats per second, also while the video stalls. Checked over the network inside the computer. |
| FR-004 | Safe stop | Pass | 10 stop packets after quit, lost stream and Ctrl+C. Without a network it keeps trying for 10 seconds and then warns. |
| FR-005 | Manual driving | Partly | Every key gives the right packet. The effect on the car is open. |
| FR-006 | Screenshot | Pass | Saved in `output/` instead of `assets/`, by the user's decision |
| FR-007 | Autonomous driving | Simulator | No manual command exists in this mode |
| FR-008 | Staying on the track | Partly | The planner drives 4.7 to 4.9 laps in 60 seconds with the measured radii, measured in the simulator. At the narrowest turn wheels cross the line for up to 1.1 seconds, and the car comes back by itself. Usually two wheels, once three on board 2. Fourth board open. |
| FR-009 | Lines and board color | Partly | All simulator test frames with a whole dash in view. By eye 58 of 60 real frames of the white board. No real video of a pink board. |
| FR-010 | Color rules | Pass | Documented in `src/config.py` |
| FR-011 | Dash sizes | Pass | 1 cm, 7 cm and curved dash |
| FR-012 | Steering scale | Pass | Always 0 to 100. Converted to the byte for each side, limited to 14 degrees left and 19.5 right. |
| FR-013 | Steering from the planned path | Pass | The planner replaced the slope, approved by the lecturer. The dots are still found and shown. |
| FR-014 | Left and right turns | Open | See FR-008 |
| FR-015 | Recovery by the border lines | Simulator | Also a full lap without any dash |
| FR-016 | Finishing a turn without the line | Simulator | 0.4 seconds without a picture. With covered dashes in the half turn the car stops. |
| FR-017 | Laps in one minute | Simulator | On the real car the count is an estimate. The phone video decides. |
| FR-018 | Changing speed | Partly | Slower before turns. Straights up to about 40 cm between two turns are driven at turn speed, so the speed does not drop there. |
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
| FR-029 | No control from old frames | Pass | Window 0.25 seconds, to be set again with the real delay |
| FR-030 | Separate stages | Pass | Three threads, and one for recording |
| FR-031 | Time stamps | Partly | The car sends no time of capture, so it is estimated with `VIDEO_DELAY` |
| FR-032 | Latency report | Pass | `summary.txt`, equal to a recalculation from `timing.csv` |
| FR-033 | Line visibility | Pass | As FR-032 |
| FR-034 | Turns file | Pass | One row for each turn |
| FR-035 | Run recording | Pass | Equal number of frames. Frames wider than 1280 are shrunk. |
| FR-036 | Simulated car and track | Partly | Sizes as in the document. Speed, radii and camera are measured. The delays are guesses. No sliding or flipping. |
| FR-037 | Tracks from the pictures | Partly | Three of four boards. Board 2 has the written lane widths. The road signs are not drawn. |
| FR-038 | Lane center and speed on the video | Pass | |
| FR-039 | Frame file | Pass | One row for each frame of the original video |
| FR-040 | Benchmark | Pass | Two full runs gave the same laps and detections |

## Non-functional requirements

| ID | Requirement | Result | Evidence or what is open |
|---|---|---|---|
| NFR-001 | End-to-end latency | Partly | Board 2: p50 126, p95 150, p99 173 ms, of which 100 ms are the assumed video delay |
| NFR-002 | Small buffers | Partly | Between the stages: 1 frame. FFmpeg gets `nobuffer` and one decoding thread. OpenCV does not support setting the buffer size of this stream type. Buffers inside the car are unknown. |
| NFR-003 | Resolution and region | Partly | 320 x 180 is enough. 240 x 135 did equally well in the simulator, so the smallest size is not proven. |
| NFR-004 | Model precision and runtime | Not needed | No model is used |
| NFR-005 | Video encoding | Open | The codec has to be read in VLC, see docs/race-day.md |
| NFR-006 | Physical link | Partly | The car is known to work over WiFi only. The port on its bottom looks like a charging port and was not checked. |
| NFR-007 | Network transport | Partly | Commands use UDP. The program asks for video over UDP, which a test server confirmed. The answer of the car is open. |
| NFR-008 | Lighting | Partly | Passes with changed light in the simulator. The real videos show two rooms. Recordings in changing light are open. |
| NFR-009 | Controls shown | Pass | At start and in the window |
| NFR-010 | Readable code | Pass | Code review |
| NFR-011 | Comments | Pass | Code review |
| NFR-012 | Meaningful names | Pass | Scan for one-letter names, and code review |
| NFR-013 | No idle code | Pass | Scan for unused names, and code review |

## Before the hand-in

1. Measure what is still open, with docs/race-day.md: speed byte, delays, camera.
2. Measure the white board without a number, so that it can be built.
3. Record a pink board, and drive the races and the demo.
4. Write the testing strategy (line 9) and the results (line 12).
