# Plan

Every assignment item, requirement and work package, mapped to a step. This is the plan from the
beginning of the project, and all its steps are done. How the program is built today is in
[architecture.md](architecture.md), and the status of every item is in [acceptance.md](acceptance.md).

## 1. Steps

| Step | Result | Work packages |
|---|---|---|
| 0 | This plan and README.md | - |
| 1 | docs/simulation-review.md | WP-13 |
| 2 | Config file, simulator, frame handling, timing log | WP-03, WP-09 |
| 3 | Line detection and overlay | WP-04, WP-07 |
| 4 | Control loop in the simulator | WP-05, WP-06 |
| 5 | Run files, reports, benchmark, docs/training-mechanism.md | WP-08, WP-12 |
| 6 | Car link with dry run, docs/race-day.md, docs/acceptance.md | WP-02, WP-11 |
| 7 | docs/framework-results.md, from the race recordings | - |

Two work packages have no step of their own:

- **WP-01 (measure the car and boards):** done by the user. New values go into
  the config file whenever they arrive.
- **WP-10 (code quality):** applies to all code in steps 2 to 6.

## 2. Assignment items

The line numbers are those of `race assingment.txt`.

| Line | Item | Step | Where |
|---|---|---|---|
| 2 | Repository, problem and scope in the README | 0 | README.md. The repository is on GitHub. |
| 3 | SRS | Done | SRS.docx |
| 4 | Short review of related simulations | 1 | docs/simulation-review.md |
| 5 | Find or build the simulation | 1, 2 | Choice in the review, then src/simulator.py and src/track.py |
| 6 | Control loop framework for the simulation | 4 | src/controller.py, src/pipeline.py |
| 7 | Overlay with lane center, wheel and speed | 3 | src/overlay.py |
| 8 | Training mechanism and benchmark | 5 | docs/training-mechanism.md, src/benchmark.py |
| 9 | Testing strategy | 7 | docs/STP.md, with the test cases in docs/STD.md. The automated tests were written in steps 2 to 6. |
| 10 | Races, with everything recorded | 5, 6 | Recording in step 5, checklist in step 6. The user runs the races. |
| 11 | Recorded demo in class | 6, 7 | The team hands in the three recorded races in races/ as the demo |
| 12 | Conclusion with a description of the results | 7 | docs/framework-results.md |

## 3. Functional requirements

| ID | Requirement | Step | Main module |
|---|---|---|---|
| FR-001 | Video from the car | 6 | sources.py |
| FR-002 | Drive command, 16 bytes with a checksum | 6 | car_link.py |
| FR-003 | Repeated command at a fixed rate | 4 (loop), 6 (packets) | pipeline.py, car_link.py |
| FR-004 | Safe stop | 6 | car_link.py |
| FR-005 | Manual driving | 6 | manual.py |
| FR-006 | Screenshot | 6 | manual.py |
| FR-007 | Autonomous driving | 4 | controller.py |
| FR-008 | Staying on the track, same algorithm on every board | 4 | controller.py |
| FR-009 | Lines and board color | 3 | detection.py |
| FR-010 | Color rules | 3 | detection.py, config.py |
| FR-011 | Dash sizes | 3 | detection.py |
| FR-012 | Steering scale | 4 (scale), 6 (byte) | controller.py, car_link.py |
| FR-013 | Steering from the slope | 4 | planner.py |
| FR-014 | Left and right turns | 4 | controller.py, config.py |
| FR-015 | Recovery by the border lines | 4 | controller.py |
| FR-016 | Finishing a turn without the line | 4 | controller.py |
| FR-017 | Laps in one minute | 4 | laps.py |
| FR-018 | Changing speed | 4 | controller.py |
| FR-019 | Turn speed setting | 4 | config.py, main.py |
| FR-020 | Track memory | 4, last | laps.py |
| FR-021 | Yellow line | 3 | overlay.py |
| FR-022 | Green dot | 3 | overlay.py |
| FR-023 | Orange dot | 3 | detection.py, overlay.py |
| FR-024 | Blue dot | 3 | detection.py, overlay.py |
| FR-025 | Red dot and limit line | 3 | detection.py, overlay.py |
| FR-026 | Steering value on screen | 3 (drawing), 4 (live value) | overlay.py |
| FR-027 | Newest frame only | 2 | frames.py |
| FR-028 | Waiting for a new frame | 2 | frames.py |
| FR-029 | No control from old frames | 2 (age check), 4 (stop) | frames.py, controller.py |
| FR-030 | Separate stages | 2 | pipeline.py |
| FR-031 | Time stamps | 2 | recorder.py |
| FR-032 | Latency report | 2 (log), 5 (report) | reports.py |
| FR-033 | Line visibility | 5 | reports.py |
| FR-034 | Turns file | 5 | reports.py |
| FR-035 | Run recording, two videos | 5 | recorder.py |
| FR-036 | Simulated car and track | 2 | simulator.py |
| FR-037 | Tracks from the pictures | 2 | track.py |
| FR-038 | Lane center and speed on the video | 3 (drawing), 4 (live value) | overlay.py |
| FR-039 | Frame file | 5 | reports.py |
| FR-040 | Benchmark | 5 | benchmark.py |

## 4. Non-functional requirements

| ID | Requirement | Step | Where |
|---|---|---|---|
| NFR-001 | End-to-end latency | 2, reported in 5 | pipeline.py, reports.py |
| NFR-002 | Small buffers | 2, camera stream in 6 | frames.py |
| NFR-003 | Resolution and region of interest | 3 | detection.py |
| NFR-004 | Model precision and runtime | 6 | Not applicable while there is no model. Recorded in docs/acceptance.md. |
| NFR-005 | Video encoding | 6 | Needs the real stream, so the user has to check it |
| NFR-006 | Physical link | 6 | docs/acceptance.md |
| NFR-007 | Network transport | 6 | sources.py, car_link.py |
| NFR-008 | Lighting | 3 | detection.py |
| NFR-009 | Controls shown to the operator | 6 | manual.py |
| NFR-010 | Readable code | 2 to 6 | All modules |
| NFR-011 | Comments | 2 to 6 | All modules |
| NFR-012 | Meaningful names | 2 to 6 | All modules |
| NFR-013 | No idle code | 2 to 6 | All modules |

## 5. Design

| Module in src/ | Responsibility |
|---|---|
| config.py | All settings. Values that were not measured are marked TEMPORARY. |
| commands.py | The steering and speed command, and the steering scale |
| track.py | The boards in centimeters: dashes and both border lines |
| car_model.py | How the car moves, and an estimate of its motion from the commands and the camera |
| camera_motion.py | Measures turning and speed from the pictures of the car |
| simulator.py | Camera picture, check for crossing a border line, true lap count |
| frames.py | A frame, and the slot that holds the newest one |
| camera_model.py | Converts between pixels and points on the ground |
| detection.py | Finds the dashes, the border lines and the dots |
| overlay.py | Draws on the frame, decides nothing |
| controller.py | State, speed and recovery |
| local_map.py | Remembers the lines around the car for a short time |
| planner.py | Compares short drives and chooses the steering |
| laps.py | Lap count, list of turns, track memory |
| car_link.py | Conversion to bytes, packets, dry run |
| pipeline.py | Starts, connects and stops the threads |
| recorder.py | Records the original video |
| reports.py | CSV files, overlay video, line visibility, latency percentiles |
| video_files.py | Opens, checks and writes video files |
| benchmark.py | Repeatable measurements |
| sources.py | The camera stream of the car, and recorded videos |
| latency_test.py | Measures the delay of the video and of the commands |
| manual.py | Keyboard driving and screenshot |
| shutdown.py | Turns Ctrl+C into a request to stop |
| replay_window.py | The window with the upload button of the video mode |
| main.py | Command-line options |

Steering: for each frame, planner.py compares 243 short drives and uses the first choice
of the best one (README, "How it steers"). It replaced the formula of step 4, which could not
follow the narrow turns with the measured turning radii. The lecturer approved this
change of FR-013. The orange and the blue dot are still shown. They are found on a top view of the ground,
because perspective distorts slopes in the camera picture.

## 6. Threads

```
source -> [capture] -> newest frame -> [vision] -> newest detection -> [control] -> link
              |
              +-> recording queue -> [recorder]
```

- **Capture** stamps each frame and overwrites the previous one.
- **Vision** waits for a new frame and never processes the same one twice.
- **Control** sends every new decision at once and repeats the last command at a
  fixed rate. It checks the age of the frame, and stops the car when it is too old.
- **Recorder** gets every frame, so the frame CSV has one row for each frame of
  the original video. Its queue never feeds the control loop.
- **Benchmark** processes every frame in order in one thread, because dropped
  frames would make the results change between runs. Latency is measured in a
  separate run with threads.

## 7. Known limits

- The picture is tilted 2.5 degrees upward, which also fits video 17. Videos 7 and 8 fit a
  tilt of about 0.
- The old test videos show no pink board. The race on pink board 5 is in `races/`.
- The videos show the white board #1 (7, 8 and 17) and a printed play mat with
  white dashes on a dark road (12). In 7 and 8 the car drives counterclockwise.
- A recorded video can test detection, but not driving: the car in it does not
  react to our commands.
- Frames can be stamped only when they reach the computer. The delay inside the
  camera and over WiFi needs a separate measurement.
- Frame intervals in 7, 8 and 12 vary, so the time column of the CSV must come
  from the time of each frame and not from the average frame rate.

## 8. Decisions

Answered by the user on 25 December 2026.

| # | Question | Decision | Used in |
|---|---|---|---|
| 1 | Size of the white board without a number | 60 x 160 cm, measured on 27 December. The other three boards are 70 x 100 cm. | Step 2 |
| 2 | Does detection have to work on video 12 (white dashes on a dark road)? | No. Run on it and report the result only. It does not count toward the detection target. | Step 3 |
| 2b | Detection rate on our boards | Aim for 100%. The SRS minimum stays above 95% (FR-009). The measured rate is reported as it is. | Step 3 |
| 3 | May steering add a small correction toward the lane center? | Yes | Step 4 |
| 4 | What happens in a turn when no line at all is visible? | Continue the turn for a short limit, set in the config file, then stop. | Step 4 |
| 5 | What does "the left angle is wider" mean? | The turning radius to the left is larger. The user will supply the values later. | Step 4 |
| 6 | Where are screenshots saved? | output/ | Step 6 |

The white board without a number was traced from its picture with the measured size. The
lane widths written on the picture fit within 0.5 cm.
