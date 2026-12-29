# Software Test Plan (STP)

Plan for testing the simulator of Race Ex4. The test cases are in [STD.md](STD.md), and the
results are in [test-report.md](test-report.md).

## 1. Scope and objectives

| Tested | Where |
|---|---|
| Simulated car: movement, limits, start, shutdown | `src/simulator.py`, `src/car_model.py`, `src/commands.py` |
| Boards: size, lane, borders, leaving the lane | `src/track.py`, `src/tracks/` |
| Commands: `wheel` and `speed`, wrong values, floods | `src/commands.py`, `Simulator.send` |
| Delays, jitter, lost and old commands, video delay | `src/simulator.py`, `src/pipeline.py` |
| Files of a run: videos, CSV tables, summary | `src/recorder.py`, `src/reports.py`, `src/main.py` |
| Speed and memory on a computer without a graphics card | the whole program |

**Objectives:** find out whether the simulated car drives a full lap in under a minute inside the
lane, whether the simulator can be trusted and repeated, and whether the saved files tell the truth.

**Not tested here:** the real car, its WiFi link and its video stream. No test may send
anything to the car. `tests/conftest.py` blocks every address except the own computer.
Line detection, planner, manual driving and packets already have tests in `tests/`.

### Facts that the tests use

| Item | Value | Source |
|---|---|---|
| Units | cm, seconds, radians for headings. x runs along the long side, y points down. | `track.py`, `car_model.py` |
| Boards | 1, 2 and 4: 100 x 70 cm. White: 160 x 60 cm. | `config.py`, `tracks/` |
| Lap length | Board 1: 319 cm, 2: 312 cm, 4: 309 cm, white: 326 cm | measured by test |
| Lane width, between line middles | Board 1: 10.6 to 14.8, 2: 11.5 to 16.7, 4: 11.5 to 16.6, white: 11.0 to 22.4 cm | measured by test |
| Lines | 0.5 cm wide. The lane is left at the middle of the line. | `config.py`, `Track.contains` |
| Car | 6.8 x 3.0 cm, 4 cm between the axles, 3.2 cm over the rear wheels | `config.py` |
| `wheel` | 0 to 100, 50 is straight, one unit is 1.8 degrees. 55 is 9 degrees right. The wheels stop at 42.1 (14.1 degrees left) and 60.8 (19.5 degrees right). | `commands.py` |
| `speed` | 0 to 100, forward only. 20 is 33 cm/s, 100 is 95 cm/s, not linear. | `REAL_SPEEDS` |
| Turning radius at low speed | 16 cm left, 11.5 cm right, to the middle of the car | `config.py` |
| Physics step | At most 10 ms. The last step before each frame is shorter. | `Simulator.advance_to` |
| Frames | 30 per second, 640 x 360 | `config.py` |
| Delays | Video 125 ms, command 35 ms, both constant | `config.py` |
| Oldest usable frame | 0.3 s. After that the program sends stops. | `FRESHNESS_WINDOW` |
| Command repeat | 20 per second | `config.py` |
| Clock | `simulate` uses the real clock. Tests and `benchmark` use a controlled one. | `Simulator.__init__` |
| Files | `original.mp4`, `overlay.mp4`, `frames.csv` (`time, frame, wheel, speed`), `timing.csv`, `turns.csv`, `summary.txt`, `metadata.json` | `main.py` |

The test request names `camera.mp4`. The assignment gives no name, so the program keeps
`original.mp4`.

Leaving the lane counts as a failure of TC-RACE-001 only if all four wheels are outside. This is
less strict than FR-008 of the SRS, which allows two wheels for about a second.

## 2. Test strategy and levels

| Level | Aim | Marker |
|---|---|---|
| Unit | One function or class with a controlled clock | `unit` |
| Sanity | The simulator starts, drives, stops and closes | `unit` |
| Integration | Camera, detection, control, simulator and files together | `integration` |
| Stress and overflow | Floods, wrong payloads, several senders | `stress` |
| Performance and hardware limits | Frame rate, real-time factor, CPU, memory, busy computer | `hardware` |
| Long runs | Soak test and driving with faults | `slow`, left out by default |

- **Controlled clock first.** Only tests about real time, threads or saved runs use the real clock.
- **Faults are added in the link** between program and simulated car. The program does not know
  about them, as with a real fault. Changing `COMMAND_DELAY` would also tell the controller.
- **Failures stay visible.** No failing test is marked as expected.
- **No window opens.**

## 3. Test environment

| Item | Target | Used for the first report |
|---|---|---|
| Computer | Windows PC, CPU only, Intel Iris Xe class graphics | Linux cloud machine, 4 cores of an Intel Xeon at 2.1 GHz, no graphics card |
| Python | 3.8 or later, as the README asks | 3.13 |
| Packages | `opencv-python`, `numpy`, `pytest`, and `psutil` for two memory and CPU tests | OpenCV 5.1.0, NumPy 2.6.0 |

**Speed results from the cloud do not stand for the target computer.** The hardware tests have to
run once on the Windows PC.

```powershell
python -m pip install opencv-python numpy pytest psutil
python -m pytest                     # everything except the slow tests
python -m pytest -m slow             # the slow tests
python -m pytest -m hardware         # speed and memory
```

## 4. Entry and exit criteria

**Entry**

- All tests are collected without an error.
- The board files load, and `python src/main.py simulate --no-window --seconds 2` ends by itself.
- For hardware tests: no other heavy program runs, and the computer is plugged in.

**Exit**

- Every test case in the STD was run, or its skip has a reason.
- No open defect of severity 1 or 2.
- Every failed test case has a defect with a number in the report.
- The hardware tests passed on the target computer.

## 5. Pass and fail rules

- **Pass:** every parameter of the test case meets the expected result.
- **Fail:** at least one parameter does not. The test case then counts as failed as a whole.
- **Skip:** a tool or file is missing. A skip is never a pass.
- A test that changes its result without a change in the code is a defect, in the test or in the
  program. It is not repeated until it passes.

## 6. Defect severity

| Severity | Meaning | Example |
|---|---|---|
| 1 Critical | The car can drive without control, or all data of a run is lost | A stop is ignored |
| 2 High | A requirement is not met, or part of the data is lost | The car leaves the lane |
| 3 Medium | Wrong in some conditions, with a way around it | Video too fast on a slow computer |
| 4 Low | Name, text or comfort | Another file name |

## 7. Risks

| Risk | Likelihood | Impact | Answer |
|---|---|---|---|
| The simulator differs from the real car: no slipping, no stall at low speed | High | High | Results count for the simulator only. Compare with recordings of the car. |
| The car leaves the lane in tight turns | High | High | TC-RACE-001, TC-GEO-005 |
| The target computer is slower than the test computer | Medium | High | TC-HW-001 to 008 on the target, TC-LOG-007 |
| Another OpenCV version changes detection and driving | High | Medium | Fix the versions, run the tests after each update |
| Delay on the WiFi is longer or varies more than measured | Medium | High | TC-LAT-001 to 007, TC-SAFE-001 |
| A real-clock test fails because the computer is busy | Medium | Low | Wide limits, controlled clock where possible |
| A test reaches the real car | Low | High | `tests/conftest.py` blocks it |

## 8. Traceability

| Requirement | SRS | Test cases |
|---|---|---|
| A full lap in under 1 minute | FR-007, FR-017 | TC-UNIT-013, TC-RACE-001 |
| Without leaving the lane | FR-008 | TC-RACE-001, TC-GEO-003 to 010, TC-OFF-010, TC-LAT-007 |
| Simulated car and boards as measured | FR-036, FR-037 | TC-UNIT-005 to 007, TC-UNIT-011, TC-UNIT-012, TC-GEO-001 to 005, TC-OFF-004 to 008 |
| Steering scale of 0 to 100, different left and right | FR-012 | TC-UNIT-007 to 010, TC-OFF-001 to 003, TC-OFF-007 to 009 |
| Real-time control | FR-027 to FR-030, NFR-001 | TC-LAT-001 to 006, TC-STR-001 to 003, TC-STR-006 to 008, TC-HW-001 to 008 |
| Repeated command, lost packets | FR-003 | TC-LAT-005 |
| Safe stop, no control from old frames | FR-004, FR-029 | TC-LAT-002, TC-LAT-004, TC-SAFE-001 to 004, TC-UNIT-004 |
| Only valid commands | FR-012 | TC-UNIT-008 to 010, TC-STR-004, TC-STR-005 |
| Video of each run | FR-035 | TC-LOG-001, TC-LOG-002, TC-LOG-006, TC-LOG-007, TC-LOG-011, TC-LOG-013 |
| CSV with time, frame, wheel, speed | FR-039 | TC-LOG-002 to 009 |
| Metadata and summary | FR-032, FR-033, test request | TC-LOG-010, TC-LOG-012 |
| Repeatable results | FR-040 | TC-UNIT-001 to 003, TC-REP-001 to 003 |
| Documents match the tests | Test request | TC-DOC-001 |
