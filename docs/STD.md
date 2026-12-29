# Software Test Description (STD)

Test cases for the simulator and the video mode of Race Ex4. The plan behind them is in [STP.md](STP.md), and
the results are in [test-report.md](test-report.md).

- Each test case has exactly one test function. TC-DOC-001 checks this.
- The docstring of the function starts with the number of the test case.
- Lengths are in cm and times in seconds, unless another unit is given. Steering is 0 to 100
  with 50 in the middle, and one unit is 1.8 degrees. Speed is 0 to 100, and 20 is about 33 cm/s.
- Run one test case with `python -m pytest <path>`. A test marked `slow` needs `-m slow`.

| Category | Test cases |
|---|---|
| 1. Unit and sanity | TC-UNIT-001 to TC-UNIT-013 |
| 1. Unit and sanity (race requirement) | TC-RACE-001 |
| 2. Road dimensions and geometry | TC-GEO-001 to TC-GEO-010 |
| 3. Steering and speed offsets | TC-OFF-001 to TC-OFF-010 |
| 4. Delays and latency | TC-LAT-001 to TC-LAT-007 |
| 5. Command overflow and stress | TC-STR-001 to TC-STR-008 |
| 6. PC hardware limits | TC-HW-001 to TC-HW-008 |
| 7. Logging accuracy and integrity | TC-LOG-001 to TC-LOG-013 |
| 8. Edge cases: reproducibility | TC-REP-001 to TC-REP-003 |
| 8. Edge cases: fail-safe stop | TC-SAFE-001 to TC-SAFE-004 |
| 8. Edge cases: documents | TC-DOC-001 |
| 9. Video replay | TC-VID-001 to TC-VID-006 |

## 1. Unit and sanity

### TC-UNIT-001: A new simulator stands still, with empty counters and queues

- **Test ID**: TC-UNIT-001
- **Title**: A new simulator stands still, with empty counters and queues
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Show that a run starts from a known state.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Build a simulator.
  2. Read state, counters and command queue.
  3. Take one picture.
- **Expected Result**: Speed 0, finite position, no laps, no departures, empty queue, picture of 640 x 360 with 3 colors.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_clean_initialization` (markers: unit)

### TC-UNIT-002: Building the simulator again resets state and random numbers

- **Test ID**: TC-UNIT-002
- **Title**: Building the simulator again resets state and random numbers
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Show that a rebuild is a full reset. The simulator has no `reset()`.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Steering 60, speed 40, for 1 s
- **Step-by-Step Procedure**:
  1. Build a simulator, take a picture and drive.
  2. Build a second one.
  3. Compare its first picture with that of the first one.
- **Expected Result**: The state is back at the start and both first pictures are equal in every pixel.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_new_simulator_repeats_the_first_one` (markers: unit)

### TC-UNIT-003: Another noise seed changes the picture, and the old seed restores it

- **Test ID**: TC-UNIT-003
- **Title**: Another noise seed changes the picture, and the old seed restores it
- **Category**: 1. Unit and sanity
- **Priority**: Medium
- **Objective**: Show that the seed controls all noise.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: `NOISE_SEED` 1, 2, 1
- **Step-by-Step Procedure**:
  1. Take the first picture with each seed.
  2. Compare them.
- **Expected Result**: Seed 2 differs from seed 1. Seed 1 gives the same picture again.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_seed_controls_the_picture` (markers: unit)

### TC-UNIT-004: A running simulation ends quickly, without threads, and with a stop

- **Test ID**: TC-UNIT-004
- **Title**: A running simulation ends quickly, without threads, and with a stop
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Show that a run ends cleanly.
- **Preconditions**: Real clock, full pipeline.
- **Inputs/Parameters**: 0.5 s of driving
- **Step-by-Step Procedure**:
  1. Start the pipeline.
  2. Call `stop()`.
  3. Look at time, threads and the last command.
- **Expected Result**: Ends within 2 s, no thread is left, no error, the last command is a stop.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_graceful_shutdown` (markers: unit)

### TC-UNIT-005: Ten seconds of stop commands do not move the car at all

- **Test ID**: TC-UNIT-005
- **Title**: Ten seconds of stop commands do not move the car at all
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Find drift of a standing car.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Stop command each second, 10 s
- **Step-by-Step Procedure**:
  1. Send stop commands.
  2. Compare the state with the start.
- **Expected Result**: The state is exactly the same.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_idle_car_stays_in_place` (markers: unit)

### TC-UNIT-006: Neutral steering covers speed times time, along the heading

- **Test ID**: TC-UNIT-006
- **Title**: Neutral steering covers speed times time, along the heading
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Check straight driving against speed x time.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Steering 50, speed 20 (33 cm/s), heading 0.5 rad, 2 s
- **Step-by-Step Procedure**:
  1. Drive in steps of 10 ms.
  2. Compare with the calculation.
- **Expected Result**: Heading unchanged, position equal to the calculation.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_straight_kinematics` (markers: unit)

### TC-UNIT-007: Below 50 turns left and above 50 turns right, by the bicycle model

- **Test ID**: TC-UNIT-007
- **Title**: Below 50 turns left and above 50 turns right, by the bicycle model
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Check the sign and size of a turn.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Steering 45 and 55, speed 20, 0.5 s
- **Step-by-Step Procedure**:
  1. Drive.
  2. Compare direction and turned angle with the bicycle model.
- **Expected Result**: 45 turns left, 55 turns right, by 80 to 100 percent of the ideal angle.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_turn_kinematics` (markers: unit)

### TC-UNIT-008: Steering and speed are limited to 0 to 100. Reverse is impossible

- **Test ID**: TC-UNIT-008
- **Title**: Steering and speed are limited to 0 to 100. Reverse is impossible
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Check the limits of a command.
- **Preconditions**: None
- **Inputs/Parameters**: (-1, 20), (101, 20), (1e9, -1e9), (50, 250)
- **Step-by-Step Procedure**:
  1. Make each command.
  2. Read steering and speed.
- **Expected Result**: Values are clamped to 0 to 100. A negative speed becomes 0.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_out_of_range_commands_are_clamped` (markers: unit)

### TC-UNIT-009: A command with NaN cannot be made

- **Test ID**: TC-UNIT-009
- **Title**: A command with NaN cannot be made
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Keep NaN out of the physics.
- **Preconditions**: None
- **Inputs/Parameters**: NaN as steering, as speed, and as both
- **Step-by-Step Procedure**:
  1. Make each command.
- **Expected Result**: `ValueError` each time.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_nan_is_rejected` (markers: unit)

### TC-UNIT-010: An infinite speed is rejected, or at least does not drive the car

- **Test ID**: TC-UNIT-010
- **Title**: An infinite speed is rejected, or at least does not drive the car
- **Category**: 1. Unit and sanity
- **Priority**: Medium
- **Objective**: Keep an infinite speed from becoming full speed.
- **Preconditions**: None
- **Inputs/Parameters**: Steering 50, speed infinity
- **Step-by-Step Procedure**:
  1. Make the command.
- **Expected Result**: It is rejected, or its speed is 0.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_infinite_speed_is_not_full_speed` (markers: unit)

### TC-UNIT-011: State stays finite and physically possible for every step size

- **Test ID**: TC-UNIT-011
- **Title**: State stays finite and physically possible for every step size
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Show that the physics is stable for every time step.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Steps of 1, 10, 33, 100, 500 and 1000 ms, steering 0, 50 and 100, speed 100, 10 s
- **Step-by-Step Procedure**:
  1. Drive for 10 s with each pair.
  2. Check every state.
- **Expected Result**: All values finite, speed 0 to 95 cm/s, distance and turned angle within what is physically possible.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_time_steps_do_not_explode` (markers: unit)

### TC-UNIT-012: The same drive ends within 0.5 cm for every rate of calls

- **Test ID**: TC-UNIT-012
- **Title**: The same drive ends within 0.5 cm for every rate of calls
- **Category**: 1. Unit and sanity
- **Priority**: Medium
- **Objective**: Measure how much the result depends on how often the simulator is called.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 30, 60, 100 and 1000 calls per second against 500, steering 58, speed 40, 2 s
- **Step-by-Step Procedure**:
  1. Drive once at each rate.
  2. Compare the end positions.
- **Expected Result**: Less than 0.5 cm apart.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_result_hardly_depends_on_the_frame_schedule` (markers: unit)

### TC-UNIT-013: The lap length and the default turn speed allow a lap in a minute

- **Test ID**: TC-UNIT-013
- **Title**: The lap length and the default turn speed allow a lap in a minute
- **Category**: 1. Unit and sanity
- **Priority**: High
- **Objective**: Show that the geometry allows the required lap time.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: All boards, speed 20 less the loss in a full right turn
- **Step-by-Step Procedure**:
  1. Divide lap length by speed.
- **Expected Result**: Under 60 s on every board.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_loop_is_possible_in_a_minute` (markers: unit)

## 1. Unit and sanity (race requirement)

### TC-RACE-001: One full lap in a minute, with at most two wheels outside for a second

- **Test ID**: TC-RACE-001
- **Title**: One full lap in a minute, with at most two wheels outside for a second
- **Category**: 1. Unit and sanity (race requirement)
- **Priority**: Critical
- **Objective**: Check the main requirement of the assignment.
- **Preconditions**: Closed loop: simulated camera, real detector and controller, measured delays.
- **Inputs/Parameters**: All six boards, default speed 20
- **Step-by-Step Procedure**:
  1. Drive until one lap is done or 60 s are over.
  2. Count the wheels outside the lane in every frame.
- **Expected Result**: One lap in under 60 s. At most two wheels are outside at the same time, for at most 1 s (FR-008). Known limit: 3 wheels in the left half turn of board 1.
- **Automation Status**: Automated, `tests/test_sanity_unit.py::test_autonomous_lap_inside_the_lane` (markers: integration, unit)

## 2. Road dimensions and geometry

### TC-GEO-001: Boards have the written size, and a lap is about 2.7 to 3.3 m

- **Test ID**: TC-GEO-001
- **Title**: Boards have the written size, and a lap is about 2.7 to 3.3 m
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the board sizes.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Boards 1, 2, 4, 5, printed (100 x 70 cm) and white (160 x 60 cm)
- **Step-by-Step Procedure**:
  1. Load the board.
  2. Read size and lap length.
- **Expected Result**: Size as written, lap length 260 to 330 cm.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_board_size_and_lap_length` (markers: unit)

### TC-GEO-002: All three lines are finite, on the board and ordered clockwise

- **Test ID**: TC-GEO-002
- **Title**: All three lines are finite, on the board and ordered clockwise
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the line coordinates.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Dashed line, inner and outer border of each board
- **Step-by-Step Procedure**:
  1. Check that values are finite and on the board.
  2. Calculate the oriented area.
- **Expected Result**: All points on the board, all lines clockwise.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_lines_are_valid_and_clockwise` (markers: unit)

### TC-GEO-003: The lane is 10 to 23 cm wide everywhere, between the line middles

- **Test ID**: TC-GEO-003
- **Title**: The lane is 10 to 23 cm wide everywhere, between the line middles
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the lane width.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: A point for each cm of the lap
- **Step-by-Step Procedure**:
  1. Add the distances from the dashed line to both borders.
- **Expected Result**: 10 to 23 cm everywhere, between the middles of the lines.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_lane_width` (markers: unit)

### TC-GEO-004: On the dashed line, each side has at least 2 cm between wheel and border

- **Test ID**: TC-GEO-004
- **Title**: On the dashed line, each side has at least 2 cm between wheel and border
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check that the car fits.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Largest car width 3.2 cm (rear wheels)
- **Step-by-Step Procedure**:
  1. Take the distance from the dashed line to each border.
  2. Subtract half the car width.
- **Expected Result**: At least 2 cm free on each side.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_car_fits_in_the_lane` (markers: unit)

### TC-GEO-005: The dashed line closes after 360 degrees and never bends below 7 cm

- **Test ID**: TC-GEO-005
- **Title**: The dashed line closes after 360 degrees and never bends below 7 cm
- **Category**: 2. Road dimensions and geometry
- **Priority**: Medium
- **Objective**: Check the curvature of the dashed line.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Window of 12 cm
- **Step-by-Step Procedure**:
  1. Add up all changes of direction.
  2. Find the tightest bend.
- **Expected Result**: 360 degrees in total, no radius below 7 cm. The car itself needs 11.3 cm to the right and 15.9 cm to the left.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_curvature_is_bounded` (markers: unit)

### TC-GEO-006: The dashed line is in the lane. Points 1 cm beyond a border are not

- **Test ID**: TC-GEO-006
- **Title**: The dashed line is in the lane. Points 1 cm beyond a border are not
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the lane test on both sides of the lane.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Points on the dashed line, and points 1 cm beyond each border
- **Step-by-Step Procedure**:
  1. Call `Track.contains` for each point.
- **Expected Result**: True on the dashed line, false beyond a border.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_inside_and_outside_are_told_apart` (markers: unit)

### TC-GEO-007: The lane counts as left when a wheel edge passes the middle of the line

- **Test ID**: TC-GEO-007
- **Title**: The lane counts as left when a wheel edge passes the middle of the line
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check where a departure begins.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Sideways offsets of 0 to 9 cm in steps of 0.02 cm, to both sides
- **Step-by-Step Procedure**:
  1. Move the car sideways until it counts as outside.
  2. Measure the wheel edge against the border.
- **Expected Result**: The wheel edge is at most 0.03 cm past the middle of the line.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_departure_is_found_at_the_border` (markers: unit)

### TC-GEO-008: Two trips over the border are two departures, whatever their length

- **Test ID**: TC-GEO-008
- **Title**: Two trips over the border are two departures, whatever their length
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the departure counter.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: States: inside, outside, outside, inside, outside
- **Step-by-Step Procedure**:
  1. Place the car in each state for 0.1 s.
  2. Read the counter.
- **Expected Result**: 2 departures.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_every_departure_is_counted_once` (markers: unit)

### TC-GEO-009: Straight ahead off the board is one departure, and never a lap

- **Test ID**: TC-GEO-009
- **Title**: Straight ahead off the board is one departure, and never a lap
- **Category**: 2. Road dimensions and geometry
- **Priority**: Medium
- **Objective**: Check a car that leaves the board. The simulator has no wall there.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Steering 50, speed 60, 5 s
- **Step-by-Step Procedure**:
  1. Drive straight ahead off the board.
- **Expected Result**: Counted as outside, at least 1 departure, 0 laps.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_car_that_drives_off_the_board_gets_no_lap` (markers: unit)

### TC-GEO-010: The car starts on the dashed line, along it and with all wheels inside

- **Test ID**: TC-GEO-010
- **Title**: The car starts on the dashed line, along it and with all wheels inside
- **Category**: 2. Road dimensions and geometry
- **Priority**: High
- **Objective**: Check the starting position.
- **Preconditions**: The geometry file of the board is in `src/tracks/`.
- **Inputs/Parameters**: Start at 0, 25 and 50 percent of the lap, and 10 cm beyond a full lap
- **Step-by-Step Procedure**:
  1. Build a simulator at each start.
  2. Compare position and heading with the dashed line.
- **Expected Result**: On the line, along it, all wheels inside.
- **Automation Status**: Automated, `tests/test_road_geometry.py::test_spawn_is_on_the_line_and_aligned` (markers: unit)

## 3. Steering and speed offsets

### TC-OFF-001: With steering 50 the car stays exactly on a straight line for 10 s

- **Test ID**: TC-OFF-001
- **Title**: With steering 50 the car stays exactly on a straight line for 10 s
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Show that neutral steering has no drift.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Steering 50, speed 20, 10 s
- **Step-by-Step Procedure**:
  1. Drive.
  2. Read the largest sideways distance.
- **Expected Result**: Exactly 0.
- **Automation Status**: Automated, `tests/test_offsets.py::test_neutral_steering_does_not_drift` (markers: unit)

### TC-OFF-002: A constant steering bias gives the arc of the bicycle model

- **Test ID**: TC-OFF-002
- **Title**: A constant steering bias gives the arc of the bicycle model
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check a constant steering bias.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Bias of -5, -2, -1, 1, 2 and 5 units
- **Step-by-Step Procedure**:
  1. Add the bias in the link.
  2. Send steering 50 for 2 s.
  3. Compare turned angle and distance with the model.
- **Expected Result**: Turns to the side of the bias, within 5 percent of the arc of the model.
- **Automation Status**: Automated, `tests/test_offsets.py::test_constant_bias_turns_the_car_by_the_model` (markers: unit)

### TC-OFF-003: Random steering errors around zero bend a 1 m run by less than 10 cm

- **Test ID**: TC-OFF-003
- **Title**: Random steering errors around zero bend a 1 m run by less than 10 cm
- **Category**: 3. Steering and speed offsets
- **Priority**: Medium
- **Objective**: Check random steering errors.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Normal errors, mean 0, deviation 2 units, seeds 0 to 4, 3 s
- **Step-by-Step Procedure**:
  1. Drive with each seed.
  2. Drive again with the same seed.
- **Expected Result**: Less than 10 cm sideways in about 1 m, and the same path again.
- **Automation Status**: Automated, `tests/test_offsets.py::test_random_bias_without_a_mean_stays_small` (markers: unit)

### TC-OFF-004: A slower or faster car settles at the scaled speed

- **Test ID**: TC-OFF-004
- **Title**: A slower or faster car settles at the scaled speed
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check a car that is slower or faster than measured.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Factor 0.5, 0.8, 1.0, 1.2 and 1.5
- **Step-by-Step Procedure**:
  1. Drive for 5 s from standstill.
  2. Read the speed.
- **Expected Result**: 33 cm/s times the factor.
- **Automation Status**: Automated, `tests/test_offsets.py::test_speed_error_scales_the_real_speed` (markers: unit)

### TC-OFF-005: More speed command never means less speed. 20 gives 33 and 100 gives 95

- **Test ID**: TC-OFF-005
- **Title**: More speed command never means less speed. 20 gives 33 and 100 gives 95
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check the speed table.
- **Preconditions**: None
- **Inputs/Parameters**: 401 commands from 0 to 100
- **Step-by-Step Procedure**:
  1. Convert each command to cm/s.
- **Expected Result**: Always rising. 0 gives 0, 20 gives 33, 100 gives 95 cm/s.
- **Automation Status**: Automated, `tests/test_offsets.py::test_speed_table_is_monotonic_and_matches_the_measurements` (markers: unit)

### TC-OFF-006: Records that low commands move the simulated car, in proportion

- **Test ID**: TC-OFF-006
- **Title**: Records that low commands move the simulated car, in proportion
- **Category**: 3. Steering and speed offsets
- **Priority**: Medium
- **Objective**: Record that the simulator has no dead zone.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Speed 1, 5, 10 and 14
- **Step-by-Step Procedure**:
  1. Drive for 3 s.
  2. Read the speed.
- **Expected Result**: The car moves at 1.13 cm/s for each unit. The real motor almost stalls at 15. See the limitations in the report.
- **Automation Status**: Automated, `tests/test_offsets.py::test_simulator_has_no_stall_at_low_speed` (markers: unit)

### TC-OFF-007: Full left is wider than full right. A small angle is within 10 percent

- **Test ID**: TC-OFF-007
- **Title**: Full left is wider than full right. A small angle is within 10 percent
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check the difference between left and right.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: 5 and 50 units to each side, speed 20, 1 s
- **Step-by-Step Procedure**:
  1. Drive to the left and to the right.
  2. Compare the turned angles.
- **Expected Result**: At 5 units within 10 percent. At full steering the ratio of the measured radii, within 3 percent.
- **Automation Status**: Automated, `tests/test_offsets.py::test_left_and_right_differ_as_measured` (markers: unit)

### TC-OFF-008: Below 42.1 and above 60.8 more steering changes nothing

- **Test ID**: TC-OFF-008
- **Title**: Below 42.1 and above 60.8 more steering changes nothing
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check the limits of the wheels.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: 42 and 25 against 0. 61 and 75 against 100.
- **Step-by-Step Procedure**:
  1. Compare wheel angle and path.
- **Expected Result**: Equal. The limits are 14.1 degrees left and 19.5 degrees right.
- **Automation Status**: Automated, `tests/test_offsets.py::test_wheels_saturate_beyond_their_reach` (markers: unit)

### TC-OFF-009: Steering and speed errors together give the arc of the model over 3 s

- **Test ID**: TC-OFF-009
- **Title**: Steering and speed errors together give the arc of the model over 3 s
- **Category**: 3. Steering and speed offsets
- **Priority**: Medium
- **Objective**: Check both errors together on a long run.
- **Preconditions**: None. The car model is called directly.
- **Inputs/Parameters**: Bias 0.5 and -1, speed factor 0.8 and 1.2, 3 s
- **Step-by-Step Procedure**:
  1. Drive with steering 50 plus the bias.
  2. Compare the sideways drift with the arc.
- **Expected Result**: Within 3 percent.
- **Automation Status**: Automated, `tests/test_offsets.py::test_combined_offset_drift_on_a_long_straight` (markers: unit)

### TC-OFF-010: The program still drives a clean lap on the long white board

- **Test ID**: TC-OFF-010
- **Title**: The program still drives a clean lap on the long white board
- **Category**: 3. Steering and speed offsets
- **Priority**: High
- **Objective**: Check that the camera loop corrects unknown errors.
- **Preconditions**: The long white board, closed loop with the real detector and controller. The fault is added in the link, so the program does not know about it.
- **Inputs/Parameters**: Bias -1 and 1 unit, speed factor 0.8 and 1.2
- **Step-by-Step Procedure**:
  1. Drive one lap.
  2. Count departures.
- **Expected Result**: Full lap in 60 s without a departure.
- **Automation Status**: Automated, `tests/test_offsets.py::test_controller_corrects_offsets_it_does_not_know` (markers: integration, slow, unit)

## 4. Delays and latency

### TC-LAT-001: A command acts after its delay, at most two physics steps later

- **Test ID**: TC-LAT-001
- **Title**: A command acts after its delay, at most two physics steps later
- **Category**: 4. Delays and latency
- **Priority**: High
- **Objective**: Check the delay of commands.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 0, 50, 150, 300, 500 and 1000 ms
- **Step-by-Step Procedure**:
  1. Send a drive command.
  2. Advance by 10 ms until the car moves.
- **Expected Result**: It moves after the delay, at most 2 steps later.
- **Automation Status**: Automated, `tests/test_delays.py::test_fixed_delay_is_exact` (markers: unit)

### TC-LAT-002: Frames older than 0.3 s never drive the car. Newer ones do

- **Test ID**: TC-LAT-002
- **Title**: Frames older than 0.3 s never drive the car. Newer ones do
- **Category**: 4. Delays and latency
- **Priority**: Critical
- **Objective**: Check that old frames never drive the car.
- **Preconditions**: Real clock, full pipeline.
- **Inputs/Parameters**: Video delay of 0, 50, 150, 400 and 600 ms
- **Step-by-Step Procedure**:
  1. Run for 0.8 s plus the delay.
  2. Look at every command that was sent.
- **Expected Result**: It drives up to 150 ms. At 400 and 600 ms only stops are sent.
- **Automation Status**: Automated, `tests/test_delays.py::test_video_delay_against_the_freshness_window` (markers: integration)

### TC-LAT-003: With a varying delay every command is used, in the order of sending

- **Test ID**: TC-LAT-003
- **Title**: With a varying delay every command is used, in the order of sending
- **Category**: 4. Delays and latency
- **Priority**: Medium
- **Objective**: Check a varying delay.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Uniform 0 to 200 ms, and normal 100 ms with deviation 40 ms, seed 7, 100 commands
- **Step-by-Step Procedure**:
  1. Send 20 commands per second.
  2. Note which command moves the car.
- **Expected Result**: Order of sending kept, last command in force, queue empty, state finite.
- **Automation Status**: Automated, `tests/test_delays.py::test_jitter_loses_no_command_and_keeps_the_order` (markers: unit)

### TC-LAT-004: The newest command stays in force after an older one arrives later

- **Test ID**: TC-LAT-004
- **Title**: The newest command stays in force after an older one arrives later
- **Category**: 4. Delays and latency
- **Priority**: High
- **Objective**: Check commands that arrive in the wrong order.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Full speed with 500 ms extra delay, then a stop without extra delay
- **Step-by-Step Procedure**:
  1. Send both.
  2. Advance to 2 s.
- **Expected Result**: The stop is in force at the end.
- **Automation Status**: Automated, `tests/test_delays.py::test_old_command_that_arrives_late_does_not_win` (markers: unit)

### TC-LAT-005: At 20 repeats per second, lost packets delay a drive by under 0.5 s

- **Test ID**: TC-LAT-005
- **Title**: At 20 repeats per second, lost packets delay a drive by under 0.5 s
- **Category**: 4. Delays and latency
- **Priority**: High
- **Objective**: Check lost packets.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 10, 30 and 50 percent loss, seed 3, 20 repeats per second, 2 s
- **Step-by-Step Procedure**:
  1. Drive with and without loss.
  2. Compare the end states.
- **Expected Result**: At most 0.5 s of driving apart, speeds within 5 percent.
- **Automation Status**: Automated, `tests/test_delays.py::test_lost_commands_are_covered_by_the_repeats` (markers: unit)

### TC-LAT-006: While commands wait, the physics goes on in steps of at most 10 ms

- **Test ID**: TC-LAT-006
- **Title**: While commands wait, the physics goes on in steps of at most 10 ms
- **Category**: 4. Delays and latency
- **Priority**: High
- **Objective**: Check that waiting commands do not disturb the physics.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: Extra delay of 0, 0.5 and 2 s
- **Step-by-Step Procedure**:
  1. Advance 30 frames.
  2. Note every physics step.
- **Expected Result**: Steps add up to 1 s, none is longer than 10 ms, 120 to 150 steps.
- **Automation Status**: Automated, `tests/test_delays.py::test_physics_steps_do_not_depend_on_the_command_delay` (markers: unit)

### TC-LAT-007: A clean lap on the long white board with up to 150 ms of extra delay

- **Test ID**: TC-LAT-007
- **Title**: A clean lap on the long white board with up to 150 ms of extra delay
- **Category**: 4. Delays and latency
- **Priority**: High
- **Objective**: Find out how much unknown delay the driving stands.
- **Preconditions**: The long white board, closed loop with the real detector and controller. The fault is added in the link, so the program does not know about it.
- **Inputs/Parameters**: 0, 50, 100 and 150 ms more than the program expects
- **Step-by-Step Procedure**:
  1. Drive one lap.
  2. Count departures.
- **Expected Result**: Full lap in 60 s without a departure.
- **Automation Status**: Automated, `tests/test_delays.py::test_controller_tolerates_unknown_delay` (markers: integration, slow)

## 5. Command overflow and stress

### TC-STR-001: Up to 5000 commands per second are all handled, and the last one wins

- **Test ID**: TC-STR-001
- **Title**: Up to 5000 commands per second are all handled, and the last one wins
- **Category**: 5. Command overflow and stress
- **Priority**: High
- **Objective**: Check a flood of commands.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 100, 1000 and 5000 commands per second, 2 s
- **Step-by-Step Procedure**:
  1. Flood while frames are taken at 30 per second.
  2. Send a last command.
- **Expected Result**: Queue stays as long as delay plus frame time allows, and is empty at the end. The last command is in force.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_flood_of_commands` (markers: stress)

### TC-STR-002: 100,000 waiting commands are used up in one step, in under a second

- **Test ID**: TC-STR-002
- **Title**: 100,000 waiting commands are used up in one step, in under a second
- **Category**: 5. Command overflow and stress
- **Priority**: Medium
- **Objective**: Check a backlog after a stall.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 100,000 commands, then a stop
- **Step-by-Step Procedure**:
  1. Send without advancing.
  2. Advance by 0.1 s.
- **Expected Result**: Used up in under 1 s, the car stands.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_backlog_after_a_stall_is_worked_off` (markers: stress)

### TC-STR-003: 20,000 commands in 4 s of driving keep less than 1 MB of memory

- **Test ID**: TC-STR-003
- **Title**: 20,000 commands in 4 s of driving keep less than 1 MB of memory
- **Category**: 5. Command overflow and stress
- **Priority**: High
- **Objective**: Find a memory leak under load.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 5000 commands per second, 4 s
- **Step-by-Step Procedure**:
  1. Measure memory before and after with `tracemalloc`.
- **Expected Result**: Growth under 1 MB.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_flood_leaves_no_memory_behind` (markers: stress)

### TC-STR-004: Missing values and wrong types cannot become a command

- **Test ID**: TC-STR-004
- **Title**: Missing values and wrong types cannot become a command
- **Category**: 5. Command overflow and stress
- **Priority**: High
- **Objective**: Check wrong values for a command.
- **Preconditions**: None
- **Inputs/Parameters**: No value, one value, text, None, list, dict, bytes
- **Step-by-Step Procedure**:
  1. Make a command with each payload.
- **Expected Result**: `TypeError` or `ValueError`.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_malformed_values_make_no_command` (markers: stress)

### TC-STR-005: A wrong object is refused by send, and does not break the physics later

- **Test ID**: TC-STR-005
- **Title**: A wrong object is refused by send, and does not break the physics later
- **Category**: 5. Command overflow and stress
- **Priority**: Medium
- **Objective**: Check wrong objects at the entrance of the simulator.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: None, text, tuple, dict
- **Step-by-Step Procedure**:
  1. Send a good command, then the wrong object.
  2. Advance by 0.5 s if it was accepted.
- **Expected Result**: `send` refuses it. The physics never crashes later.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_simulator_refuses_what_is_no_command` (markers: stress)

### TC-STR-006: Alternating full steering keeps the state finite and the car on course

- **Test ID**: TC-STR-006
- **Title**: Alternating full steering keeps the state finite and the car on course
- **Category**: 5. Command overflow and stress
- **Priority**: Medium
- **Objective**: Check sudden steering changes.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 0 and 100 in turn, 30 and 1000 per second, 3 s
- **Step-by-Step Procedure**:
  1. Flood.
  2. Check the state.
- **Expected Result**: Finite, and turned no more than a constant full turn.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_full_left_and_full_right_in_turn` (markers: stress)

### TC-STR-007: Alternating 0 and 100 keeps the speed between 0 and 95 cm/s

- **Test ID**: TC-STR-007
- **Title**: Alternating 0 and 100 keeps the speed between 0 and 95 cm/s
- **Category**: 5. Command overflow and stress
- **Priority**: Medium
- **Objective**: Check sudden speed changes.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 0 and 100 in turn, 30 and 1000 per second, 3 s
- **Step-by-Step Procedure**:
  1. Flood.
  2. Note the speed at each frame.
- **Expected Result**: Always 0 to 95 cm/s.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_stop_and_full_speed_in_turn` (markers: stress)

### TC-STR-008: Four threads send without a pause, and frames still arrive in order

- **Test ID**: TC-STR-008
- **Title**: Four threads send without a pause, and frames still arrive in order
- **Category**: 5. Command overflow and stress
- **Priority**: High
- **Objective**: Check several senders at once.
- **Preconditions**: Real clock.
- **Inputs/Parameters**: 4 threads, each up to 2000 commands per second
- **Step-by-Step Procedure**:
  1. Read 20 frames while the threads send.
  2. Stop them and advance by 1 s.
- **Expected Result**: No error, frames 1 to 20 in order, queue empty.
- **Automation Status**: Automated, `tests/test_stress_overflow.py::test_many_threads_send_while_the_car_drives` (markers: stress)

## 6. PC hardware limits

### TC-HW-001: Without a window the simulator runs at least 1.5 times faster than reality

- **Test ID**: TC-HW-001
- **Title**: Without a window the simulator runs at least 1.5 times faster than reality
- **Category**: 6. PC hardware limits
- **Priority**: High
- **Objective**: Measure the real-time factor without a window.
- **Preconditions**: Real clock. No other heavy program runs.
- **Inputs/Parameters**: 5 s simulated, one picture per frame
- **Step-by-Step Procedure**:
  1. Run as fast as possible.
  2. Divide simulated by real time.
- **Expected Result**: At least 1.5.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_real_time_factor` (markers: hardware)

### TC-HW-002: Frames come at 30 per second, within 5 percent, over 3 seconds

- **Test ID**: TC-HW-002
- **Title**: Frames come at 30 per second, within 5 percent, over 3 seconds
- **Category**: 6. PC hardware limits
- **Priority**: High
- **Objective**: Check the frame rate.
- **Preconditions**: Real clock. No other heavy program runs.
- **Inputs/Parameters**: 91 frames
- **Step-by-Step Procedure**:
  1. Read the frames.
  2. Divide by the time.
- **Expected Result**: 30 per second, within 5 percent.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_frame_rate_in_real_time` (markers: hardware)

### TC-HW-003: Ten new simulators, each driven for a second, keep less than 1 MB

- **Test ID**: TC-HW-003
- **Title**: Ten new simulators, each driven for a second, keep less than 1 MB
- **Category**: 6. PC hardware limits
- **Priority**: Medium
- **Objective**: Find a leak over resets.
- **Preconditions**: None
- **Inputs/Parameters**: 10 simulators, 1 s of driving each
- **Step-by-Step Procedure**:
  1. Measure memory before and after with `tracemalloc`.
- **Expected Result**: Growth under 1 MB.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_repeated_resets_leak_nothing` (markers: hardware)

### TC-HW-004: The kept results of a 60 s race stay below 250 MB

- **Test ID**: TC-HW-004
- **Title**: The kept results of a 60 s race stay below 250 MB
- **Category**: 6. PC hardware limits
- **Priority**: Medium
- **Objective**: Measure the memory that a run keeps for each frame.
- **Preconditions**: None
- **Inputs/Parameters**: 30 pictures
- **Step-by-Step Procedure**:
  1. Keep the detections, as the pipeline does.
  2. Scale to 60 s at 30 frames per second.
- **Expected Result**: Under 250 MB for a race.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_memory_kept_for_each_frame` (markers: hardware)

### TC-HW-005: With 60 ms for each picture the rate drops, frames stay fresh, and it recovers

- **Test ID**: TC-HW-005
- **Title**: With 60 ms for each picture the rate drops, frames stay fresh, and it recovers
- **Category**: 6. PC hardware limits
- **Priority**: High
- **Objective**: Check slow pictures.
- **Preconditions**: Real clock. No other heavy program runs.
- **Inputs/Parameters**: 60 ms more for each of the first pictures
- **Step-by-Step Procedure**:
  1. Read 15 slow frames, then 35 normal ones.
- **Expected Result**: Lower rate, at most 6 frames on the way, none older than 0.3 s, then 30 per second again.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_slow_pictures_do_not_pile_up` (markers: hardware)

### TC-HW-006: With every CPU core busy, frames stay in order and do not get older

- **Test ID**: TC-HW-006
- **Title**: With every CPU core busy, frames stay in order and do not get older
- **Category**: 6. PC hardware limits
- **Priority**: High
- **Objective**: Check a busy computer.
- **Preconditions**: Real clock. No other heavy program runs.
- **Inputs/Parameters**: One endless loop for each CPU core
- **Step-by-Step Procedure**:
  1. Read 60 frames under load.
  2. Compare frame ages at the beginning and the end.
- **Expected Result**: In order, at least 10 per second, ages do not grow by 50 ms.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_other_programs_that_use_the_cpu` (markers: hardware)

### TC-HW-007: Simulator, detection and control in real time need less than 2 cores

- **Test ID**: TC-HW-007
- **Title**: Simulator, detection and control in real time need less than 2 cores
- **Category**: 6. PC hardware limits
- **Priority**: Medium
- **Objective**: Measure the CPU use.
- **Preconditions**: `psutil` is installed, or the test is skipped. Real clock. No other heavy program runs.
- **Inputs/Parameters**: 10 s of autonomous driving
- **Step-by-Step Procedure**:
  1. Read the CPU use of the process every 2 s.
  2. Take the median of the five readings.
- **Expected Result**: Under 200 percent of one core.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_cpu_use_of_the_whole_program` (markers: hardware)

### TC-HW-008: A minute of driving keeps the frame rate, and memory stays below 400 MB more

- **Test ID**: TC-HW-008
- **Title**: A minute of driving keeps the frame rate, and memory stays below 400 MB more
- **Category**: 6. PC hardware limits
- **Priority**: Medium
- **Objective**: Soak test.
- **Preconditions**: `psutil` is installed, or the test is skipped. Real clock. No other heavy program runs.
- **Inputs/Parameters**: 60 s of autonomous driving
- **Step-by-Step Procedure**:
  1. Compare process memory before and after.
  2. Count frames.
- **Expected Result**: At least 95 percent of 1800 frames, growth under 400 MB.
- **Automation Status**: Automated, `tests/test_hardware_limits.py::test_one_minute_in_real_time` (markers: hardware, slow)

## 7. Logging accuracy and integrity

### TC-LOG-001: A run saves two playable videos, three tables, a summary and settings

- **Test ID**: TC-LOG-001
- **Title**: A run saves two playable videos, three tables, a summary and settings
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Critical
- **Objective**: Check that a run leaves all its files.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. List the files.
  2. Read a frame of each video.
- **Expected Result**: `original.mp4`, `overlay.mp4`, `frames.csv`, `timing.csv`, `turns.csv`, `summary.txt`, `metadata.json`. Videos are 640 x 360.
- **Automation Status**: Automated, `tests/test_logging.py::test_run_saves_valid_files` (markers: integration)

### TC-LOG-002: frames.csv has one row for each frame of both videos

- **Test ID**: TC-LOG-002
- **Title**: frames.csv has one row for each frame of both videos
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Critical
- **Objective**: Compare rows and video frames.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Count the rows and the frames of both videos.
- **Expected Result**: Three equal numbers.
- **Automation Status**: Automated, `tests/test_logging.py::test_rows_match_the_video_frames` (markers: integration)

### TC-LOG-003: The columns are time, frame, wheel, speed, with numbers from 0 to 100

- **Test ID**: TC-LOG-003
- **Title**: The columns are time, frame, wheel, speed, with numbers from 0 to 100
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Check the format of the table.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Read the header and every value.
- **Expected Result**: `time, frame, wheel, speed`. Wheel and speed from 0 to 100.
- **Automation Status**: Automated, `tests/test_logging.py::test_table_format` (markers: integration)

### TC-LOG-004: Times start at 0 and increase, and no frame number is missing

- **Test ID**: TC-LOG-004
- **Title**: Times start at 0 and increase, and no frame number is missing
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Check the times and frame numbers.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Read both columns.
- **Expected Result**: Times start at 0 and rise. Numbers have no gap.
- **Automation Status**: Automated, `tests/test_logging.py::test_times_increase_without_gaps` (markers: integration)

### TC-LOG-005: 1000 command changes per second do not damage or misplace a row

- **Test ID**: TC-LOG-005
- **Title**: 1000 command changes per second do not damage or misplace a row
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Check the table under many commands.
- **Preconditions**: None. The report functions are called directly.
- **Inputs/Parameters**: 300 frames, 11,000 command changes at 1000 per second
- **Step-by-Step Procedure**:
  1. Write the table.
  2. Look up the command in force for each frame.
- **Expected Result**: 300 rows, each with the right command.
- **Automation Status**: Automated, `tests/test_logging.py::test_table_is_complete_with_many_commands` (markers: integration, stress)

### TC-LOG-006: At normal load, table and video differ by less than 0.15 s at the end

- **Test ID**: TC-LOG-006
- **Title**: At normal load, table and video differ by less than 0.15 s at the end
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Compare table time with video time.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Compare the last time with frames divided by frame rate.
- **Expected Result**: 30 frames per second, difference under 0.15 s.
- **Automation Status**: Automated, `tests/test_logging.py::test_table_and_video_last_equally_long` (markers: integration)

### TC-LOG-007: With 60 ms for each picture, the video still plays at the true speed

- **Test ID**: TC-LOG-007
- **Title**: With 60 ms for each picture, the video still plays at the true speed
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: The same on a slow computer.
- **Preconditions**: A run of its own, 2.5 s.
- **Inputs/Parameters**: 60 ms more for each picture
- **Step-by-Step Procedure**:
  1. Compare driven time with playing time.
- **Expected Result**: Difference under 0.15 s.
- **Automation Status**: Automated, `tests/test_logging.py::test_table_and_video_agree_on_a_slow_computer` (markers: hardware, integration)

### TC-LOG-008: Wheel and speed of each used frame equal the command the simulator got

- **Test ID**: TC-LOG-008
- **Title**: Wheel and speed of each used frame equal the command the simulator got
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Critical
- **Objective**: Compare the table with the commands sent.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Take the frames that led to a command, from `timing.csv`.
  2. Compare with what the simulator received.
- **Expected Result**: All equal, in the same order.
- **Automation Status**: Automated, `tests/test_logging.py::test_table_has_the_commands_that_were_sent` (markers: integration)

### TC-LOG-009: Replaying the sent commands at the same times leads to the same state

- **Test ID**: TC-LOG-009
- **Title**: Replaying the sent commands at the same times leads to the same state
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Compare sent commands with the final state.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Give the noted commands to a new simulator.
  2. Advance it to the same frame times.
  3. Compare the end states.
- **Expected Result**: Equal in every bit.
- **Automation Status**: Automated, `tests/test_logging.py::test_sent_commands_explain_the_final_position` (markers: integration)

### TC-LOG-010: The counts in summary.txt equal the rows of the tables

- **Test ID**: TC-LOG-010
- **Title**: The counts in summary.txt equal the rows of the tables
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Medium
- **Objective**: Compare the summary with the tables.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Compare frames, processed frames, turns and departures.
- **Expected Result**: All equal, and no error.
- **Automation Status**: Automated, `tests/test_logging.py::test_summary_agrees_with_the_tables` (markers: integration)

### TC-LOG-011: The camera video is called original.mp4, as README.md says

- **Test ID**: TC-LOG-011
- **Title**: The camera video is called original.mp4, as README.md says
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Low
- **Objective**: Check the file name. The assignment asks for the original video, without a name.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. List the videos.
- **Expected Result**: `original.mp4` and `overlay.mp4`.
- **Automation Status**: Automated, `tests/test_logging.py::test_video_has_the_required_name` (markers: integration)

### TC-LOG-012: A JSON file records board, frame rate, speeds and seed of the run

- **Test ID**: TC-LOG-012
- **Title**: A JSON file records board, frame rate, speeds and seed of the run
- **Category**: 7. Logging accuracy and integrity
- **Priority**: Medium
- **Objective**: Check for metadata of the run.
- **Preconditions**: One 2.5 s run of `simulate --board 2 --no-window` in a temporary folder.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Look for a JSON file.
- **Expected Result**: It exists, with the right mode, board, time, speeds, frame rate and seed.
- **Automation Status**: Automated, `tests/test_logging.py::test_run_saves_metadata` (markers: integration)

### TC-LOG-013: --no-window saves the run with an OpenCV that has no windows

- **Test ID**: TC-LOG-013
- **Title**: --no-window saves the run with an OpenCV that has no windows
- **Category**: 7. Logging accuracy and integrity
- **Priority**: High
- **Objective**: Check a computer without window support.
- **Preconditions**: `cv2.destroyAllWindows` raises an error, as in `opencv-python-headless`.
- **Inputs/Parameters**: 0.5 s with `--no-window`
- **Step-by-Step Procedure**:
  1. Run.
  2. List the files.
- **Expected Result**: `frames.csv` is saved.
- **Automation Status**: Automated, `tests/test_logging.py::test_files_are_saved_without_gui_support` (markers: integration)

## 8. Edge cases: reproducibility

### TC-REP-001: Two runs with the same seed and commands are equal in every bit

- **Test ID**: TC-REP-001
- **Title**: Two runs with the same seed and commands are equal in every bit
- **Category**: 8. Edge cases: reproducibility
- **Priority**: Critical
- **Objective**: Show that a simulation can be repeated.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 30 random commands, seed 5
- **Step-by-Step Procedure**:
  1. Run twice.
  2. Compare states and pictures.
- **Expected Result**: Equal in every bit.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_same_commands_give_the_same_drive` (markers: unit)

### TC-REP-002: With a controlled clock, detection, control and saved files repeat exactly

- **Test ID**: TC-REP-002
- **Title**: With a controlled clock, detection, control and saved files repeat exactly
- **Category**: 8. Edge cases: reproducibility
- **Priority**: High
- **Objective**: The same for the whole loop and its files.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 45 frames
- **Step-by-Step Procedure**:
  1. Run twice with recorder and table.
  2. Compare the files.
- **Expected Result**: `frames.csv` and `original.mp4` equal in every byte.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_same_drive_gives_the_same_files` (markers: integration)

### TC-REP-003: Two runs of simulate --fixed-step with equal options save equal commands

- **Test ID**: TC-REP-003
- **Title**: Two runs of simulate --fixed-step with equal options save equal commands
- **Category**: 8. Edge cases: reproducibility
- **Priority**: Medium
- **Objective**: The same for the program as a user starts it.
- **Preconditions**: The simulated clock of `--fixed-step`. The normal mode follows the real clock.
- **Inputs/Parameters**: `simulate --fixed-step` twice, 1.5 s
- **Step-by-Step Procedure**:
  1. Compare wheel and speed of the first 40 rows.
- **Expected Result**: No difference.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_simulate_mode_repeats_itself` (markers: integration)

## 8. Edge cases: fail-safe stop

### TC-SAFE-001: When the video stops, the program sends a stop within 0.4 s

- **Test ID**: TC-SAFE-001
- **Title**: When the video stops, the program sends a stop within 0.4 s
- **Category**: 8. Edge cases: fail-safe stop
- **Priority**: Critical
- **Objective**: Check the watchdog of the program.
- **Preconditions**: Real clock, full pipeline.
- **Inputs/Parameters**: 25 frames, then none for 1.2 s
- **Step-by-Step Procedure**:
  1. Drive.
  2. Let the video stop.
  3. Look at the commands.
- **Expected Result**: Only stops, from 0.4 s after the last frame was taken.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_program_stops_the_car_without_new_frames` (markers: integration)

### TC-SAFE-002: Without new commands the simulated car keeps its last one. A known limit

- **Test ID**: TC-SAFE-002
- **Title**: Without new commands the simulated car keeps its last one. A known limit
- **Category**: 8. Edge cases: fail-safe stop
- **Priority**: High
- **Objective**: Write down that the simulated car has no watchdog. What the real car does is not measured (`race-day.md`), so the simulator must not claim a safe stop. The program stops the car itself, see TC-SAFE-001.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: One command: steering 50, speed 20
- **Step-by-Step Procedure**:
  1. Send it once.
  2. Wait 2 s.
- **Expected Result**: Still about 33 cm/s.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_simulated_car_has_no_watchdog` (markers: unit)

### TC-SAFE-003: A stop after a flood of 1000 Hz acts after the link delay, and not later

- **Test ID**: TC-SAFE-003
- **Title**: A stop after a flood of 1000 Hz acts after the link delay, and not later
- **Category**: 8. Edge cases: fail-safe stop
- **Priority**: Critical
- **Objective**: Check a stop behind a full queue.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 1000 commands per second for 1 s, extra delay of 0 and 500 ms
- **Step-by-Step Procedure**:
  1. Flood.
  2. Call `stop()`.
  3. Wait for the delay and three braking times.
- **Expected Result**: Under 6 percent of full speed.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_stop_after_a_flood` (markers: stress)

### TC-SAFE-004: After an emergency stop, commands of another sender do not drive the car

- **Test ID**: TC-SAFE-004
- **Title**: After an emergency stop, commands of another sender do not drive the car
- **Category**: 8. Edge cases: fail-safe stop
- **Priority**: Medium
- **Objective**: Check a stop while another sender goes on.
- **Preconditions**: Board 4 is loaded, and the test controls the clock.
- **Inputs/Parameters**: 1000 commands per second for 2 s, `stop()` after 1 s
- **Step-by-Step Procedure**:
  1. Flood.
  2. Stop in the middle.
- **Expected Result**: Speed under 1 cm/s at the end.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_stop_wins_against_an_active_flood` (markers: stress)

## 8. Edge cases: documents

### TC-DOC-001: docs/STD.md and the tests list the same test cases at the same paths

- **Test ID**: TC-DOC-001
- **Title**: docs/STD.md and the tests list the same test cases at the same paths
- **Category**: 8. Edge cases: documents
- **Priority**: Medium
- **Objective**: Keep this document and the tests in step.
- **Preconditions**: None
- **Inputs/Parameters**: `docs/STD.md` and `tests/test_*.py`
- **Step-by-Step Procedure**:
  1. Collect the numbers and paths of both.
  2. Compare them.
- **Expected Result**: The same list, each number once.
- **Automation Status**: Automated, `tests/test_edge_cases.py::test_every_test_case_has_one_test` (markers: unit)

## 9. Video replay

### TC-VID-001: Uploading a video shows its progress and gives an overlay and a table

- **Test ID**: TC-VID-001
- **Title**: Uploading a video shows its progress and gives an overlay and a table
- **Category**: 9. Video replay
- **Priority**: Critical
- **Objective**: Check the whole way of the upload button.
- **Preconditions**: A video of ten frames. The file dialog is replaced, and the window stays hidden.
- **Inputs/Parameters**: Names `drive.mp4`, `my drive 1.mp4` and a Hebrew name
- **Step-by-Step Procedure**:
  1. Press the upload button.
  2. Wait until the button is free again.
  3. Count the frames of the overlay.
- **Expected Result**: One overlay with all ten frames, one CSV file, and the window shows the result.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_uploaded_video_is_processed_and_saved` (markers: integration)

### TC-VID-002: A file that is no usable video is reported and leaves no folder

- **Test ID**: TC-VID-002
- **Title**: A file that is no usable video is reported and leaves no folder
- **Category**: 9. Video replay
- **Priority**: High
- **Objective**: Check wrong input.
- **Preconditions**: None
- **Inputs/Parameters**: A missing file, a text file, an empty file, a square video
- **Step-by-Step Procedure**:
  1. Process the file.
  2. Look for a run folder.
  3. Delete the file.
- **Expected Result**: A clear error, no folder in `output/`, and the file is not locked.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_unusable_file_is_reported_and_leaves_no_folder` (markers: integration)

### TC-VID-003: A failure is shown in the window, and the next video still works

- **Test ID**: TC-VID-003
- **Title**: A failure is shown in the window, and the next video still works
- **Category**: 9. Video replay
- **Priority**: High
- **Objective**: Show that an error does not end the window.
- **Preconditions**: The processing is replaced.
- **Inputs/Parameters**: A video that fails, then a good one
- **Step-by-Step Procedure**:
  1. Start the first video.
  2. Read the text.
  3. Start the second one.
- **Expected Result**: The reason is shown, the result buttons stay locked, and the second video works.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_failure_is_shown_and_another_video_can_follow` (markers: unit)

### TC-VID-004: No second video can start while one is processed

- **Test ID**: TC-VID-004
- **Title**: No second video can start while one is processed
- **Category**: 9. Video replay
- **Priority**: Medium
- **Objective**: Check that results cannot mix.
- **Preconditions**: The processing is replaced and waits in the middle.
- **Inputs/Parameters**: One video, held at 50 percent
- **Step-by-Step Procedure**:
  1. Start.
  2. Read the state of the buttons.
  3. Let it finish.
- **Expected Result**: All buttons are locked, the bar shows 50 percent, and after that the result is shown.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_buttons_are_locked_while_a_video_is_processed` (markers: unit)

### TC-VID-005: Closing the window stops the work after the current frame

- **Test ID**: TC-VID-005
- **Title**: Closing the window stops the work after the current frame
- **Category**: 9. Video replay
- **Priority**: High
- **Objective**: Check the end in the middle of a video.
- **Preconditions**: The processing is replaced and never ends by itself.
- **Inputs/Parameters**: None
- **Step-by-Step Procedure**:
  1. Start a video.
  2. Close the window.
- **Expected Result**: The worker has ended and the window is gone.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_closing_the_window_stops_the_work` (markers: unit)

### TC-VID-006: A cancelled video leaves an overlay that plays up to that frame

- **Test ID**: TC-VID-006
- **Title**: A cancelled video leaves an overlay that plays up to that frame
- **Category**: 9. Video replay
- **Priority**: Medium
- **Objective**: Show that files are closed properly.
- **Preconditions**: A video of ten frames.
- **Inputs/Parameters**: Cancelled after frame 4
- **Step-by-Step Procedure**:
  1. Process the video and cancel.
  2. Count the frames of the overlay.
- **Expected Result**: The overlay plays and has 4 frames.
- **Automation Status**: Automated, `tests/test_replay_window.py::test_cancelling_leaves_a_playable_part` (markers: integration)
