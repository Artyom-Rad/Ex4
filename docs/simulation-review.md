# Review of related simulations

**Decision: we built our own simulator, in Python with OpenCV and
NumPy.** None of the five simulators below contains our boards or our car.
Webots comes closest, but it does not suit our computer.

The review is based on the documentation pages listed at the end, opened on
25 December 2026. No simulator was installed or run.

## What we need

- **Car:** 6.8 cm long, 4 cm between the axles, and a larger turning radius to
  the left than to the right.
- **Tracks:** boards of 70 x 100 cm with hand-drawn black lines, about 0.5 cm
  wide, and a lane width that changes along the track.
- **Camera:** a wide lens about 4 cm above the board. The videos show bent
  straight lines, motion blur and uneven frame intervals.
- **Control:** steering and speed, with a delay between picture and command.
- **Computer:** Windows 10, Python 3.15, Intel HD Graphics 4000, a dual-core
  i5-3340M processor and about 57 GB of free disk space.

## Comparison

| Simulator | Car | Our tracks | Camera | Fit for this computer |
|---|---|---|---|---|
| Donkey Car | Small RC car with steering and throttle. Full steering is 16 degrees to each side. | Ready-made scenes. A new one means working in its Unity project. | Closest match: field of view, fisheye, position and tilt can all be set. Largest picture 512 x 512. | Has a Windows program. Speed here was not tested. |
| Gym-Duckietown | Small robot with two driven wheels. It does not steer like a car. | Built from square tiles: straight, curve, junction | Has lens distortion. Picture 160 x 120. | Python, but needs extra packages. Last change to the code: November 2024. |
| Webots | Car model with free wheelbase, wheel distance, and separate steering limits for each side | Possible, but each board has to be built as a new world | Fisheye, lens distortion, noise and motion blur | Runs on Windows 10. Its guide does not recommend Intel graphics. |
| CARLA | Full-size cars | Needs map files made in separate road-design software | Wide-angle and fisheye | No. It asks for a graphics card like the NVIDIA 2070, 20 GB of disk space and Python 3.7 to 3.12. |
| Udacity | Full-size car in a game world | Built from ready-made road pieces in Unity | Not described on the page | Has old Windows builds. The project is closed and marked as deprecated. |

## How close is each one?

**Donkey Car** is the closest in spirit: a small camera car driven from Python.
Its camera settings are worth copying. The scenes and the car are not ours,
though, and a steering limit of 16 degrees on both sides cannot show the
difference between left and right.

**Gym-Duckietown** also serves a small real robot, and it is meant for lane
following. Its tiles cannot describe a hand-drawn line or a lane that changes
from 10.9 to 22.5 cm. The robot turns by driving its two wheels at different
speeds, so it moves differently from our car.

**Webots** could model our car and camera best. The cost is learning a large
tool, building every board in it, and depending on 3D graphics that this
computer may not handle well.

**CARLA** is made for city driving with full-size cars. This computer does not
meet its requirements.

**Udacity** teaches a neural network to copy a human driver. We do not train
models, and the project is no longer maintained.

## Why build our own

1. **The world is flat.** A board is one flat picture. The camera view of a flat
   picture can be calculated with one OpenCV operation (a perspective
   transform), so no 3D engine is needed.
2. **The measurements stay exact.** Lines, lane widths and car size are written
   in centimeters, as FR-036 and FR-037 require.
3. **The unknown values stay in one place.** Camera angle, maximum speed and
   both turning radii come from our config file and change when they are measured.
4. **Tests can repeat.** The same start gives the same run, which the benchmark
   needs (FR-040).
5. **No new dependency,** and the code is small enough to explain.

## What we lose, and what we do about it

| Limit of our simulator | Response |
|---|---|
| No real physics: the car cannot slip or flip | Limit speed and turning radius from measurements. A run in the simulator does not prove that the real car will stay upright. |
| The picture is cleaner than a real one | Add lens distortion, blur, noise and light changes, and always check detection on the real videos too |
| It shares our own mistakes, such as a wrong camera angle | Compare its pictures with frames from the real videos. Let the simulated camera differ slightly from what the detector expects. |

Ideas taken from the others: the list of camera settings from Donkey Car,
separate left and right steering limits from Webots, and random changes of the
picture from Gym-Duckietown.

## Looking back after the races

The choice held. The simulated car drives by the same code as the real one. It finishes a lap on all six boards,
and the real car drove the three boards of the races. The laps are compared in
[framework-results.md](framework-results.md). Three limits
showed up in practice:

- The real motor almost stalls at speed 15. The simulated one drives at any speed.
- The real car drives a little differently in each run, so the program measures its motion with the camera.
- The simulated room has steady light. False dashes and broken borders were found only in real recordings.

## Pages opened

- Donkey Car:
  [simulator guide](https://docs.donkeycar.com/guide/deep_learning/simulator/),
  [gym-donkeycar](https://github.com/tawnkramer/gym-donkeycar),
  [sdsandbox](https://github.com/tawnkramer/sdsandbox)
- Gym-Duckietown:
  [README](https://github.com/duckietown/gym-duckietown/blob/daffy/README.md)
- Webots:
  [camera](https://github.com/cyberbotics/webots/blob/master/docs/reference/camera.md),
  [lens](https://github.com/cyberbotics/webots/blob/master/docs/reference/lens.md),
  [vehicle model](https://github.com/cyberbotics/webots/blob/master/projects/vehicles/protos/abstract/AckermannVehicle.proto),
  [system requirements](https://github.com/cyberbotics/webots/blob/master/docs/guide/system-requirements.md)
- CARLA:
  [quick start](https://carla.readthedocs.io/en/latest/start_quickstart/),
  [sensors](https://carla.readthedocs.io/en/latest/ref_sensors/),
  [custom maps](https://carla.readthedocs.io/en/latest/tuto_M_custom_map_overview/)
- Udacity:
  [self-driving-car-sim](https://github.com/udacity/self-driving-car-sim)
