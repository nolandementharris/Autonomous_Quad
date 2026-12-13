# Autonomous Quad

Custom quadrotor flight software: estimation, guidance, navigation, and control (GNC) written from scratch in C++17. No third-party flight stack. Development is simulation-first: everything runs on a laptop in a software-in-the-loop (SIL) harness before it touches hardware.

**Status:** SIL framework working (6-DOF sim, baseline attitude/altitude estimator, cascaded controller, mixer). Hardware bring-up not started.

## Repository layout

```
core/    Hardware-independent flight code (this is what ends up on the microcontroller)
           math.hpp        Vec3 / Quat (body -> NED)
           types.hpp       Vehicle params, sensor/estimate/setpoint types, motor geometry
           estimator.*     Estimator interface + baseline complementary filter
           controller.*    Altitude, attitude (quaternion error), and rate loops
           mixer.*         Wrench <-> per-motor thrust
app/     Scheduler and executables
sim/     6-DOF dynamics, sensor models, SIL harness
tests/   Unit tests and closed-loop SIL tests
docs/    Design notes, conventions
matlab/  Prototypes (e.g. ESKF) and analysis scripts
```

Design rules for `core/`:

- Never include anything from `sim/` or the operating system.
- No heap allocation, no exceptions, no hidden global state.
- Time is passed in as an argument (`dt`); never read a clock directly.

## Conventions

- **World frame:** NED (x north, y east, z down).
- **Body frame:** FRD (x forward, y right, z down).
- **Quaternions:** Hamilton convention, `q` rotates body to world.
- **Euler angles:** ZYX (yaw-pitch-roll), radians internally.
- **Units:** SI throughout (m, s, kg, N, rad). Altitude "up" values are positive up.
- **Motor order:** FR, RL, FL, RR (quad-X). FR and RL spin CCW; FL and RR spin CW.

## Requirements

| Platform | Compiler | Notes |
|----------|----------|-------|
| Windows 11 | MSVC Build Tools 2022 ("Desktop development with C++") | Build from "Developer PowerShell for VS 2022" or via the VS Code CMake Tools kit |
| Linux | GCC or Clang with C++17 | `sudo apt install build-essential cmake ninja-build gdb git` |

Also needed on every platform: CMake 3.16+, Ninja, Git.

## Build and test

From the repository root (on Windows, from a Developer PowerShell):

```
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

Use `release` in place of `debug` for an optimized build. Build output goes to `build/<preset>/`.

Run the SIL demo and write a CSV log for plotting in MATLAB or Python:

```
build/debug/sil_demo log.csv
```

(On Windows with Ninja the executable is `build\debug\sil_demo.exe`.)

## Workflow

- Never commit directly to `main`. Work on a branch (`feature/<name>`), push, and open a pull request for review.
- All tests must pass before merging: `ctest --preset debug`.
- Keep commits small and messages descriptive.
- Tag known-good milestones (for example `v0.1-sil-hover`).
- Do not commit build output, logs, or large data files. To version a small data file, place it in `tests/data/`.

## Roadmap

1. Error-state EKF (prototype in MATLAB, then C++ behind the `Estimator` interface).
2. Sensor models: GPS, latency, vibration, saturation.
3. Mixer desaturation and a ground-contact model.
4. Flight mode state machine (disarmed, armed, takeoff, hold, land) and failsafes.
5. Hardware bring-up: drivers, timers/DMA, DShot output, RC input, logging.
6. Hardware-in-the-loop, then tethered and free flight.

## Safety

Flight hardware is dangerous. Test control loops on a bench rig or tether first, keep a hardware kill switch and manual RC override on every flight, and follow all applicable FAA rules (registration, Remote ID, TRUST, line of sight, airspace authorization).