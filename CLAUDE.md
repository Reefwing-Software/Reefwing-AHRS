# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Reefwing AHRS is an Arduino library providing an Attitude and Heading Reference System (AHRS) for Arduino-compatible boards. It implements multiple sensor fusion algorithms for IMU data. Published as an Arduino library (follows Arduino library conventions) and indexed by the Arduino Library Manager from tagged GitHub releases.

**Dependency**: Requires the [Reefwing_imuTypes](https://github.com/Reefwing-Software/Reefwing-imuTypes) library for `SensorData`, `EulerAngles`, `Quaternion`, and related types. It is declared in `library.properties` (`depends=Reefwing_imuTypes`).

## Build & Test

This is an Arduino library — there is no standalone build system or unit test runner. Development workflow:

- **Compile/upload**: Use Arduino IDE or `arduino-cli` to compile example sketches targeting specific boards
- **Synthetic test sketches** (no hardware; print a PASS/FAIL summary over Serial):
  - `examples/ekfTest/ekfTest.ino` — drives the EKF with simulated roll/pitch profiles, including roll through ±180°, and prints CSV plus a summary
  - `examples/gyroAxisTest/gyroAxisTest.ino` — drives the NONE/CLASSIC Euler integration path one body axis at a time (too large for the classic Nano's flash)
  - `examples/madgwickTest/madgwickTest.ino` — regression cases for the Madgwick filter, including the zero-correction case
- **Hardware examples** (`nano33BLErev1`, `nano33BLErev2`, `nanoMPU6050`, `xiaoSense`, `mkrMPU6500`, etc.) require the corresponding physical boards
- **Native host testing**: the library has no hardware dependencies beyond `Arduino.h` and `Wire.h`, so `src/*.cpp` plus the imuTypes sources compile and run on the host with small stub headers (`Arduino.h` providing `byte`, `micros()`, math; `Wire.h` providing a minimal `TwoWire`). This is the strongest hardware-free check for algorithm changes and allows old-versus-new comparisons via `git show <ref>:src/ReefwingAHRS.cpp`. The test sketches also run natively with `-x c++ -include Arduino.h` and a stub `Serial`.

To compile with arduino-cli:
```bash
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble examples/nano33BLErev1/
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble examples/ekfTest/
```

Compile checks must use this checkout, not a copy installed under `~/Documents/Arduino/libraries`. Point `ARDUINO_DIRECTORIES_USER` at a scratch sketchbook whose `libraries/` holds symlinks to this repo and its dependencies, and confirm the verbose "Using library ReefwingAHRS" line. Older arduino-cli versions write a `build/` folder inside each example (ignored via `.gitignore`); stage files by name rather than with `git add -A`.

## Architecture

### Core Files

- `src/ReefwingAHRS.h` / `src/ReefwingAHRS.cpp` — Main library class
- `src/ExtendedKalmanFilter.h` / `src/ExtendedKalmanFilter.cpp` — Generic 2D EKF implementation
- `theory/` — reference notes and papers on the fusion algorithms

### Key Enums

```cpp
enum class BoardType { NANO, NANO33BLE, NANO33BLE_R2, NANO33BLE_SENSE_R1, NANO33BLE_SENSE_R2, XIAO_SENSE, PORTENTA_H7, VIDOR_4000, NANO33IOT, NOT_DEFINED };
enum class ImuType  { LSM9DS1, LSM6DS3, BMI270_BMM150, MPU6050, MPU6500, UNKNOWN };
enum class DOF      { DOF_6, DOF_9 };
enum class SensorFusion { MADGWICK, MAHONY, COMPLEMENTARY, CLASSIC, EXTENDED_KALMAN, NONE };
```

The board name table in the constructor must have one entry per `BoardType` value; adding a board means adding both.

### Sensor Fusion Algorithms

The `update()` method dispatches to the selected algorithm based on `_fusion`:

| Algorithm | Method | Key Parameters | Notes |
|-----------|--------|----------------|-------|
| MADGWICK | `madgwickUpdate()` | `_beta` (gyro meas error) | Quaternion gradient descent; correction skipped when its magnitude is zero |
| MAHONY | `mahonyUpdate()` | `_Kp`, `_Ki` | Proportional-integral correction |
| COMPLEMENTARY | `complementaryUpdate()` | `_alpha` | Quaternion fusion |
| CLASSIC | `classicUpdate()` | `_alpha` | Euler angle complementary (uses `updateEulerAngles()`) |
| EXTENDED_KALMAN | `extendedKalmanUpdate()` | Q, R matrices | 2-state (roll, pitch) |
| NONE | `updateEulerAngles()` | — | Raw gyro integration only |

`updateEulerAngles()` integrates gyro rates given in degrees per second, X as roll rate and Y as pitch rate.

### EKF Architecture

The `ExtendedKalmanFilter` class is generic (2D state, 2D measurement). Within `ReefwingAHRS`, it's configured for roll/pitch estimation:
- State transition via `imuStateTransitionFunc()` — integrates gyro rates
- Measurement via `imuMeasurementFunc()` — direct angle from state
- Jacobians (`imuStateJacobianFunc`, `imuMeasurementJacobianFunc`) return 2×2 identity matrices
- EKF noise matrices (`Q[2][2]`, `R[2][2]`) are private members of `ReefwingAHRS`, set via `setProcessNoise()` / `setMeasurementNoise()` (diagonal or full 2×2 overloads). They are pushed into the EKF by `applyEkfNoise()` after every `ekf.initialize()` (in `begin()` and `reset()`), because `initialize()` restores the EKF's default noise
- Roll wrap: the accelerometer roll is fed to the EKF as the predicted roll plus the shortest signed difference, so crossing ±180° does not jump. The internal roll state is left unwrapped (continuous); only the reported roll is wrapped to ±180°
- With default Q and R the filter is accelerometer-heavy (settles in roughly 100 ms); raise R for smoother output

### Board Auto-Detection

`begin()` probes I2C to identify the connected IMU and infers `BoardType` and `ImuType`. Can be overridden manually via `setBoardType()` / `setImuType()`. Do not rely on a `BOARD_NAME` macro; some cores (for example the Uno) do not define it.

### 6-DOF vs 9-DOF

6-DOF IMUs (no magnetometer: MPU6050, MPU6500, LSM6DS3) only support CLASSIC, NONE, and EXTENDED_KALMAN fusion. Yaw drift is unavoidable without a magnetometer.

### Portability

The library must compile for AVR (classic Nano) as well as ARM cores: avoid `<cstring>` and other headers missing from avr-libc, and keep flash use in mind.

## Versioning Convention

The version is maintained in four places — keep them in sync:
- `library.properties` → `version=X.Y.Z`
- `src/ReefwingAHRS.h` and `src/ReefwingAHRS.cpp` header comments → `Version:` and `Date:` (dd/mm/yy) lines plus a new history line, padded so the date starts in the same column as the lines above
- `README.md` → Version History list

Patch bump for fixes, minor bump for new public API.

## Release Workflow

Every change ships the same way: confirm the bug first (natively where possible), fix it, add or extend a regression test sketch, bump the version, then branch → pull request → merge commit → tagged GitHub release:

```bash
gh pr merge <N> --merge --delete-branch
gh release create X.Y.Z --target main --title "Version X.Y.Z"
```

The Library Manager only publishes versions whose tag matches `library.properties`, so a version bump without a tag is never released. State plainly in PRs and release notes when nothing was run on hardware.
