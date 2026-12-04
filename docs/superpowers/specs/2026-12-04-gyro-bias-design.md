# Per-device fixed gyroscope bias

The operator selected the shared-file approach and explicitly delegated remaining design decisions and implementation on 2026-12-04. This addresses a repeatable stationary rate offset without revisiting joint zeros or the accepted standing mount.

## Evidence and purpose

A hands-off 60 s capture fits only its first 40 s; the remaining 20 s is an unused holdout. Trunk mean is `[0.6425652548, -0.0888646978, -0.2016390677]` deg/s, with much smaller within-window variation. Offline holdout vector RMS improves 94.84%; earlier independent placements support repeatability. Installed performance still requires a new capture. No IMU die temperature was measured.

## Approaches

Shared local calibration JSON was recommended and selected: robotd and the direct Python decoder consume one file, so recalibration does not require recompiling coefficients. Compiled constants would be smaller but bind each future calibration to a new build. Automatic startup/adaptive zeroing was excluded because it can subtract real slow rotation.

## Contract

- `/etc/robot/imu-calibration.json` is optional, local to this device, loaded once per process/session (and frozen across daemon bus recovery).
- Exact JSON fields: `version: 1`, `board: "zero3"`, `sensor: "lsm6dsv16x"`, `gyro_bias_sensor_rad_s: [x,y,z]`. Reject unknown/duplicate/missing fields, wrong types, nonfinite values, and absolute axis bias above `0.1` rad/s.
- Other robot board types receive zero correction. File absence means zero correction; malformed/unreadable files visibly warn and fall back to zero rather than silently inventing a coefficient or blocking the daemon. Correction stays disabled until a valid file is loaded on restart.
- Subtract bias from sensor-frame rad/s before the existing mounting rotation and median filter. Preserve scale, raw bytes/counts, mount, quaternion, projected gravity, and policy units. Default pure decoder construction remains uncalibrated; IO entry points explicitly supply the validated bias.
- Python CLI and browser direct source load the same file once, report its status, and pass bias explicitly into the pure decoder. `--mount beta` skips this zero3 calibration; `--mount none` changes output frame only. Direct raw counts remain uncorrected and an explicit uncalibrated option supports future checks.
- No IPC schema changes, firmware writes, temperature fit, fused-attitude correction, walking commands, or joint-zero changes.

## Candidate and acceptance

Frozen sensor-frame candidate (rad/s): `[0.0013553448961419463, 0.0034651362207289756, 0.011257005131459228]`. This is this device's measured correction, not a generic zero3 default. Keep it in a dated project record; an example deployment file uses zeros.

Tests must cover signed real rates with a nonidentity mount, stationary offset removal, quaternion/gravity invariance, unchanged raw counts, malformed/missing files and board separation, direct-source propagation, and independent holdout replay. CI must run Python checks, control/daemon tests and aarch64 build; inspect the full-workspace audit's known failures separately.

Before installation the operator must support the body/head with joints clear. Stop the viewer before robotd/UART ownership changes, back up the currently installed mount-calibrated binary and decoder, atomically install with health-gated rollback, verify both read paths, and collect a fresh stationary window without refitting. Installed target: each mean axis below `0.03` deg/s under comparable static conditions, with valid timing and no additional stale/consecutive bus faults. Report residual noise and warm-condition limits honestly.

Mechanism documentation belongs to `docs/design/robotd-design.md`; this document records this change's intent and acceptance.
