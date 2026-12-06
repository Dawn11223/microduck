# New-zero standing IMU reference implementation plan

> **For agentic workers:** Use superpowers:executing-plans; steps track the existing accepted calibration workflow.

**Goal:** Apply the frozen six-placement standing reference after the 2026-12-06 joint-zero trim.

**Architecture:** Left-compose the frozen correction with the current sensor-to-trunk mount in Rust and Python. Keep the independent sensor-frame gyro bias and all joint/model/configuration parameters unchanged.

**Tech Stack:** Rust1.89 / Python3 / GitHub Actions aarch64 / SSH.

**Spec:** `diagnostics/20261206-imu-standing-calibration/protocol.json`, `standing-zero-fit-candidate.json` (SHA256 `0541c8b4d34a267e12dbfe444d964ab9d18034369a3e748d7b5eb0f751796b4e`), `independent-validation-summary.json` in the operator workspace.

## Global constraints

- Current baseline HEAD2f6ded44d8ee15c761de6f068dbfb6ecb70ea831 and binary9c14003f32e2e3b9773953e0e74929ccc925225f3fffeccebe21dfafbd7541be include new joint zeros.
- New mount `[0.47069781080811457,-0.5273517277699296,0.510219152420695,-0.48991850610241916]`.
- Retain exact sensor-frame gyro coefficients and file SHA74fa5f1ff94144aa21339d38d4de79c6cc9aa84c1892411fac8f3ba9769da979.
- No gait/policy enable, joint-zero writes, protocol/scale/filter changes.
- VB1.8564746565deg misses1deg goal; VA0.2646804991deg passes. Preserve both and never refit holdouts.
- Robotd may stop/restart only after current supported-lying/head-supported/joints-clear readiness; stop exact current viewer/SSH child first and verify UART release.

## Review focus

- Quaternion composition direction and Python/Rust mount consistency: actual heldout sensor XYZ replay plus signed gyro.
- Gyro bias remains sensor-frame and unchanged: existing independent calibration suite and board file SHA.
- Joint zeros remain new values: source model SHA and board config/homing snapshots unchanged.
- Historical12/04 evidence remains historical: pin its test mount; add new dated replay.
- Repeatability limit and unresolved receiver batching/nearzero-w remain explicit, not reported fixed.

### Task1: Prepare and verify the calibrated mount

**Files:** `duck-control/src/imu.rs`, `tools/duckimu`, `tools/test_standing_reference.py`, `tools/standing-reference-20261206.json`, `docs/design/robotd-design.md`, `docs/project/2026-12-06-standing-imu.txt`; matching operator `tools/duckimu`.

**Interfaces:** Consumes frozen old/new mount and holdout sensor states; produces identical runtime/direct mount and regression evidence.

- [ ] Add heldout replay tests and fixtures; Python replay must fail under oldmount.
- [ ] Update only mount/constants/evidence comments; pin historical replay to its historical mount; run complete tools Python suite and diagnostic replay.
- [ ] Fresh whole-change review, then commit with Assisted-by trailer and push existing authorized branch.

### Task2: Build and stage

**Interfaces:** Consumes committed sourceSHA; produces verified aarch64 binary and rollback/staging manifest.

- [ ] CI hard-gated control/daemon/Python tests and build; inspect full workspace audit separately, including known failures.
- [ ] Verify artifact sourceSHA/digest/safe ZIP paths/ELF machine183 and formattedmount. Stage only; back up CURRENT binary/duckimu/config/gyro file/service and verify hashes.

### Task3: Install and independently verify

**Interfaces:** Consumes verified staged manifest plus current physical readiness; produces installed direct/daemon paths and two on-robot standing holdouts.

- [ ] At final gate obtain supported-lying readiness; stop actual viewer and exact child, verify releasedUART, atomically install with rollback and health gates.
- [ ] Restore viewer; verify config/gyro/model unchanged. Obtain readiness for init only if needed.
- [ ] Guide C1/C2 independent standing checks using already-applied mount; no double correction or refit. Final installed summary and camera restoration.
