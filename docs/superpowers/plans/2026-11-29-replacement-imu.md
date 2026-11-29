# Replacement IMU integration plan

**Goal:** Replace this duck's old IMU path with the measured Protocol 1 board and verify the actual observation builder without enabling a policy.

**User-selected scope:** P1-compatible ID200 at 1Mbps; live address56, 15 bytes; int16 LE gyro at 17.5 mdps/LSB; half XYZ quaternion; trunk=[Z,-X,-Y]. Record and defer the reproducible w≈0 reconstruction issue. Preserve joint calibration, policy settings and current quaternion/filter behavior.

**Approach:** Retain Protocol2 XL330 control. Clone the existing serial descriptor for sequential Protocol1 transactions using rustypot's checked packet parser; never open a competing bus. Keep a short IMU timeout and propagate missing/error replies into existing dropped-read handling. No automatic old-protocol fallback or old gyro coefficient. Existing checkout is clean and belongs to this duck; reuse it.

## Execution ledger

- [x] Add regression tests for upright observation, signed rates and Protocol1 identity. RED proven on e7892b9: two expected failures, 102 pass. Earlier 4965ba7 compile error was corrected and is not RED evidence.
- [x] Adapt bus read/ping/reopen, counter freshness, gyro scale and zero3 mounting. Update diagnostic layout and local IMU utilities.
- [x] Add a bounded read-only example using production IO, decoder and Observation::build. No torque/gain/goal/EEPROM operations.
- [ ] Run control/daemon tests, full workspace audit and aarch64 build via the existing private diagnostic branch workflow; inspect any pre-existing failures separately.
- [ ] Back up board binary/config/register baseline, deploy only verified artifacts, compare raw bytes with the final observation while robotd/policy remain stopped. Preserve and verify servo zero offsets.
- [ ] Record build SHA, test results, runtime verification and the unresolved w≈0 issue. Do not enable policy or test walking.

## Review focus

- Protocol1 IMU must not remain in a Protocol2 sync-read ID list.
- Byte order, signed gyro, axis signs and units must agree through Observation::build.
- Missing/error/short IMU frames must not be presented as valid upright measurements.
- Serial descriptor clones must be dropped before changing baud; no concurrent readers.
- Existing firmware/calibration and policy parameters must survive deployment unchanged.

Ruling: use the existing robot-only CI branch because neither local nor board Rust is installed; do not build on the thermally limited robot. On f5bdb74 the P1 packet tests passed; the observation test's manually calculated Y expectation was corrected to -17.5deg/s, consistent with the specified -sensorX mapping. No production sign change was made to satisfy the erroneous expectation.
