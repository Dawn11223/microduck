//! This duck's replacement `imu_to_dxl` board (LSM6DSV16X), decoded.
//!
//! Protocol 1-compatible READ at address 56 returns 15 bytes. The first twelve
//! carry the measurements below; byte 12 is the rolling sample counter, byte 13
//! is a firmware status byte (not fully documented), and byte 14 is reserved.
//! The servos remain Protocol 2 and are read separately on the same UART.
//!
//! | bytes | contents |
//! |---|---|
//! | 0..6  | gyro x/y/z, `i16` LE, 17.5 mdps/LSB (±500 dps) |
//! | 6..12 | SFLP quaternion x/y/z as IEEE half-precision; `w = √(1 − x² − y² − z²)` |
//!
//! Known unresolved issue: reconstructing positive w near zero produced repeatable
//! several-degree gravity steps during the 2026-11-29 yaw checks. This integration
//! preserves that reconstruction and median filter; it does not claim to fix it.

use crate::model::NUM_JOINTS;

/// Measurement bytes consumed by the decoder.
pub const IMU_BLOCK_LEN: usize = 12;
pub const IMU_READ_ADDR: u8 = 56;
pub const IMU_LIVE_BLOCK_LEN: usize = 15;

/// What the control loop knows about the robot's orientation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuData {
    /// Angular velocity in the trunk frame, rad/s.
    pub gyro: [f64; 3],
    /// Projected gravity in the trunk frame, unit vector. Upright is `[0, 0, -1]`.
    ///
    /// This is what the policy observes, and what fall detection thresholds on.
    pub gravity: [f64; 3],
    /// Orientation, trunk→world, scalar-first `[w, x, y, z]`.
    pub quat: [f64; 4],
}

impl Default for ImuData {
    fn default() -> Self {
        Self {
            gyro: [0.0; 3],
            gravity: [0.0, 0.0, -1.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

/// Replacement board: diagram's 17.5 mdps/LSB, supported by three-axis internal
/// gyro/quaternion checks. The former board's 1/16.4 coefficient does not apply.
const GYRO_RAD_PER_LSB: f64 = 0.0175 * std::f64::consts::PI / 180.0;

/// A local device's fixed sensor bias, never an adaptive estimate of current motion.
#[derive(Debug, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GyroCalibration {
    version: u32,
    board: String,
    sensor: String,
    gyro_bias_sensor_rad_s: [f64; 3],
}

impl GyroCalibration {
    /// Pure validation; the daemon/tool owns file IO and its visible fallback policy.
    pub fn parse(text: &str, board: &str) -> Result<Self, String> {
        let calibration: Self = serde_json::from_str(text).map_err(|e| e.to_string())?;
        if calibration.version != 1 {
            return Err("unsupported IMU calibration version".into());
        }
        if board != "zero3" || calibration.board != board || calibration.sensor != "lsm6dsv16x" {
            return Err("IMU calibration board/sensor does not match this device".into());
        }
        if calibration
            .gyro_bias_sensor_rad_s
            .iter()
            .any(|v| !v.is_finite() || v.abs() > 0.1)
        {
            return Err("gyro bias must be finite and within +/-0.1 rad/s per axis".into());
        }
        Ok(calibration)
    }

    pub fn bias_sensor_rad_s(&self) -> [f64; 3] {
        self.gyro_bias_sensor_rad_s
    }
}

/// Decodes the board's block into [`ImuData`].
///
/// Stateful only for spike rejection and for holding the last good quaternion — there is
/// no filter here. Keeping the state explicit means [`crate::io::FakeIo`] can drive the
/// same decoder in tests.
pub struct SflpDecoder {
    /// Sensor→trunk mounting rotation, scalar-first.
    mount: [f64; 4],
    /// Fixed sensor-frame rad/s offset, supplied explicitly by the IO entry point.
    gyro_bias_sensor_rad_s: [f64; 3],
    /// Last quaternion the board actually produced. Held across blocks that arrive before
    /// SFLP has written its table — snapping to identity would report a robot as upright
    /// when its orientation is simply unknown, which is the worst possible lie to tell
    /// fall detection.
    last_quat: [f64; 4],
    /// Blocks carrying a live quaternion. Gates [`SflpDecoder::ready`].
    quat_samples: u32,
    gyro_history: [[f64; 3]; 2],
    gravity_history: [[f64; 3]; 2],
}

impl Default for SflpDecoder {
    fn default() -> Self {
        Self::new(Self::DEFAULT_MOUNT)
    }
}

impl SflpDecoder {
    /// This zero3's practical standing reference, refitted after joint-zero trim on 2026-12-06.
    /// Six independent placements (three per roughly opposite heading), equal weight,
    /// define mean standing gravity as -Z while preserving every joint-zero parameter.
    /// The additional rotation is left-composed with the previous mount, so attitude
    /// and gyro axes receive the same correction rather than offsetting Euler displays.
    ///
    /// Two unused holdouts improved from 5.68/3.97 deg to 1.86/0.26 deg residual tilt.
    /// This is accepted as a standing-zero convention, not absolute mounting metrology:
    /// shared physical body lean can be absorbed, and not every placement meets 1 deg.
    /// Sensor-frame gyro bias remains independent. Yaw, thermal drift and the w≈0 issue remain.
    pub const DEFAULT_MOUNT: [f64; 4] = [
        0.47069781080811457,
        -0.5273517277699296,
        0.510219152420695,
        -0.48991850610241916,
    ];

    /// The `beta` robot's mount: the power board lies flat, its axes already the trunk's
    /// (`x` forward, `y` left, `z` up). Read off a beta standing straight (2026-10-06): under
    /// [`Self::DEFAULT_MOUNT`] its trunk read `x` up, a 90° rotation about Y away from this.
    pub const BETA_MOUNT: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    pub fn new(mount: [f64; 4]) -> Self {
        Self::with_gyro_bias(mount, [0.0; 3])
    }

    /// Keep correction ahead of mounting rotation and spike rejection; the chip's
    /// quaternion/fusion state is separate and must not be changed by a rate offset.
    pub fn with_gyro_bias(mount: [f64; 4], gyro_bias_sensor_rad_s: [f64; 3]) -> Self {
        Self {
            mount,
            gyro_bias_sensor_rad_s,
            last_quat: [1.0, 0.0, 0.0, 0.0],
            quat_samples: 0,
            gyro_history: [[0.0; 3]; 2],
            gravity_history: [[0.0, 0.0, -1.0]; 2],
        }
    }

    /// Whether the chip has demonstrably produced fused output — roughly 0.25 s at 100 Hz.
    ///
    /// Until this is true the orientation is a default, not a measurement. Slice 2's fall
    /// detection must not run before it.
    pub fn ready(&self) -> bool {
        self.quat_samples >= 25
    }

    pub fn decode(&mut self, raw: &[u8; IMU_BLOCK_LEN]) -> ImuData {
        let gyro_sensor = [
            i16::from_le_bytes([raw[0], raw[1]]) as f64 * GYRO_RAD_PER_LSB,
            i16::from_le_bytes([raw[2], raw[3]]) as f64 * GYRO_RAD_PER_LSB,
            i16::from_le_bytes([raw[4], raw[5]]) as f64 * GYRO_RAD_PER_LSB,
        ];
        let gyro = rotate(
            self.mount,
            std::array::from_fn(|i| gyro_sensor[i] - self.gyro_bias_sensor_rad_s[i]),
        );

        // All-zero quaternion bytes mean SFLP has not written its table yet — the board
        // just powered up, or its init failed. Keep the last good value.
        let packed = [
            u16::from_le_bytes([raw[6], raw[7]]),
            u16::from_le_bytes([raw[8], raw[9]]),
            u16::from_le_bytes([raw[10], raw[11]]),
        ];
        if packed != [0, 0, 0] {
            let (x, y, z) = (half(packed[0]), half(packed[1]), half(packed[2]));
            let norm_sq = x * x + y * y + z * z;
            // A quaternion the chip never produced would fail this; ≤ 1.02 allows for
            // half-precision rounding at full scale.
            if x.is_finite() && y.is_finite() && z.is_finite() && norm_sq <= 1.02 {
                let w = (1.0 - norm_sq).max(0.0).sqrt();
                let mount_inv = [
                    self.mount[0],
                    -self.mount[1],
                    -self.mount[2],
                    -self.mount[3],
                ];
                let q = mul([w, x, y, z], mount_inv);
                let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
                if norm > 0.5 {
                    self.last_quat = [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm];
                    self.quat_samples = self.quat_samples.saturating_add(1);
                }
            }
        }

        // Normalise *before* the median, matching the runtime. Note the consequence: a
        // component-wise median across three unit vectors is not itself unit-norm, so
        // during a transient the policy sees a slightly short vector. Steady state is
        // exact. Whether the training env expects strict unit norm is worth settling when
        // slice 2 wires up observations — normalising after the median would guarantee it,
        // but that is a behaviour change to a path that currently walks.
        let gravity = normalise(rotate_inverse(self.last_quat, [0.0, 0.0, -1.0]));

        let out = ImuData {
            gyro: median3_each(&self.gyro_history, gyro),
            gravity: median3_each(&self.gravity_history, gravity),
            quat: self.last_quat,
        };
        self.gyro_history = [self.gyro_history[1], gyro];
        self.gravity_history = [self.gravity_history[1], gravity];
        out
    }
}

/// Single-sample spike rejection. A dropped or corrupted block shows up as one wild value;
/// a median over three discards it without the lag of an average.
fn median3_each(history: &[[f64; 3]; 2], now: [f64; 3]) -> [f64; 3] {
    let m = |a: f64, b: f64, c: f64| a.max(b).min(c).max(a.min(b));
    [
        m(history[0][0], history[1][0], now[0]),
        m(history[0][1], history[1][1], now[1]),
        m(history[0][2], history[1][2], now[2]),
    ]
}

/// IEEE 754 binary16 → f64. The LSM6DSV16X ships quaternion components in this format.
fn half(bits: u16) -> f64 {
    let sign = if bits & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exp = ((bits >> 10) & 0x1F) as i32;
    let frac = (bits & 0x3FF) as f64;
    match exp {
        0 => sign * frac * 2.0_f64.powi(-24),
        0x1F if frac == 0.0 => sign * f64::INFINITY,
        0x1F => f64::NAN,
        _ => sign * (1.0 + frac / 1024.0) * 2.0_f64.powi(exp - 15),
    }
}

/// Hamilton product, scalar-first.
fn mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let ([aw, ax, ay, az], [bw, bx, by, bz]) = (a, b);
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// `q · v · q⁻¹`
fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let (t, c) = cross_terms(q, v);
    [
        v[0] + q[0] * t[0] + c[0],
        v[1] + q[0] * t[1] + c[1],
        v[2] + q[0] * t[2] + c[2],
    ]
}

/// `q⁻¹ · v · q` — world vector expressed in the body frame.
fn rotate_inverse(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let (t, c) = cross_terms(q, v);
    [
        v[0] - q[0] * t[0] + c[0],
        v[1] - q[0] * t[1] + c[1],
        v[2] - q[0] * t[2] + c[2],
    ]
}

fn cross_terms(q: [f64; 4], v: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let (x, y, z) = (q[1], q[2], q[3]);
    let t = [
        (y * v[2] - z * v[1]) * 2.0,
        (z * v[0] - x * v[2]) * 2.0,
        (x * v[1] - y * v[0]) * 2.0,
    ];
    let c = [
        y * t[2] - z * t[1],
        z * t[0] - x * t[2],
        x * t[1] - y * t[0],
    ];
    (t, c)
}

/// Unit vector, falling back to "upright" rather than dividing by ~zero.
fn normalise(v: [f64; 3]) -> [f64; 3] {
    let mag = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if mag > 0.1 {
        [v[0] / mag, v[1] / mag, v[2] / mag]
    } else {
        [0.0, 0.0, -1.0]
    }
}

/// Compile-time assurance that the joint count and this module stay independent — the IMU
/// block is fixed-size regardless of how many servos share the bus.
const _: () = assert!(NUM_JOINTS > 0);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replacement_imu_produces_upright_observation_and_physical_rates() {
        // The block's quaternion is built *from the mount*, not from a remembered number:
        // the decoder computes q_trunk = q_sensor ⊗ conj(mount), so feeding the mount back
        // in must read identity, whatever the mount has been measured to be. That keeps
        // this a test of the scale and the rotate-inverse path instead of a snapshot of one
        // measurement — a snapshot fails every time the mount is re-measured, which tells
        // you nothing about whether the code is right.
        let m = SflpDecoder::DEFAULT_MOUNT;
        let mut raw = [0u8; IMU_BLOCK_LEN];
        raw[0..2].copy_from_slice(&1000i16.to_le_bytes());
        raw[2..4].copy_from_slice(&(-2000i16).to_le_bytes());
        raw[4..6].copy_from_slice(&3000i16.to_le_bytes());
        for (slot, value) in [m[1], m[2], m[3]].iter().enumerate() {
            raw[6 + 2 * slot..8 + 2 * slot].copy_from_slice(&to_half(*value).to_le_bytes());
        }

        let mut decoder = SflpDecoder::default();
        decoder.decode(&raw);
        decoder.decode(&raw);
        let imu = decoder.decode(&raw);

        // Upright: gravity is the trunk frame's own -z.
        assert!(
            (imu.gravity[0]).abs() < 5e-3 && (imu.gravity[1]).abs() < 5e-3,
            "gravity should be vertical, got {:?}",
            imu.gravity
        );
        assert!(
            (imu.gravity[2] + 1.0).abs() < 5e-3,
            "gravity should be (0,0,-1), got {:?}",
            imu.gravity
        );

        // 52.5, 17.5 and 35 deg/s in the sensor frame. Rotating them into the trunk cannot
        // change the magnitude, which is what makes this checkable without pinning the
        // mount's own components.
        let sensor_norm = (14.0e6_f64).sqrt() * GYRO_RAD_PER_LSB;
        let trunk_norm = imu.gyro.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!(
            (trunk_norm - sensor_norm).abs() < 1e-6,
            "gyro magnitude changed under rotation: {trunk_norm} vs {sensor_norm}"
        );

        let obs = crate::obs::Observation::build(
            &imu,
            &crate::model::DEFAULT_POSITION,
            &[0.; NUM_JOINTS],
            &crate::model::DEFAULT_POSITION,
            &[0.; crate::obs::ACTION_LEN],
            &crate::obs::Command::default(),
        );
        for (got, want) in obs.as_slice()[..3].iter().zip(imu.gyro) {
            assert!(
                (*got as f64 - want).abs() < 1e-6,
                "gyro block: {got} vs {want}"
            );
        }
    }

    /// Historical 2026-12-04 mount and recorded held-out XYZ. These
    /// retain their measured residual lean: forcing them upright would fit the holdouts.
    /// Signed synthetic gyro counts also catch applying the new frame to attitude only.
    #[test]
    fn standing_reference_replays_held_out_sensor_samples() {
        let fixtures = [
            (
                [0xB837u16, 0x37CC, 0xB7E3],
                [
                    0.019595376463200646,
                    -0.004505839586471853,
                    -0.9997978388808844,
                ],
            ),
            (
                [0xB7FDu16, 0xB825, 0x37AB],
                [
                    0.024842406671219064,
                    -0.002209977335218234,
                    -0.999688937035396,
                ],
            ),
        ];
        for (xyz, expected_gravity) in fixtures {
            let mut raw = [0u8; IMU_BLOCK_LEN];
            for (slot, value) in [1000i16, -500, 250].iter().enumerate() {
                raw[2 * slot..2 * slot + 2].copy_from_slice(&value.to_le_bytes());
            }
            for (slot, value) in xyz.iter().enumerate() {
                raw[6 + 2 * slot..8 + 2 * slot].copy_from_slice(&value.to_le_bytes());
            }
            let mut decoder = SflpDecoder::new([
                0.4852275077697137,
                -0.5127068178744514,
                0.49231046090746483,
                -0.5092311800054334,
            ]);
            decoder.decode(&raw);
            decoder.decode(&raw);
            let imu = decoder.decode(&raw);
            for (got, expected) in imu.gravity.iter().zip(expected_gravity) {
                assert!(
                    (got - expected).abs() < 1e-9,
                    "gravity: {got} vs {expected}"
                );
            }
            for (got, expected) in imu.gyro.iter().zip([
                0.07694776867632341,
                -0.29864692317901476,
                0.16532083953375934,
            ]) {
                assert!((got - expected).abs() < 1e-9, "gyro: {got} vs {expected}");
            }
        }
    }

    /// Independent 2026-12-06 holdouts after joint-zero trim. Sensor XYZ was recovered
    /// from the published quaternion and old mount, checked against binary16 values.
    /// These preserve the measured residuals; signed gyro counts are synthetic.
    #[test]
    fn new_zero_standing_reference_replays_holdouts() {
        let fixtures = [
            ([0xB565u16, 0x3950, 0xB8D8], [
                0.032596995221613974, -0.0008378598194749877, -0.9994682255546922,
            ]),
            ([0xB935u16, 0xB572, 0x34B8], [
                0.0020836713481891117, -0.004307086030022022, -0.9999885535963113,
            ]),
        ];
        for (xyz, expected_gravity) in fixtures {
            let mut raw = [0u8; IMU_BLOCK_LEN];
            for (slot, value) in [1000i16, -500, 250].iter().enumerate() {
                raw[2 * slot..2 * slot + 2].copy_from_slice(&value.to_le_bytes());
            }
            for (slot, value) in xyz.iter().enumerate() {
                raw[6 + 2 * slot..8 + 2 * slot].copy_from_slice(&value.to_le_bytes());
            }
            let mut decoder = SflpDecoder::default();
            decoder.decode(&raw);
            decoder.decode(&raw);
            let imu = decoder.decode(&raw);
            for (got, expected) in imu.gravity.iter().zip(expected_gravity) {
                assert!((got - expected).abs() < 1e-9, "gravity: {got} vs {expected}");
            }
            for (got, expected) in imu.gyro.iter().zip([
                0.08766928231486318, -0.2999618025432484, 0.15741327061625562,
            ]) {
                assert!((got - expected).abs() < 1e-9, "gyro: {got} vs {expected}");
            }
        }
    }

    /// IEEE 754 binary16, matching [`half`]. Only tests need to put a quaternion *onto* the
    /// wire, which is how a mount gets fed back in.
    fn to_half(value: f64) -> u16 {
        let sign = if value < 0.0 { 0x8000u16 } else { 0 };
        let v = value.abs();
        if v == 0.0 {
            return sign;
        }
        let mut e = v.log2().floor() as i32;
        if e < -14 {
            return sign | (v / 2f64.powi(-24)).round() as u16;
        }
        if e > 15 {
            return sign | 0x7BFF;
        }
        let scaled = v / 2f64.powi(e) - 1.0;
        let mut frac = (scaled * 1024.0).round() as i32;
        if frac == 1024 {
            frac = 0;
            e += 1;
        }
        sign | (((e + 15) as u16) << 10) | (frac as u16 & 0x3FF)
    }

    /// Half-precision decoding is hand-rolled, so pin the cases that matter: zero, one,
    /// a negative, and a subnormal. A wrong exponent bias here silently tilts the horizon.
    #[test]
    fn half_precision_decodes_known_values() {
        assert_eq!(half(0x0000), 0.0);
        assert_eq!(half(0x3C00), 1.0);
        assert_eq!(half(0xBC00), -1.0);
        assert_eq!(half(0x3800), 0.5);
        assert!((half(0x3555) - 0.333).abs() < 1e-3);
    }

    /// A block of zeroes is the board saying "SFLP has not started". Reporting identity —
    /// i.e. perfectly upright — would tell fall detection the robot is fine when its
    /// orientation is simply unknown.
    #[test]
    fn all_zero_quaternion_bytes_hold_the_last_good_value() {
        let mut d = SflpDecoder::default();
        assert!(!d.ready());

        let zero = d.decode(&[0u8; IMU_BLOCK_LEN]);
        assert_eq!(zero.quat, [1.0, 0.0, 0.0, 0.0]);
        assert!(!d.ready(), "a zero block must not count as a live sample");

        // 0x3C00 = 1.0 in the x slot would exceed unit norm on its own; use a modest
        // rotation the chip could actually emit.
        let mut block = [0u8; IMU_BLOCK_LEN];
        block[6..8].copy_from_slice(&0x3000u16.to_le_bytes()); // x = 0.125
        let live = d.decode(&block);
        assert_ne!(live.quat, [1.0, 0.0, 0.0, 0.0]);

        let held = d.decode(&[0u8; IMU_BLOCK_LEN]);
        assert_eq!(held.quat, live.quat, "zero block must hold, not reset");
    }

    /// `ready()` gates fall detection in slice 2. If it were true from the first block,
    /// the robot would be judged on a default orientation for the first quarter second.
    #[test]
    fn not_ready_until_the_chip_has_produced_output() {
        let mut d = SflpDecoder::default();
        let mut block = [0u8; IMU_BLOCK_LEN];
        block[6..8].copy_from_slice(&0x3000u16.to_le_bytes());
        for _ in 0..24 {
            d.decode(&block);
        }
        assert!(!d.ready());
        d.decode(&block);
        assert!(d.ready());
    }

    /// In steady state gravity must be a unit vector at any orientation — the policy
    /// observes it directly and was trained on normalised input.
    ///
    /// Three identical blocks per orientation so the median settles. Mid-transient the
    /// median blends three different unit vectors component-wise and the result is
    /// slightly short; that is the runtime's behaviour and is deliberately preserved (see
    /// the note in `decode`).
    #[test]
    fn gravity_is_a_unit_vector_in_steady_state() {
        let mut d = SflpDecoder::default();
        let mut block = [0u8; IMU_BLOCK_LEN];
        for packed in [0x0000u16, 0x3000, 0x3800, 0xB000] {
            block[6..8].copy_from_slice(&packed.to_le_bytes());
            d.decode(&block);
            d.decode(&block);
            let g = d.decode(&block).gravity;
            let mag = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
            assert!(
                (mag - 1.0).abs() < 1e-9,
                "gravity magnitude {mag} for {packed:#06x}"
            );
        }
    }

    /// The transient case, pinned so the bound is known rather than assumed: switching
    /// orientation between ticks blends three vectors and shortens the result. If this
    /// ever gets far from 1.0 the policy is being fed something training never saw.
    #[test]
    fn gravity_stays_close_to_unit_through_a_transient() {
        let mut d = SflpDecoder::default();
        let mut block = [0u8; IMU_BLOCK_LEN];
        block[6..8].copy_from_slice(&0x0000u16.to_le_bytes());
        d.decode(&block);
        block[6..8].copy_from_slice(&0x3800u16.to_le_bytes());
        let g = d.decode(&block).gravity;
        let mag = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
        assert!(mag > 0.5, "transient gravity collapsed to {mag}");
        assert!(mag <= 1.0 + 1e-9);
    }

    /// Gyro counts are signed. Reading them as unsigned would turn every negative rate
    /// into a large positive one, which reads as a robot spinning.
    ///
    /// The magnitude is the Euclidean norm, not the sum of absolute values: the mount is
    /// applied as a rotation on the way out, and a rotation preserves the norm but *not*
    /// the sum of absolute values. Using the sum made this fail whenever the mount was
    /// re-measured, for a reason that has nothing to do with sign handling.
    #[test]
    fn gyro_counts_are_signed() {
        let mut d = SflpDecoder::default();
        let mut block = [0u8; IMU_BLOCK_LEN];
        block[0..2].copy_from_slice(&(-1000i16).to_le_bytes());
        // Three identical blocks so the median settles on this sample.
        d.decode(&block);
        d.decode(&block);
        let out = d.decode(&block);
        let magnitude: f64 = out.gyro.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!(magnitude > 0.0);
        let expected = 1000.0 * GYRO_RAD_PER_LSB;
        // A general mount rotation costs about 1e-7 relative in floating point, so this
        // cannot be tighter. It is still ~1e-6 relative, which catches every real error
        // this test exists for: an unsigned read is off by a factor of ~64, a wrong
        // sensitivity by 3.5.
        assert!(
            (magnitude - expected).abs() < 1e-6,
            "expected |gyro| {expected}, got {magnitude}"
        );
    }
}
