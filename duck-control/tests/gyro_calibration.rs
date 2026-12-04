//! Signed-rate fixtures catch subtracting in the wrong frame or removing real motion.
use duck_control::imu::{GyroCalibration, SflpDecoder};

const LSB: f64 = 0.0175 * std::f64::consts::PI / 180.0;
const CONFIG: &str = r#"{"version":1,"board":"zero3","sensor":"lsm6dsv16x","gyro_bias_sensor_rad_s":[0.0013553448961419463,0.0034651362207289756,0.011257005131459228]}"#;

#[test]
fn fixed_bias_removes_stationary_offset_and_preserves_signed_motion() {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let mount = [h, 0.0, 0.0, h]; // +90 degrees Z: x -> y, y -> -x.
    let bias_counts = [10i16, -20, 30];
    let bias = bias_counts.map(|v| v as f64 * LSB);
    for (motion, expected) in [
        ([0i16, 0, 0], [0.0, 0.0, 0.0]),
        ([200, -300, 400], [300.0 * LSB, 200.0 * LSB, 400.0 * LSB]),
        (
            [-200, 300, -400],
            [-300.0 * LSB, -200.0 * LSB, -400.0 * LSB],
        ),
    ] {
        let mut raw = [0u8; 12];
        for i in 0..3 {
            raw[2 * i..2 * i + 2].copy_from_slice(&(bias_counts[i] + motion[i]).to_le_bytes());
        }
        raw[6..8].copy_from_slice(&0x3000u16.to_le_bytes()); // valid live quaternion.
        let mut calibrated = SflpDecoder::with_gyro_bias(mount, bias);
        let mut original = SflpDecoder::new(mount);
        for _ in 0..4 {
            let corrected = calibrated.decode(&raw);
            let untouched = original.decode(&raw);
            assert_eq!(
                corrected.quat, untouched.quat,
                "bias must not modify SFLP attitude"
            );
            assert_eq!(corrected.gravity, untouched.gravity);
        }
        let imu = calibrated.decode(&raw);
        for i in 0..3 {
            assert!((imu.gyro[i] - expected[i]).abs() < 1e-12);
        }
        let obs = duck_control::obs::Observation::build(
            &imu,
            &duck_control::DEFAULT_POSITION,
            &[0.; duck_control::NUM_JOINTS],
            &duck_control::DEFAULT_POSITION,
            &[0.; duck_control::obs::ACTION_LEN],
            &duck_control::obs::Command::default(),
        );
        for i in 0..3 {
            assert!((obs.as_slice()[i] as f64 - expected[i]).abs() < 1e-7);
        }
    }
}

#[test]
fn calibration_parser_pins_frame_units_and_device_scope() {
    let c = GyroCalibration::parse(CONFIG, "zero3").unwrap();
    assert_eq!(
        c.bias_sensor_rad_s(),
        [
            0.0013553448961419463,
            0.0034651362207289756,
            0.011257005131459228
        ]
    );
    assert!(GyroCalibration::parse(CONFIG, "beta").is_err());
    assert!(GyroCalibration::parse(CONFIG, "face-board-v1").is_err());
}

#[test]
fn malformed_coefficients_cannot_silently_change_policy_inputs() {
    for invalid in [
        CONFIG.replace("\"version\":1", "\"version\":2"),
        CONFIG.replace("\"version\":1", "\"version\":true"),
        CONFIG.replace("\"version\":1", "\"version\":1,\"version\":1"),
        CONFIG.replace("\"zero3\"", "\"beta\""),
        CONFIG.replace("\"lsm6dsv16x\"", "\"other\""),
        CONFIG.replace("0.0013553448961419463", "0.10001"),
        CONFIG.replace("0.0013553448961419463", "-0.10001"),
        CONFIG.replace("0.0013553448961419463", "null"),
        CONFIG.replace("0.0013553448961419463", "NaN"),
        CONFIG.replace("0.0013553448961419463", "1e999"),
        CONFIG.replace("0.0013553448961419463", "true"),
        CONFIG.replace("0.011257005131459228", "0.01,0.02"),
        CONFIG.replace("\"version\":1,", ""),
        CONFIG.replace("\"version\":1", "\"version\":1,\"typo\":0"),
    ] {
        assert!(
            GyroCalibration::parse(&invalid, "zero3").is_err(),
            "accepted {invalid}"
        );
    }
}
