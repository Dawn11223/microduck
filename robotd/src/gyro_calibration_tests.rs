//! File IO belongs at startup, not inside the 50 Hz decoder.
use crate::imu_calibration::load;
use robotd_params::board::Board;

#[test]
fn optional_calibration_load_is_explicit_and_board_scoped() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("imu.json");
    assert_eq!(load(&path, Board::Zero3).unwrap(), None);
    std::fs::write(&path, r#"{"version":1,"board":"zero3","sensor":"lsm6dsv16x","gyro_bias_sensor_rad_s":[0.001,-0.002,0.003]}"#).unwrap();
    assert_eq!(
        load(&path, Board::Zero3).unwrap(),
        Some([0.001, -0.002, 0.003])
    );
    assert_eq!(load(&path, Board::Beta).unwrap(), None);
    assert_eq!(load(&path, Board::FaceBoardV1).unwrap(), None);
    std::fs::write(&path, "{broken").unwrap();
    assert!(load(&path, Board::Zero3).is_err());
    assert!(load(dir.path(), Board::Zero3).is_err());
}
