//! Startup-only per-device calibration. A bus recovery reuses the frozen coefficient.
use std::path::Path;
use std::sync::OnceLock;

use duck_control::imu::GyroCalibration;
use robotd_params::board::Board;

const PATH: &str = "/etc/robot/imu-calibration.json";

pub(crate) fn load(path: &Path, board: Board) -> Result<Option<[f64; 3]>, String> {
    if board != Board::Zero3 {
        return Ok(None);
    }
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e.to_string()),
    };
    GyroCalibration::parse(&text, board.label()).map(|c| Some(c.bias_sensor_rad_s()))
}

pub(crate) fn gyro_bias(board: Board) -> [f64; 3] {
    if board != Board::Zero3 {
        return [0.0; 3];
    }
    static BIAS: OnceLock<[f64; 3]> = OnceLock::new();
    *BIAS.get_or_init(|| match load(Path::new(PATH), board) {
        Ok(Some(bias)) => {
            tracing::info!(path = PATH, gyro_bias_sensor_rad_s = ?bias, "IMU gyro calibration loaded");
            bias
        }
        Ok(None) => {
            tracing::info!(path = PATH, "IMU gyro calibration missing; using zero correction");
            [0.0; 3]
        }
        Err(error) => {
            tracing::warn!(path = PATH, %error, "IMU gyro calibration invalid; using zero correction until restart");
            [0.0; 3]
        }
    })
}
