//! Bounded production IO + observation verification, with no inference or device writes.
//! robotd must be stopped; usage: imu-observation-check [PORT] [SECONDS] [fast]
use duck_control::{bus::DynamixelIo, obs::{Command, Observation, ACTION_LEN},
                   model::DEFAULT_POSITION, RobotIo};
use std::{error::Error, time::{Duration, Instant}};

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let seconds: u64 = args.get(1).map(String::as_str).unwrap_or("20").parse()?;
    if args.len() > 3 || !(1..=120).contains(&seconds)
        || args.get(2).is_some_and(|s| s != "fast") {
        return Err("usage: imu-observation-check [PORT] [1..120 SECONDS] [fast]".into());
    }
    let state = std::process::Command::new("systemctl").args(["is-active", "robotd"]).output()?;
    if String::from_utf8_lossy(&state.stdout).trim() != "inactive" {
        return Err("robotd must be inactive; this program does not stop or modify it".into());
    }
    let _capture = duck_control::diagnostic::start_from_env()?;
    let mut io = DynamixelIo::open(args.first().map(String::as_str).unwrap_or("/dev/ttyS2"), args.len()==3)?;
    if !io.imu_answers()? {
        return Err("replacement IMU did not answer Protocol1 PING".into());
    }
    println!("{}", serde_json::json!({"kind":"meta", "mode":"read_only_no_policy",
        "gyro_rad_per_lsb":0.0175*std::f64::consts::PI/180.,
        "mount":"trunk=[sensorZ,-sensorX,-sensorY]", "duration_s":seconds,
        "home":DEFAULT_POSITION,"command":"zero","previous_action":"zero",
        "observation_source":"production RobotIo + SflpDecoder + Observation::build"}));
    let start = Instant::now();
    let mut deadline = start;
    let mut ok = 0;
    let mut errors = 0;
    while start.elapsed() < Duration::from_secs(seconds) {
        let guard = std::path::Path::new("/sys/fs/cgroup/system.slice/robotd.service/cgroup.procs");
        if guard.exists() && !std::fs::read_to_string(guard)?.trim().is_empty() {
            return Err("robotd started; releasing the UART".into());
        }
        if let Some(left) = deadline.checked_duration_since(Instant::now()) {std::thread::sleep(left);}
        duck_control::diagnostic::begin_tick(duck_control::diagnostic::now_ns());
        let began = Instant::now();
        match io.read() {
            Ok(s) => {
                let obs = Observation::build(&s.imu, &s.positions, &s.velocities,
                    &DEFAULT_POSITION, &[0.; ACTION_LEN], &Command::default());
                println!("{}", serde_json::json!({"kind":"sample","t":start.elapsed().as_secs_f64(),
                    "read_ms":began.elapsed().as_secs_f64()*1000., "ready":io.imu_ready(),
                    "gyro":s.imu.gyro,"gravity":s.imu.gravity,"quat":s.imu.quat,
                    "positions":s.positions,"velocities":s.velocities,"observation":obs.as_slice(),
                    "stale_run":io.imu_stale().run}));
                ok += 1;
            }
            Err(e) => {errors += 1; println!("{}", serde_json::json!({"kind":"read_error",
                "t":start.elapsed().as_secs_f64(),"read_ms":began.elapsed().as_secs_f64()*1000.,"error":e.to_string()}));}
        }
        deadline += Duration::from_millis(20);
        if deadline < Instant::now() {deadline = Instant::now()+Duration::from_millis(20);}
    }
    println!("{}", serde_json::json!({"kind":"end","ok":ok,"errors":errors,"policy_executed":false,"device_writes":0}));
    if ok == 0 {return Err("no complete sensor reads".into());}
    Ok(())
}
