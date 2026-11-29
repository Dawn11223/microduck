//! The Dynamixel bus.
//!
//! A Protocol 1 READ of the replacement IMU, followed by a Protocol 2 `sync_read`
//! of all 15 servos and a `sync_write` of goal positions. Both protocols share one
//! exclusively opened UART and are always used sequentially by its owner.
//!
//! Every sync read here is a **fast** sync read (protocol 2.0 instruction 0x8A): the devices
//! append their answers to one status packet from the broadcast id instead of each sending
//! its own, which drops fifteen packet headers and fifteen bus turnarounds from the tick.
//! `bus.fast_sync_read` in `robotd.toml` turns it off for a robot whose devices do not
//! implement the instruction. See [`open_controller`].
//!
//! Battery and thermals are the one thing that does not fit that shape: they live at registers
//! outside the block the tick fetches, so [`RobotIo::slow_sensors`] is a transaction of its
//! own, meant to be called about once a second rather than every tick.
//!
//! Written against `rustypot`, but the *numbers* — conversion factors and the EEPROM
//! registers asserted at startup — come from `microduck_runtime`, where they were arrived
//! at against real hardware. See [`crate::model`].

use std::f64::consts::PI;
use std::time::Duration;

use rustypot::servo::dynamixel::xl330::Xl330Controller;

use crate::imu::{IMU_BLOCK_LEN, IMU_LIVE_BLOCK_LEN, IMU_READ_ADDR, SflpDecoder};
use crate::io::{ImuStale, IoError, JointTargets, Result, RobotIo, Sensors, SlowSensors};
use crate::model::{
    BAUD_RATE, CURRENT_LIMIT_MA, EXPECTED_REGISTERS, FACTORY_BAUD_RATE, FACTORY_ID,
    IMPACT_GUARD_ENABLE_FIRMWARE, IMU_DXL_ID, ImpactGuard, JOINT_IDS, JOINT_NAMES, NUM_JOINTS,
    homing_offset,
};

/// Start of the contiguous block read every tick: `present_pwm`, `present_current`,
/// `present_velocity`, `present_position`. IMU data is at its own Protocol 1 address.
const READ_ADDR: u8 = 124;
const READ_LEN: u8 = 12;

/// 0.229 rev/min per count, in rad/s.
const RAD_PER_SEC_PER_COUNT: f64 = 0.229 * (2.0 * PI / 60.0);

/// The second, slower block: `present_input_voltage` (144, `u16`) then `present_temperature`
/// (146, `u8`). Three bytes covers both, so voltage and thermals cost *one* extra transaction
/// between them rather than two — see [`RobotIo::slow_sensors`].
///
/// It starts eight bytes past the end of the tick's block, which is why it cannot simply be
/// folded into [`READ_LEN`]: the gap is `velocity_trajectory`/`position_trajectory`, twelve
/// bytes nothing here wants, and a servo answering a 22-byte read every tick would cost more
/// bus time than the two transactions do.
const SLOW_READ_ADDR: u8 = 144;
const SLOW_READ_LEN: u8 = 3;

/// `hardware_error_status`, one byte — see [`RobotIo::hardware_errors`].
const HARDWARE_ERROR_ADDR: u8 = 70;

/// The impact guard's state, one byte — see [`RobotIo::impact_guard`].
const IMPACT_GUARD_ADDR: u8 = 66;

/// V4's Impact Guard Enable, one byte, 0 off or 1 on — see [`IMPACT_GUARD_ENABLE_FIRMWARE`].
const IMPACT_GUARD_ENABLE_ADDR: u8 = 67;

/// `model_number` (0, `u16`) through `firmware_version` (6, `u8`): seven bytes, once a start.
const IDENTITY_ADDR: u8 = 0;
const IDENTITY_LEN: u8 = 7;

/// `present_input_voltage` counts 0.1 V each.
const VOLTS_PER_COUNT: f64 = 0.1;

/// A healthy 16-device read completes well inside this. Capping it means a missing device
/// costs a bounded hiccup rather than stalling the loop on the serial driver's default.
const READ_TIMEOUT: Duration = Duration::from_millis(30);
/// Per-read timeout for the small IMU reply; do not copy the diagnostic 100ms wait
/// into the 20ms control period. A failed transaction uses existing dropped-read handling.
const IMU_READ_TIMEOUT: Duration = Duration::from_millis(4);

/// How long a servo is off the bus after a REBOOT before it answers again — "a few hundred
/// milliseconds" per [`RobotIo::reboot`], with margin. Pinging too early would read a servo
/// that is merely still booting as one whose flash failed, and fail an adoption that worked.
const REBOOT_SETTLE: Duration = Duration::from_millis(500);

/// Pause after each EEPROM write. The servo acknowledges before the cell is necessarily
/// committed, and the writes here happen once per motor swap, so waiting costs nothing and
/// removes the one race the datasheet leaves open.
const EEPROM_SETTLE: Duration = Duration::from_millis(20);

/// Run of consecutive stale reads at which the journal says something.
///
/// 25 reads is half a second at 50 Hz — the same span [`SflpDecoder::ready`] waits for before
/// it will call the chip's output a measurement, and far longer than any ordinary hiccup. Below
/// it the tracker stays quiet on purpose: warning on the very first repeated block is what
/// taught everyone to ignore this message. Kept in step with `ImuHealth::FROZEN_RUN`, which is
/// where the same threshold is applied to the health report — this crate is the hardware layer
/// and deliberately does not depend on the IPC vocabulary, so the number lives in both places.
const STALE_RUN_WARN: u64 = 25;

/// Detects an IMU board that answers without refreshing, by remembering the last block.
///
/// Split out from the read path so it can be tested without a serial port: the fault it
/// describes is one nothing else on the robot reports, and it would otherwise be verifiable
/// only against broken hardware.
#[derive(Debug, Default)]
struct StaleImuTracker {
    /// `None` until the first block. A fixed initial value cannot work here: it would have to
    /// be all zeros, and an all-zero block is exactly what a board whose SFLP table is still
    /// empty sends — scoring a stale read against a predecessor that never existed.
    last: Option<[u8; IMU_LIVE_BLOCK_LEN]>,
    stale: ImuStale,
}

impl StaleImuTracker {
    /// Records one block and returns the length of the run it belongs to — 0 when the block is
    /// fresh, which is the overwhelmingly common answer.
    fn observe(&mut self, block: &[u8; IMU_LIVE_BLOCK_LEN]) -> u64 {
        if self.last.replace(*block) == Some(*block) {
            self.stale.total = self.stale.total.saturating_add(1);
            self.stale.run = self.stale.run.saturating_add(1);
        } else {
            self.stale.run = 0;
        }
        self.stale.run
    }
}

pub struct DynamixelIo {
    controller: Xl330Controller,
    /// Duplicated descriptor, not a second open. No independent reader/thread.
    /// Option permits dropping both descriptors before a factory-baud reopen.
    imu_port: Option<Box<dyn serialport::SerialPort>>,
    /// Kept so the port can be reopened at the factory baud rate: `rustypot` owns the serial
    /// handle outright and offers no way to change its speed in place.
    port: String,
    /// Kept for the same reason as `port`: [`Self::reopen`] builds a new controller, and one
    /// built without this would silently drop back to a plain sync read for the rest of the
    /// process — a motor swap quietly halving the tick's bus budget.
    fast_sync_read: bool,
    /// `bus.impact_guard*`: the settings the register check asserts on the guard's firmwares.
    impact_guard: ImpactGuard,
    /// `bus.current_limit_ma`: the `current_limit` and `goal_current` the register check asserts.
    current_limit_ma: u16,
    /// Servos on [`IMPACT_GUARD_ENABLE_FIRMWARE`], found by the register check: every torque on
    /// sets their guard switch first.
    guard_switch: Vec<u8>,
    imu: SflpDecoder,
    /// Blocks identical to their predecessor. The read succeeded but the board handed back
    /// the same sample, which means the policy is being fed dead orientation data — a
    /// failure that is invisible unless someone counts it. Known to happen.
    stale_imu: StaleImuTracker,
}

impl DynamixelIo {
    /// Open the bus. `fast_sync_read` is `bus.fast_sync_read` from `robotd.toml` — see
    /// [`open_controller`] for what it costs to have wrong.
    pub fn open(port: &str, fast_sync_read: bool) -> Result<Self> {
        let (controller, imu_port) = open_controller(port, BAUD_RATE, fast_sync_read)?;

        Ok(Self {
            controller,
            imu_port: Some(imu_port),
            port: port.to_owned(),
            fast_sync_read,
            impact_guard: ImpactGuard::DEFAULT,
            current_limit_ma: CURRENT_LIMIT_MA,
            guard_switch: Vec::new(),
            imu: SflpDecoder::default(),
            stale_imu: StaleImuTracker::default(),
        })
    }

    /// The impact guard settings `robotd.toml` asks for: [`ImpactGuard::DEFAULT`] unless told
    /// otherwise, or [`ImpactGuard::OFF`]. Applied by [`Self::check_registers`], so call it before.
    pub fn set_impact_guard(&mut self, guard: ImpactGuard) {
        self.impact_guard = guard;
    }

    /// The `current_limit` and `goal_current` `robotd.toml` asks for, mA. Applied by
    /// [`Self::check_registers`], so call it before.
    pub fn set_current_limit(&mut self, ma: u16) {
        self.current_limit_ma = ma;
    }

    /// The body IMU's sensor→trunk mount, which is the robot's ([`SflpDecoder::DEFAULT_MOUNT`]
    /// for a `zero3`, [`SflpDecoder::BETA_MOUNT`] for a `beta`). Starts the decoder afresh, so
    /// call it right after [`Self::open`], before the first read.
    pub fn set_imu_mount(&mut self, mount: [f64; 4]) {
        self.imu = SflpDecoder::new(mount);
    }

    /// Assert — and correct — the EEPROM registers the control loop depends on.
    ///
    /// Returns how many needed fixing. A servo that has been factory-reset or swapped in
    /// arrives with `return_delay_time = 250`, which alone would eat 40% of the tick
    /// budget across the bus. Checking costs one read per register at startup and removes
    /// a whole class of "why is it slow on this robot".
    pub fn check_registers(&mut self) -> Result<usize> {
        let mut fixed = 0;
        for &id in &JOINT_IDS {
            fixed += self.check_registers_of(id)?;
        }
        Ok(fixed)
    }

    /// [`Self::check_registers`] for one servo.
    fn check_registers_of(&mut self, id: u8) -> Result<usize> {
        let mut fixed = 0;
        for &(name, want) in EXPECTED_REGISTERS {
            // rustypot returns a Vec even for a single-id read. An empty one means the
            // servo did not answer, which must not be read as "register is fine".
            let raw = match name {
                "return_delay_time" => self.controller.read_return_delay_time(id),
                "baud_rate" => self.controller.read_baud_rate(id),
                "pwm_slope" => self.controller.read_pwm_slope(id),
                "shutdown" => self.controller.read_shutdown(id),
                other => unreachable!("unhandled register {other}"),
            }
            .map_err(|e| IoError::Bus(format!("read {name} on {id}: {e}")))?;

            let got = *raw.first().ok_or(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            })?;

            if got == want {
                continue;
            }
            tracing::warn!(id, register = name, got, want, "correcting motor register");
            match name {
                "return_delay_time" => self.controller.write_return_delay_time(id, want),
                "baud_rate" => self.controller.write_baud_rate(id, want),
                "pwm_slope" => self.controller.write_pwm_slope(id, want),
                "shutdown" => self.controller.write_shutdown(id, want),
                other => unreachable!("unhandled register {other}"),
            }
            .map_err(|e| IoError::Bus(format!("write {name} on {id}: {e}")))?;
            std::thread::sleep(EEPROM_SETTLE);
            fixed += 1;
        }

        // An EEPROM register like the others, so it is written only with torque off, which is how
        // a servo powers up and how a fresh one is adopted.
        let want = homing_offset(id);
        let got = *self
            .controller
            .read_homing_offset(id)
            .map_err(|e| IoError::Bus(format!("read homing_offset on {id}: {e}")))?
            .first()
            .ok_or(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            })?;
        if got != want {
            tracing::warn!(
                id,
                register = "homing_offset",
                got,
                want,
                "correcting motor register"
            );
            self.controller
                .write_homing_offset(id, want)
                .map_err(|e| IoError::Bus(format!("write homing_offset on {id}: {e}")))?;
            std::thread::sleep(EEPROM_SETTLE);
            fixed += 1;
        }

        let got = *self
            .controller
            .read_current_limit(id)
            .map_err(|e| IoError::Bus(format!("read current_limit on {id}: {e}")))?
            .first()
            .ok_or(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            })?;
        let want_ma = self.current_limit_ma;
        if got != want_ma {
            if self.torque_on(id)? {
                tracing::warn!(
                    id,
                    register = "current_limit",
                    got,
                    want = want_ma,
                    "torque is on; correcting at the next start"
                );
            } else {
                tracing::warn!(
                    id,
                    register = "current_limit",
                    got,
                    want = want_ma,
                    "correcting motor register"
                );
                self.controller
                    .write_current_limit(id, want_ma)
                    .map_err(|e| IoError::Bus(format!("write current_limit on {id}: {e}")))?;
                std::thread::sleep(EEPROM_SETTLE);
                // Position control caps the current at Goal Current, which takes Current Limit
                // only at boot or on a mode change: without this the new limit waits for the
                // next power cycle.
                self.controller
                    .write_goal_current(id, want_ma as i16)
                    .map_err(|e| IoError::Bus(format!("write goal_current on {id}: {e}")))?;
                fixed += 1;
            }
        }

        // The guard's settings exist only on its firmware: elsewhere these addresses are unused.
        let firmware = *self
            .controller
            .read_firmware_version(id)
            .map_err(|e| IoError::Bus(format!("read firmware_version on {id}: {e}")))?
            .first()
            .ok_or(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            })?;
        // A swapped-in servo is checked again under the same id, maybe on another firmware.
        self.guard_switch.retain(|&s| s != id);
        if firmware == IMPACT_GUARD_ENABLE_FIRMWARE {
            self.guard_switch.push(id);
        }
        if self.impact_guard.written_to(firmware) {
            for (addr, want) in self.impact_guard.blocks() {
                let got = self
                    .controller
                    .read_raw_data(id, addr, want.len() as u8)
                    .map_err(|e| IoError::Bus(format!("read impact guard {addr} on {id}: {e}")))?;
                if got == want {
                    continue;
                }
                if self.torque_on(id)? {
                    tracing::warn!(
                        id,
                        addr,
                        ?got,
                        ?want,
                        "impact guard: torque is on; setting it at the next start"
                    );
                    continue;
                }
                tracing::warn!(id, addr, ?got, ?want, "setting the impact guard");
                self.controller
                    .write_raw_data(id, addr, want.to_vec())
                    .map_err(|e| IoError::Bus(format!("write impact guard {addr} on {id}: {e}")))?;
                std::thread::sleep(EEPROM_SETTLE);
                fixed += 1;
            }
        }
        Ok(fixed)
    }

    /// Whether `id` has torque on, which makes it refuse an EEPROM write.
    ///
    /// The first start on a new EEPROM value is usually an update restarting `robotd` under a
    /// standing robot. Cutting torque would drop the robot, and failing the check would hold the
    /// loop off the bus: such a write waits for the next start with the servos limp instead.
    fn torque_on(&mut self, id: u8) -> Result<bool> {
        self.controller
            .read_torque_enable(id)
            .map_err(|e| IoError::Bus(format!("read torque_enable on {id}: {e}")))?
            .first()
            .copied()
            .ok_or(IoError::ShortRead {
                what: "register read",
                expected: 1,
                got: 0,
            })
    }

    /// The expected servo IDs that do not answer a ping, in [`JOINT_IDS`] order.
    ///
    /// Fifteen pings, each bounded by [`READ_TIMEOUT`], so about half a second when the servos
    /// are unpowered and a few milliseconds when they are not. Run at startup, where this is what
    /// decides whether [`Self::adopt_replacement`] has anything to do, and by
    /// [`RobotIo::census`] when a running loop's reads start failing — never on a tick.
    pub fn missing_servos(&mut self) -> Result<Vec<u8>> {
        let mut missing = Vec::new();
        for &id in &JOINT_IDS {
            let answered = self
                .controller
                .ping(id)
                .map_err(|e| IoError::Bus(format!("ping {id}: {e}")))?;
            if !answered {
                missing.push(id);
            }
        }
        Ok(missing)
    }

    /// Does the IMU board answer a ping?
    ///
    /// Asked apart from [`Self::missing_servos`] because the census covers servos only, and a
    /// silent IMU board otherwise surfaces as the first [`RobotIo::read`] failing — which, from
    /// outside, looks exactly like no robot at all.
    pub fn imu_answers(&mut self) -> Result<bool> {
        rustypot::DynamixelProtocolHandler::v1()
            .ping(self.imu_port.as_mut().expect("open IMU descriptor").as_mut(), IMU_DXL_ID)
            .map_err(|e| IoError::Bus(format!("ping imu {IMU_DXL_ID}: {e}")))
    }

    fn read_imu_block(&mut self) -> Result<[u8; IMU_LIVE_BLOCK_LEN]> {
        let (bytes, status) = rustypot::DynamixelProtocolHandler::v1()
            .read_with_error(self.imu_port.as_mut().expect("open IMU descriptor").as_mut(),
                             IMU_DXL_ID, IMU_READ_ADDR, IMU_LIVE_BLOCK_LEN as u8)
            .map_err(|e| IoError::Bus(format!("Protocol1 imu READ {IMU_READ_ADDR}: {e}")))?;
        if !status.is_ok() {
            return Err(IoError::Bus(format!("Protocol1 imu status error {:#04x}", status.byte())));
        }
        let got = bytes.len();
        bytes.try_into().map_err(|_| IoError::ShortRead {
            what: "Protocol1 imu block", expected: IMU_LIVE_BLOCK_LEN, got,
        })
    }

    /// Flash a factory-fresh servo so it takes the place of the one that is missing.
    ///
    /// A new XL330 answers as ID 1 at 57 600 baud. Neither is used on this bus, so when exactly
    /// one expected servo is silent the new one can be found, given the missing ID, switched to
    /// the bus's speed, and then handed the same EEPROM check every other servo gets. That is
    /// the whole of a motor swap: nobody has to run a configuration tool first.
    ///
    /// The servo is rebooted at the end, deliberately. A servo flashed this way comes out of it
    /// with its hardware-error alert set (the observation behind this whole path), and that
    /// alert holds torque off until the servo is power-cycled or rebooted. Rebooting here means
    /// the servo that comes out of this is indistinguishable from one that was always there.
    ///
    /// Returns `Ok(false)` when nothing answers at the factory defaults: the servo is simply
    /// missing, or was replaced by one that is not fresh. The bus is back at [`BAUD_RATE`]
    /// either way, so the caller can keep waiting on it.
    pub fn adopt_replacement(&mut self, id: u8) -> Result<bool> {
        let name = JOINT_IDS
            .iter()
            .position(|&j| j == id)
            .map(|i| JOINT_NAMES[i])
            .ok_or_else(|| IoError::Bus(format!("{id} is not a joint id")))?;

        // A servo that was already re-flashed to 1 Mbps but kept its ID is the one case where
        // reopening the port would lose it; look at this speed first.
        let baud = if self.ping_fresh()? {
            BAUD_RATE
        } else {
            self.reopen(FACTORY_BAUD_RATE)?;
            if !self.ping_fresh()? {
                self.reopen(BAUD_RATE)?;
                return Ok(false);
            }
            FACTORY_BAUD_RATE
        };
        tracing::warn!(
            id,
            joint = name,
            found_at_baud = baud,
            "factory-fresh servo on the bus; flashing it as the missing joint"
        );

        // ID first, then the baud rate: the servo answers the second write at the old speed
        // and switches only afterwards, so both are acknowledged. The other order would need
        // a reopen between the two writes for nothing.
        self.controller
            .write_id(FACTORY_ID, id)
            .map_err(|e| IoError::Bus(format!("write id {id} on {FACTORY_ID}: {e}")))?;
        std::thread::sleep(EEPROM_SETTLE);
        if baud != BAUD_RATE {
            let want = EXPECTED_REGISTERS
                .iter()
                .find(|(n, _)| *n == "baud_rate")
                .map(|&(_, v)| v)
                .expect("baud_rate is an expected register");
            self.controller
                .write_baud_rate(id, want)
                .map_err(|e| IoError::Bus(format!("write baud_rate on {id}: {e}")))?;
            std::thread::sleep(EEPROM_SETTLE);
            self.reopen(BAUD_RATE)?;
        }

        // Now an ordinary servo at the right address: the same check the others get pins
        // return_delay_time and the rest.
        let fixed = self.check_registers_of(id)?;

        RobotIo::reboot(self, id)?;
        std::thread::sleep(REBOOT_SETTLE);
        let back = self
            .controller
            .ping(id)
            .map_err(|e| IoError::Bus(format!("ping {id} after reboot: {e}")))?;
        if !back {
            return Err(IoError::Bus(format!(
                "servo {id} ({name}) was flashed but did not come back from its reboot"
            )));
        }
        // The reboot exists to clear this; say so if it did not, because a servo that keeps
        // its alert will hold torque off and the symptom — one limp joint — points nowhere.
        let hardware_error = self
            .controller
            .read_hardware_error_status(id)
            .map_err(|e| IoError::Bus(format!("read hardware_error_status on {id}: {e}")))?
            .first()
            .copied()
            .unwrap_or(0);
        if hardware_error != 0 {
            tracing::error!(
                id,
                joint = name,
                hardware_error,
                "replacement servo still reports a hardware error after its reboot"
            );
        }
        tracing::warn!(
            id,
            joint = name,
            registers_fixed = fixed,
            "replacement servo adopted"
        );
        Ok(true)
    }

    /// Does anything answer at the factory ID, at whatever speed the port is open at?
    fn ping_fresh(&mut self) -> Result<bool> {
        self.controller
            .ping(FACTORY_ID)
            .map_err(|e| IoError::Bus(format!("ping factory id {FACTORY_ID}: {e}")))
    }

    /// Close the port and open it again at `baud`.
    ///
    /// The old handle has to be gone first: `serialport` opens ttys exclusively, so opening a
    /// second handle while the first lives fails with `EBUSY`. Hence the placeholder controller
    /// — one with no port, never used — standing in while the real one is dropped.
    fn reopen(&mut self, baud: u32) -> Result<()> {
        self.controller = Xl330Controller::new();
        drop(self.imu_port.take());
        let (controller, imu_port) = open_controller(&self.port, baud, self.fast_sync_read)?;
        self.controller = controller;
        self.imu_port = Some(imu_port);
        Ok(())
    }

    /// Present positions only — a lighter read than [`RobotIo::read`], used once at startup
    /// to adopt the pose the robot is already in.
    pub fn present_positions(&mut self) -> Result<[f64; NUM_JOINTS]> {
        let values = self
            .controller
            .sync_read_present_position(&JOINT_IDS)
            .map_err(|e| IoError::Bus(format!("read present positions: {e}")))?;
        if values.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "present positions",
                expected: NUM_JOINTS,
                got: values.len(),
            });
        }
        let mut out = [0.0; NUM_JOINTS];
        out.copy_from_slice(&values);
        Ok(out)
    }

    /// Torque on every servo.
    ///
    /// One transaction per joint, so this is not something to call per tick — the control loop calls
    /// it once, when someone enables the policy on a limp robot. See [`RobotIo::set_torque`] for what
    /// has *not* changed: nothing touches torque because a process started.
    ///
    /// **Every servo is written, whatever the others said.** Fourteen acknowledged transactions
    /// in a row, and one dropped ack used to end the loop there — which for `on = false` on the
    /// way to a power-off meant a robot that sat down and switched off with half its legs still
    /// locked, because the tick that saw the error was the last one that could have retried.
    /// Writing the rest costs the same as it would have, and the error names every joint that
    /// did not answer so the caller can decide whether to ask again.
    ///
    /// **Torque on sets a V4 servo's guard switch first**, to what `bus.impact_guard` asks
    /// ([`ImpactGuard::enable`]). Its switch is off after every power-up and every start of its
    /// firmware, and whether a reboot, torque off or a latched error also clears it is unknown;
    /// every one of those ends limp, so torque on is the one moment that covers them all. A servo
    /// still stiff after a `robotd` restart takes the write too. Written either way, because a
    /// switch left on by an earlier run survives a `robotd` restart.
    pub fn set_torque(&mut self, on: bool) -> Result<()> {
        let mut failed = Vec::new();
        if on {
            let enable = self.impact_guard.enable();
            for &id in &self.guard_switch {
                if let Err(e) =
                    self.controller
                        .write_raw_data(id, IMPACT_GUARD_ENABLE_ADDR, vec![enable])
                {
                    failed.push(format!("impact guard enable on {id}: {e}"));
                }
            }
        }
        for &id in &JOINT_IDS {
            if let Err(e) = self.controller.write_torque_enable(id, on) {
                failed.push(format!("torque {on} on {id}: {e}"));
            }
        }
        if failed.is_empty() {
            Ok(())
        } else {
            Err(IoError::Bus(failed.join("; ")))
        }
    }

    /// Ramp every joint from where it is now to `target`, linearly.
    ///
    /// Only ever called by an explicit `init` — the control loop must never move the robot
    /// on its own, because that would make an update restart a fall risk. Blocking, and
    /// deliberately so: nothing else should be talking to the bus while this runs.
    pub fn interpolate_to(
        &mut self,
        target: &[f64; NUM_JOINTS],
        duration: Duration,
        step: Duration,
    ) -> Result<()> {
        let start = self.present_positions()?;
        let steps = (duration.as_secs_f64() / step.as_secs_f64())
            .ceil()
            .max(1.0) as u32;
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            let mut next = [0.0; NUM_JOINTS];
            for j in 0..NUM_JOINTS {
                next[j] = start[j] + (target[j] - start[j]) * t;
            }
            self.write(&JointTargets::new(next))?;
            std::thread::sleep(step);
        }
        Ok(())
    }
}

/// The serial port at `baud`, wrapped in a Protocol 2 controller.
///
/// `with_fast_sync_read` routes every `sync_read_*` through instruction 0x8A, so it covers
/// the tick's combined read, [`RobotIo::slow_sensors`] and [`DynamixelIo::present_positions`]
/// without any of them naming it. The saving is a packet header and a turnaround — the
/// device's `return_delay_time`, which [`EXPECTED_REGISTERS`] pins low precisely because it
/// is paid per device — for each of the sixteen devices on the bus.
///
/// It is all or nothing: one status packet carries every block, so a device whose firmware
/// does not implement 0x8A does not answer and the whole read times out. That is the same
/// shape of failure a silent servo already causes on a plain sync read, and the tick coasts
/// over a dropped read either way. XL330 firmware needs to be v46 or newer, and the
/// `imu_to_dxl` board is `id 200` on this bus and has to implement it too — which is a
/// property of a robot's hardware and the reason `fast_sync_read` is a setting at all rather
/// than something this code decides.
///
/// Nothing here probes for support. A device that does not answer looks exactly like one that
/// is unpowered, and a startup probe would have to tell those apart to say anything useful —
/// so the answer is a key someone turns off, not a guess this code makes every boot.
fn open_controller(port: &str, baud: u32, fast_sync_read: bool) -> Result<(Xl330Controller, Box<dyn serialport::SerialPort>)> {
    let serial = serialport::new(port, baud)
        .timeout(READ_TIMEOUT)
        .open()
        .map_err(|e| IoError::Port {
            path: port.to_owned(),
            source: std::io::Error::other(e),
        })?;
    let mut imu_port = serial.try_clone().map_err(|e| IoError::Bus(format!("clone IMU descriptor: {e}")))?;
    imu_port.set_timeout(IMU_READ_TIMEOUT).map_err(|e| IoError::Bus(format!("IMU timeout: {e}")))?;
    let controller = Xl330Controller::new().with_protocol_v2();
    let controller = if fast_sync_read {
        controller.with_fast_sync_read()
    } else {
        controller
    };
    Ok((controller.with_serial_port(serial), imu_port))
}

/// Which servo a factory-fresh one should become, given the IDs that did not answer.
///
/// Only an unambiguous answer is one: with two servos silent there is no telling which of them
/// the new one replaces, and guessing would flash a leg joint as a neck joint. With none silent
/// there is nothing to adopt — a stray fresh servo on a complete bus is not this code's problem.
pub fn replacement_target(missing: &[u8]) -> Option<u8> {
    match missing {
        [one] => Some(*one),
        _ => None,
    }
}

impl RobotIo for DynamixelIo {
    fn read(&mut self) -> Result<Sensors> {
        let tracing = crate::diagnostic::enabled();
        let read_start = if tracing {
            crate::diagnostic::now_ns()
        } else {
            0
        };
        let imu_block = self.read_imu_block();
        if tracing {
            crate::diagnostic::record(crate::diagnostic::Event::ImuRead {
                start_ns: read_start, end_ns: crate::diagnostic::now_ns(),
                ok: imu_block.is_ok(), raw: imu_block.as_ref().copied().unwrap_or([0; IMU_LIVE_BLOCK_LEN]),
            });
        }
        let imu_block = imu_block?;
        let blocks = self
            .controller
            .sync_read_raw_data(&JOINT_IDS, READ_ADDR, READ_LEN);
        if tracing {
            let end_ns = crate::diagnostic::now_ns();
            let valid = blocks.as_ref().is_ok_and(|b| {
                b.len() == NUM_JOINTS && b.iter().all(|block| block.len() == READ_LEN as usize)
            });
            let mut raw = [[0; 12]; NUM_JOINTS + 1];
            if valid {
                raw[0].copy_from_slice(&imu_block[..IMU_BLOCK_LEN]);
                for (dest, src) in raw[1..].iter_mut().zip(blocks.as_ref().unwrap()) {
                    dest.copy_from_slice(src);
                }
            }
            crate::diagnostic::record(crate::diagnostic::Event::BusRead {
                start_ns: read_start,
                end_ns,
                ok: valid,
                raw,
            });
        }
        let blocks =
            blocks.map_err(|e| IoError::Bus(format!("motor sync_read: {e}")))?;

        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "sync_read blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }

        let mut sensors = Sensors::default();

        {
            let mut raw = [0u8; IMU_BLOCK_LEN];
            raw.copy_from_slice(&imu_block[..IMU_BLOCK_LEN]);
            // Say so, or the counters are numbers nobody ever reads — but only once the run
            // is long enough to mean something. Rate-limited past that because a board which
            // has stopped refreshing produces one of these every single tick, and 50 Hz of
            // identical warnings would evict the journal.
            let run = self.stale_imu.observe(&imu_block);
            if run == STALE_RUN_WARN || (run > STALE_RUN_WARN && run.is_multiple_of(500)) {
                tracing::warn!(
                    consecutive = run,
                    total = self.stale_imu.stale.total,
                    "imu board has returned the same sample {run} reads running — orientation is frozen"
                );
            }
            sensors.imu = self.imu.decode(&raw);
        }

        for (joint, block) in blocks.iter().enumerate() {
            if block.len() != READ_LEN as usize {
                return Err(IoError::ShortRead {
                    what: "motor block",
                    expected: READ_LEN as usize,
                    got: block.len(),
                });
            }
            // [0..2] present_pwm, unused · [2..4] current · [4..8] velocity · [8..12] position
            sensors.currents_ma[joint] = (i16::from_le_bytes([block[2], block[3]]) as f64).abs();
            let velocity = i32::from_le_bytes([block[4], block[5], block[6], block[7]]);
            sensors.velocities[joint] = velocity as f64 * RAD_PER_SEC_PER_COUNT;
            let position = i32::from_le_bytes([block[8], block[9], block[10], block[11]]);
            sensors.positions[joint] = (2.0 * PI * position as f64 / 4096.0) - PI;
        }

        // Bench-only readback. It does not replace the primary sensor sample, and a failure
        // cannot turn an otherwise good primary read into a coasted sample.
        if crate::diagnostic::knee_read_enabled() {
            let start_ns = crate::diagnostic::now_ns();
            let blocks = self.controller.sync_read_raw_data(&[12, 22], 116, 32);
            let end_ns = crate::diagnostic::now_ns();
            let valid = blocks
                .as_ref()
                .is_ok_and(|b| b.len() == 2 && b.iter().all(|block| block.len() == 32));
            let mut raw = [[0; 32]; 2];
            if valid {
                for (dest, src) in raw.iter_mut().zip(blocks.as_ref().unwrap()) {
                    dest.copy_from_slice(src);
                }
            } else {
                crate::diagnostic::disable_knee_reads();
                tracing::warn!("optional knee trace read failed; further extra reads disabled");
            }
            crate::diagnostic::record(crate::diagnostic::Event::KneeRead {
                start_ns,
                end_ns,
                ok: valid,
                raw,
            });
        }
        Ok(sensors)
    }

    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        let tracing = crate::diagnostic::enabled();
        let start_ns = if tracing {
            crate::diagnostic::now_ns()
        } else {
            0
        };
        let result = self
            .controller
            .sync_write_goal_position(&JOINT_IDS, &targets.positions)
            .map_err(|e| IoError::Bus(format!("sync_write goal positions: {e}")));
        if tracing {
            crate::diagnostic::record(crate::diagnostic::Event::Write {
                start_ns,
                end_ns: crate::diagnostic::now_ns(),
                ok: result.is_ok(),
                positions: targets.positions,
            });
        }
        result
    }

    fn set_torque(&mut self, on: bool) -> Result<()> {
        // The inherent method, which predates the trait and is still what `robotd init` uses.
        DynamixelIo::set_torque(self, on)
    }

    fn reboot(&mut self, id: u8) -> Result<()> {
        // The status packet is a courtesy the servo may not manage before it resets, so only a
        // failure to send is an error here.
        self.controller
            .reboot(id)
            .map(|_| ())
            .map_err(|e| IoError::Bus(format!("reboot {id}: {e}")))
    }

    fn set_gain(&mut self, kp: u16) -> Result<()> {
        // I and D are written too, at zero — the prototype's `--ki`/`--kd` defaults, which
        // its startup writes to every motor. These are RAM registers, so every power-up
        // restores the servo's factory values, and the factory D gain is not zero: left in
        // place it damps the servo's internal PID, and the robot runs measurably softer
        // than the prototype at the *same* kP. That is not a tuning choice anyone made, so
        // it is pinned here rather than exposed as a knob.
        const KI: u16 = 0;
        const KD: u16 = 0;
        for &id in &JOINT_IDS {
            self.controller
                .write_position_p_gain(id, kp)
                .map_err(|e| IoError::Bus(format!("position_p_gain {kp} on {id}: {e}")))?;
            self.controller
                .write_position_i_gain(id, KI)
                .map_err(|e| IoError::Bus(format!("position_i_gain {KI} on {id}: {e}")))?;
            self.controller
                .write_position_d_gain(id, KD)
                .map_err(|e| IoError::Bus(format!("position_d_gain {KD} on {id}: {e}")))?;
        }
        Ok(())
    }

    /// One `sync_write` to every joint. Goal PWM is RAM and writable with torque on, so this
    /// lands at once, mid-walk, without a reboot — which is why it is Goal PWM and not the
    /// EEPROM PWM Limit, which only reaches Goal PWM at boot.
    fn set_goal_pwm(&mut self, pwm: u16) -> Result<()> {
        self.controller
            .sync_write_goal_pwm(&JOINT_IDS, &[pwm; NUM_JOINTS])
            .map_err(|e| IoError::Bus(format!("sync_write goal_pwm {pwm}: {e}")))
    }

    /// Supply voltage and case temperatures, in one `sync_read` over registers 144–146.
    ///
    /// Voltage is averaged because all 15 servos sit on one pack: a single reading is the
    /// same measurement with more noise. Temperature is *not* averaged here — the caller gets
    /// every joint, because one loaded joint running hot is the case worth seeing and a mean
    /// over fifteen hides it.
    ///
    /// Note that a silent servo does not produce a short answer: `rustypot`'s `sync_read`
    /// waits for every id and fails the whole transaction if one does not reply. So this is
    /// all-or-nothing, and the caller is expected to keep its previous sample rather than
    /// treat one miss as news. The zero filter on voltage guards a device that answers with a
    /// nonsense value, which must not be averaged in as if the pack were half flat.
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        let blocks = self
            .controller
            .sync_read_raw_data(&JOINT_IDS, SLOW_READ_ADDR, SLOW_READ_LEN)
            .map_err(|e| IoError::Bus(format!("voltage+temperature sync_read: {e}")))?;

        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "voltage+temperature blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }

        let mut temps_c = [0.0; NUM_JOINTS];
        let mut volts = Vec::with_capacity(NUM_JOINTS);
        for (joint, block) in blocks.iter().enumerate() {
            if block.len() != SLOW_READ_LEN as usize {
                return Err(IoError::ShortRead {
                    what: "voltage+temperature block",
                    expected: SLOW_READ_LEN as usize,
                    got: block.len(),
                });
            }
            // [0..2] present_input_voltage · [2] present_temperature, already in whole °C.
            let counts = u16::from_le_bytes([block[0], block[1]]);
            let v = counts as f64 * VOLTS_PER_COUNT;
            if v > 0.0 {
                volts.push(v);
            }
            temps_c[joint] = block[2] as f64;
        }

        if volts.is_empty() {
            return Err(IoError::ShortRead {
                what: "input voltage",
                expected: NUM_JOINTS,
                got: 0,
            });
        }
        Ok(SlowSensors {
            volts: volts.iter().sum::<f64>() / volts.len() as f64,
            temps_c,
        })
    }

    fn imu_stale(&self) -> ImuStale {
        self.stale_imu.stale
    }

    fn hardware_errors(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        let blocks = self
            .controller
            .sync_read_raw_data(&JOINT_IDS, HARDWARE_ERROR_ADDR, 1)
            .map_err(|e| IoError::Bus(format!("hardware_error_status sync_read: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "hardware error blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }
        let mut errors = [0u8; NUM_JOINTS];
        for (slot, block) in errors.iter_mut().zip(&blocks) {
            *slot = block.first().copied().unwrap_or(0);
        }
        Ok(Some(errors))
    }

    fn impact_guard(&mut self) -> Result<Option<[u8; NUM_JOINTS]>> {
        let blocks = self
            .controller
            .sync_read_raw_data(&JOINT_IDS, IMPACT_GUARD_ADDR, 1)
            .map_err(|e| IoError::Bus(format!("impact guard state sync_read: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "impact guard blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }
        // Strict, unlike the alerts: an empty block read as 0 would say "armed" about a servo
        // that did not answer.
        let mut states = [0u8; NUM_JOINTS];
        for (slot, block) in states.iter_mut().zip(&blocks) {
            *slot = *block.first().ok_or(IoError::ShortRead {
                what: "impact guard block",
                expected: 1,
                got: 0,
            })?;
        }
        Ok(Some(states))
    }

    fn census(&mut self) -> Result<Option<crate::io::Census>> {
        Ok(Some(crate::io::Census {
            missing: self.missing_servos()?,
            imu_answers: self.imu_answers()?,
        }))
    }

    fn servo_identity(&mut self) -> Result<Option<[crate::io::ServoIdentity; NUM_JOINTS]>> {
        let blocks = self
            .controller
            .sync_read_raw_data(&JOINT_IDS, IDENTITY_ADDR, IDENTITY_LEN)
            .map_err(|e| IoError::Bus(format!("model/firmware sync_read: {e}")))?;
        if blocks.len() != NUM_JOINTS {
            return Err(IoError::ShortRead {
                what: "identity blocks",
                expected: NUM_JOINTS,
                got: blocks.len(),
            });
        }
        let mut ids = [crate::io::ServoIdentity::default(); NUM_JOINTS];
        for (slot, block) in ids.iter_mut().zip(&blocks) {
            if block.len() == IDENTITY_LEN as usize {
                *slot = crate::io::ServoIdentity {
                    model: u16::from_le_bytes([block[0], block[1]]),
                    firmware: block[6],
                };
            }
        }
        Ok(Some(ids))
    }

    fn imu_ready(&self) -> bool {
        self.imu.ready()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(unix)]
    #[test]
    fn replacement_imu_answers_protocol1_ping_on_the_shared_port() {
        use std::io::{Read, Write};
        use serialport::SerialPort;
        let (mut master, slave) = serialport::TTYPort::pair().unwrap();
        let name = slave.name().unwrap();
        drop(slave);
        let mut io = DynamixelIo::open(&name, false).unwrap();
        io.imu_port.as_mut().unwrap().set_timeout(Duration::from_millis(100)).unwrap();
        master.set_timeout(Duration::from_secs(1)).unwrap();
        let peer = std::thread::spawn(move || {
            let mut request = [0; 6];
            master.read_exact(&mut request).unwrap();
            if request == [0xff, 0xff, 200, 2, 1, 0x34] {
                master.write_all(&[0xff, 0xff, 200, 2, 0, 0x35]).unwrap();
                std::thread::sleep(Duration::from_millis(20));
            }
            request
        });
        let answered = io.imu_answers().unwrap_or(false);
        let request = peer.join().unwrap();
        assert!(answered, "replacement IMU did not answer; transmitted {request:?}");
    }

    #[cfg(unix)]
    #[test]
    fn replacement_imu_requires_full_error_free_live_block() {
        use std::io::{Read, Write};
        use serialport::SerialPort;
        for (length, error, wanted) in [(15, 0, true), (14, 0, false), (15, 4, false)] {
            let (mut master, slave) = serialport::TTYPort::pair().unwrap();
            let name = slave.name().unwrap();
            drop(slave);
            let mut io = DynamixelIo::open(&name, false).unwrap();
            io.imu_port.as_mut().unwrap().set_timeout(Duration::from_millis(100)).unwrap();
            master.set_timeout(Duration::from_secs(1)).unwrap();
            let peer = std::thread::spawn(move || {
                let mut request = [0; 8];
                master.read_exact(&mut request).unwrap();
                assert_eq!(request, [255,255,200,4,2,56,15,234]);
                let mut reply = vec![255,255,200,length+2,error];
                reply.extend(std::iter::repeat_n(1, length as usize));
                let sum = reply[2..].iter().fold(0u8, |a,b| a.wrapping_add(*b));
                reply.push(!sum);
                master.write_all(&reply).unwrap();
                std::thread::sleep(Duration::from_millis(20));
            });
            let result = io.read_imu_block();
            peer.join().unwrap();
            assert_eq!(result.is_ok(), wanted, "length={length}, status={error}: {result:?}");
            if wanted { assert_eq!(result.unwrap(), [1;15]); }
        }
    }

    /// One silent servo is the only case a swap can be inferred from. With two silent there is
    /// no telling which the fresh servo replaces, and guessing would flash a leg joint as a neck
    /// joint; with none silent a stray fresh servo is nobody's replacement.
    #[test]
    fn a_replacement_is_inferred_only_from_exactly_one_missing_servo() {
        assert_eq!(replacement_target(&[]), None);
        assert_eq!(replacement_target(&[23]), Some(23));
        assert_eq!(replacement_target(&[23, 31]), None);
        assert_eq!(replacement_target(&JOINT_IDS), None);
    }

    /// The block parsed per servo must cover current, velocity and position without
    /// overrunning. If `READ_LEN` and the offsets below ever disagree, joints get each
    /// other's values — which reads as a wiring fault, not a code bug.
    #[test]
    fn read_block_is_long_enough_for_every_field() {
        assert_eq!(READ_LEN as usize, IMU_BLOCK_LEN);
        // Highest offset touched by the parser below is position at 8..12.
        const { assert!(READ_LEN >= 12) };
    }

    /// The conversion must agree with rustypot's own `AnglePosition`, which is what
    /// `sync_write_goal_position` uses on the way out. A mismatch would mean the loop
    /// commands a different angle than it believes it read back.
    #[test]
    fn position_conversion_round_trips_through_rustypot() {
        for raw in [0i32, 1024, 2048, 3072, 4095] {
            let ours = (2.0 * PI * raw as f64 / 4096.0) - PI;
            let theirs = (4096.0 * (PI + ours) / (2.0 * PI)) as i32;
            assert_eq!(theirs, raw, "raw {raw} did not survive the round trip");
        }
    }

    /// 0.229 rev/min per count. Getting this wrong scales every joint velocity in the
    /// observation vector by a constant, which a policy tolerates just well enough to walk
    /// badly.
    #[test]
    fn velocity_scale_matches_the_datasheet_figure() {
        let one_count = RAD_PER_SEC_PER_COUNT;
        let expected_rpm = 0.229;
        assert!((one_count * 60.0 / (2.0 * PI) - expected_rpm).abs() < 1e-12);
    }

    fn block(n: u8) -> [u8; IMU_LIVE_BLOCK_LEN] {
        [n; IMU_LIVE_BLOCK_LEN]
    }

    /// The first block has no predecessor, so it cannot be a repeat of one. This is not a
    /// hypothetical: the natural initial value is all zeros, and an all-zero block is what a
    /// board sends before SFLP has written its table — which used to score a stale read on the
    /// very first tick of every boot, and put a permanent 1 in a counter rendered as an alarm.
    #[test]
    fn the_first_block_is_never_stale() {
        let mut t = StaleImuTracker::default();
        assert_eq!(t.observe(&block(0)), 0);
        assert_eq!(t.stale.total, 0);
    }

    /// Fresh blocks must leave both counters alone. The whole point of the run is that it means
    /// "right now", so anything that does not repeat has to clear it.
    #[test]
    fn fresh_blocks_count_for_nothing() {
        let mut t = StaleImuTracker::default();
        for n in 0..10 {
            assert_eq!(t.observe(&block(n)), 0);
        }
        assert_eq!(t.stale, ImuStale { total: 0, run: 0 });
    }

    #[test]
    fn unchanged_measurement_with_advancing_sample_counter_is_fresh() {
        let mut t = StaleImuTracker::default();
        let mut raw = [0; IMU_LIVE_BLOCK_LEN];
        for count in [254, 255, 0, 1] {
            raw[12] = count;
            assert_eq!(t.observe(&raw), 0);
        }
        assert_eq!(t.stale.total, 0);
    }

    /// A hiccup: two identical blocks, then the board recovers. The total remembers it — that
    /// is what makes "9 over 40 minutes" sayable — while the run goes back to zero, because
    /// orientation is live again and nothing should be shouting.
    #[test]
    fn a_hiccup_is_remembered_in_the_total_but_not_the_run() {
        let mut t = StaleImuTracker::default();
        t.observe(&block(1));
        assert_eq!(t.observe(&block(1)), 1, "the repeat is the first of a run");
        assert_eq!(t.observe(&block(2)), 0, "a fresh block ends the run");
        assert_eq!(t.stale, ImuStale { total: 1, run: 0 });
    }

    /// A board that has stopped refreshing repeats forever, and the run is what separates that
    /// from the hiccup above. It has to reach the threshold the journal and the health report
    /// both key off, or a genuinely dead IMU is never reported at all.
    #[test]
    fn a_dead_board_runs_past_the_warning_threshold() {
        let mut t = StaleImuTracker::default();
        t.observe(&block(7));
        for _ in 0..STALE_RUN_WARN {
            t.observe(&block(7));
        }
        assert_eq!(t.stale.run, STALE_RUN_WARN);
        assert_eq!(t.stale.total, STALE_RUN_WARN);
    }

    /// Runs accumulate into the same total across separate episodes: the total is "how often
    /// has this ever happened", not "how bad is it now".
    #[test]
    fn separate_episodes_add_up() {
        let mut t = StaleImuTracker::default();
        for n in 0..3u8 {
            t.observe(&block(n));
            t.observe(&block(n));
            t.observe(&block(n));
        }
        assert_eq!(t.stale.total, 6, "two repeats in each of three episodes");
        assert_eq!(t.stale.run, 2, "the last episode was still going");
    }
}
