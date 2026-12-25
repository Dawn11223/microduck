//! The robot, as data.
//!
//! One variant — **alpha** — because that is the only robot that exists. Every shipped
//! policy is `alpha_*`; v1/v1.5/v1.6 are history. A second revision becomes a second set
//! of tables, which is honest until there is a second robot to generalise from.
//!
//! The numeric values here are lifted from `microduck_runtime`'s `motor.rs`, where they
//! were measured against hardware rather than derived. Re-deriving them from a datasheet
//! is exactly the kind of change that looks right and walks wrong.

/// Left leg (5) · neck/head/mouth (5) · right leg (5).
pub const NUM_JOINTS: usize = 15;

/// Dynamixel IDs, indexed as [`JOINT_NAMES`] — from the protocol crate too, since
/// `robot.health` names a missing servo by its ID and a client has to say which joint it is.
pub use duck_ipc_proto::JOINT_IDS;

/// Joint names, from the protocol crate — the wire indexes `joints` and `targets`
/// positionally, so that order and this one cannot be allowed to drift apart. The
/// assertion below is what makes "cannot" true.
pub use duck_ipc_proto::JOINT_NAMES;

const _: () = assert!(JOINT_NAMES.len() == NUM_JOINTS);
const _: () = assert!(JOINT_IDS.len() == NUM_JOINTS);

/// The mouth is absent from every alpha policy — they are all 61-D observation, 14-action,
/// and the action vector skips this index. Named so that omission is deliberate rather
/// than an off-by-one someone has to rediscover.
pub const MOUTH_INDEX: usize = 9;

/// Home pose. The trunk sits ~5 mm further forward than the v1.5 pose so the CoM is over
/// the ankle axis; the old pose biased the robot backwards.
///
/// Must match `HOME_FRAME` in the training env — a policy is trained against these angles
/// and observes joint positions *relative* to them, so a discrepancy here is a constant
/// offset on 14 observation slots.
pub const DEFAULT_POSITION: [f64; NUM_JOINTS] = [
    0.0,     // left_hip_yaw
    -0.0873, // left_hip_roll
    -0.4579, // left_hip_pitch
    -0.0049, // left_knee
    0.4530,  // left_ankle
    0.3491,  // neck_pitch
    0.3491,  // head_pitch
    0.0,     // head_yaw
    0.0,     // head_roll
    0.0,     // mouth
    0.0,     // right_hip_yaw
    0.0873,  // right_hip_roll
    0.4579,  // right_hip_pitch
    0.0049,  // right_knee
    -0.4530, // right_ankle
];

/// Rest pose: where a seated robot settles with its torque off. Recorded on graphite-bang
/// sitting stably untorqued (2026-10-03), averaged over a second of samples.
///
/// The shutdown eases the joints here from the policy's seat before cutting torque. The seat
/// the sitstand network holds is not where the robot comes to rest once nothing holds it, so
/// cutting torque straight from the seat let the robot sag forward. Arriving here first, it
/// is already where it would fall to.
pub const REST_POSITION: [f64; NUM_JOINTS] = [
    0.3129,  // left_hip_yaw
    0.4050,  // left_hip_roll
    -0.2338, // left_hip_pitch
    1.5493,  // left_knee
    0.5522,  // left_ankle
    0.9572,  // neck_pitch
    1.4787,  // head_pitch
    -0.0129, // head_yaw
    -0.0522, // head_roll
    -0.0121, // mouth
    0.0353,  // right_hip_yaw
    -0.5660, // right_hip_roll
    0.2853,  // right_hip_pitch
    -1.4696, // right_knee
    -0.4096, // right_ankle
];

/// Mouth travel, radians: closed and fully open. The alpha reuses the v1.6 range,
/// −5°..+30°, from `microduck_runtime`'s `variant.rs`.
///
/// The mouth is not part of any policy — every alpha network is 14 actions with this joint
/// skipped — so these two numbers and [`mouth_target`] are the whole of mouth control.
pub const MOUTH_CLOSED: f64 = -5.0 * std::f64::consts::PI / 180.0;
pub const MOUTH_OPEN: f64 = 30.0 * std::f64::consts::PI / 180.0;

/// Joint angle for a mouth opening fraction. 0 is closed, 1 is fully open; anything outside
/// is clamped rather than fed to a servo as an out-of-travel target.
pub fn mouth_target(open: f64) -> f64 {
    let open = if open.is_finite() {
        open.clamp(0.0, 1.0)
    } else {
        0.0
    };
    MOUTH_CLOSED + open * (MOUTH_OPEN - MOUTH_CLOSED)
}

/// The `imu_to_dxl` v2 board's Dynamixel ID. It rides the motor bus and is read in the
/// same transaction as the servos ([`crate::bus`]).
pub const IMU_DXL_ID: u8 = 200;

pub const BAUD_RATE: u32 = 1_000_000;

/// What a servo answers as out of the box: ID 1 at 57 600 baud. Both are deliberately unused
/// on this bus — no joint is ID 1 and nothing runs at that speed — which is what lets a
/// replacement be told apart from every servo already fitted ([`crate::bus`]).
pub const FACTORY_ID: u8 = 1;
pub const FACTORY_BAUD_RATE: u32 = 57_600;

/// EEPROM registers asserted (and corrected) at startup.
///
/// `return_delay_time` is the load-bearing one: the XL330 ships at 250, which is 500 µs of
/// turnaround *per device*. Across 16 devices that is 8 ms per tick — 40% of a 20 ms budget
/// — spent waiting for servos to get around to answering. The rest are here because the
/// runtime found them worth pinning.
///
/// `shutdown = 52` is `0b110100` — overload, electrical shock, overheating — with the
/// input-voltage bit **clear**, where the factory's 53 sets it. That bit is what clears torque
/// once the supply passes the servo's `Max Voltage Limit`, which nothing here writes and which
/// therefore stays at its default 7.0 V. A charged 2S pack sits above that, so the clear bit is
/// the reason fifteen servos do not latch themselves off a fully charged battery. Read as
/// "latches on input-voltage faults" it says the opposite of what it does.
pub const EXPECTED_REGISTERS: &[(&str, u8)] = &[
    ("return_delay_time", 0),
    ("baud_rate", 3), // 3 = 1 Mbps, must agree with BAUD_RATE
    ("pwm_slope", 255),
    ("shutdown", 52),
];

/// `current_limit`, mA, asserted alongside [`EXPECTED_REGISTERS`] and kept apart because it is a
/// `u16`. The XL330 ships at 1750, and that is the default here.
///
/// Upstream pinned 1000: what a microduck walks the same ONNX with, and what the gear-breakage
/// bench ran ROBOTIS's impact guard firmware at — that firmware being the one that enforces it in
/// position control, where the factory's only does so in the current-based modes. On this
/// hand-assembled robot 1000 was demonstrably too low: a gait test measured 16.2 deg of tracking
/// error at 1000 against 5.8 deg at 1750, and with the leg free the servos pull 1305 mA peaks.
/// So the default is the factory value, and `bus.current_limit_ma` turns it down again.
pub const CURRENT_LIMIT_MA: u16 = 1750;

/// `firmware_version` of ROBOTIS's impact guard firmwares, V3 and V4: a servo that hits something
/// brakes and then holds softly, which is what keeps the gear teeth whole. Their settings are
/// [`ImpactGuard`], at the same addresses on both; register 66 says what the guard is doing
/// ([`crate::io::RobotIo::impact_guard`]).
pub const IMPACT_GUARD_FIRMWARES: [u8; 2] = [3, IMPACT_GUARD_ENABLE_FIRMWARE];

/// `firmware_version` of V4, whose guard does nothing until Impact Guard Enable (register 67, RAM)
/// is on. Every power-up and every start of the firmware turns it off: the gear bench lost two
/// teeth in about 17 shots to a V4 servo left that way (2026-11-06).
pub const IMPACT_GUARD_ENABLE_FIRMWARE: u8 = 4;

/// The impact guard's six settings on [`IMPACT_GUARD_FIRMWARES`], in the registers' own units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImpactGuard {
    /// V Min, rad/s: an impact counts only while the servo moves toward its goal faster than this.
    pub v_min: u8,
    /// Brake Time, ms: how long the H-bridge is shorted after an impact.
    pub brake_ms: u8,
    /// Deceleration, rad/s²: what counts as an impact.
    pub decel: u16,
    /// i Hold, mA: the current the hold allows after the brake, until the goal comes back past
    /// the position.
    pub i_hold_ma: u16,
    /// V Fast, rad/s: where the PWM limit has fallen to `pwm_fast`. Never 0: the firmware divides
    /// by it.
    pub v_fast: u8,
    /// PWM Fast, % of PWM Limit: the limit at `v_fast` and above.
    pub pwm_fast: u8,
}

impl ImpactGuard {
    /// What a microduck walks with: brake 20 ms on a deceleration past 400 rad/s² toward the goal
    /// faster than 6 rad/s, no hold, and a PWM limit falling from PWM Limit at rest to 40 % at
    /// 7 rad/s, which keeps arrivals near 7 rad/s. Found on a robot with the walking ONNX
    /// (2026-11-05). ROBOTIS's factory values, the gear bench's (V Min 1, brake 50 ms, hold
    /// 0.5 A, 50 % at 9 rad/s), tripped the brake on nearly every step, and the hold, which
    /// lasts until the goal comes back past the position, softened the stance leg: the robot
    /// kept falling. The hold stays off until the firmware can end it on its own.
    pub const DEFAULT: Self = Self {
        v_min: 6,
        brake_ms: 20,
        decel: 400,
        i_hold_ma: 32767,
        v_fast: 7,
        pwm_fast: 40,
    };

    /// The factory firmware with only Current Limit: a deceleration no impact reaches, a hold
    /// current the motor never draws, and PWM Fast at the 100 % PWM Limit this robot keeps.
    pub const OFF: Self = Self {
        decel: 32767,
        i_hold_ma: 32767,
        pwm_fast: 100,
        ..Self::DEFAULT
    };

    /// Whether the startup check writes these settings to a servo on `firmware`. Never to one
    /// with no guard, and [`Self::OFF`] never to V4: its switch turns the guard off, so off leaves
    /// in place the settings that switching it back on will run.
    pub fn written_to(self, firmware: u8) -> bool {
        IMPACT_GUARD_FIRMWARES.contains(&firmware)
            && !(firmware == IMPACT_GUARD_ENABLE_FIRMWARE && self == Self::OFF)
    }

    /// What V4's Impact Guard Enable should hold: 0, the factory firmware's behaviour, for
    /// [`Self::OFF`], and 1 for anything else.
    pub fn enable(self) -> u8 {
        u8::from(self != Self::OFF)
    }

    /// The two EEPROM blocks the settings fill, as (address, bytes): 40–43 (V Min, Brake Time,
    /// Deceleration `u16`) and 56–59 (i Hold `u16`, V Fast, PWM Fast).
    pub fn blocks(self) -> [(u8, [u8; 4]); 2] {
        let [d0, d1] = self.decel.to_le_bytes();
        let [h0, h1] = self.i_hold_ma.to_le_bytes();
        [
            (40, [self.v_min, self.brake_ms, d0, d1]),
            (56, [h0, h1, self.v_fast, self.pwm_fast]),
        ]
    }
}

/// `homing_offset` on the knees, in raw position counts (0.088° each, so −45°).
///
/// What `microduck_runtime`'s `setup_motor_rpi.py` flashing rig parked every servo on a built
/// robot at. Kept here because it documents the factory convention and it is what
/// [`homing_offset`] would return on an officially assembled duck — **not** what it returns on
/// this one, which carries its own measured table. See [`homing_offset`].
pub const KNEE_HOMING_OFFSET: i32 = -512;

/// Right and left knee: the IDs the factory rig parked at −45°.
///
/// **These are the official wiring's IDs, and this machine's knees are not on them** — see the
/// 2026-12-01 entry in [`homing_offset`]. On this duck the knees are 12 (right) and 22 (left),
/// and 22 is the one that still reads ≈ −512. Kept as the factory reference the zero-pose
/// calibration is checked against, not as a statement about this robot.
pub const KNEE_IDS: [u8; 2] = [13, 23];

/// The `homing_offset` a servo should hold, asserted alongside [`EXPECTED_REGISTERS`]. It is
/// kept apart from them because it is an `i32` and differs per joint.
///
/// **PATCHED for this hand-assembled duck (2026-11-18).** Upstream returns
/// [`KNEE_HOMING_OFFSET`] on the knees and 0 everywhere else, which assumes the servo horns
/// were seated the way the official flashing rig seats them. Ours were not: the measured
/// deviation between this assembly and that convention runs from −53° to +46°, so the stock
/// values would rewrite every servo at startup and shift the physical pose by that much — by
/// up to 96° on one knee, which is a fall and possibly a broken gear.
///
/// These are the values measured on this machine (`/var/lib/duck/poses/homing-RED-LINE.json`),
/// and they are what make `Present` equal [`DEFAULT_POSITION`] in the stance the robot was
/// calibrated in. `DEFAULT_POSITION` itself is untouched: it is the training convention and a
/// policy observes joint positions *relative* to it.
///
/// **The head chain was permuted too (2026-11-18).** [`JOINT_IDS`] now assigns this machine's
/// real IDs to the head joints, so each head ID serves a different official role than upstream
/// assumes. `homing_offset` is keyed by ID, so those five values had to move with it: the
/// offset is `HOME(this ID's official role) − raw at the calibration pose`, and the role's home
/// value changed by ±228 counts (2276 for a pitch joint, 2048 for yaw/roll/mouth). The `//`
/// comment on each arm names the physical joint, which is what the ID now drives.
///
/// This table is hardware, not software. Re-calibrating the robot means editing these numbers
/// and rebuilding; nothing in `robotd.toml` can override them, because a mismatch here is
/// exactly what this assertion exists to catch.
pub fn homing_offset(id: u8) -> i32 {
    match id {
        // **The legs changed sides on 2026-11-24.** [`JOINT_IDS`] had the two chains the wrong
        // way round, so each leg servo was being driven with the *other* side's home target.
        // Fixing the assignment means every affected servo's home value changes with its role's
        // home value, and these offsets move with it so that each servo's position at the home
        // pose stays where it was.
        //
        // **The ankles are ±2 / +5, not ±1196.** The remap first shifted them by the mirror
        // difference as if it were `H_old + (HOME_old − HOME_new)`; the correct sign is
        // `H_new = H_old + (HOME_new − HOME_old)`, which for the ankles is a shift of ±590, not
        // ∓591 — and the wrong sign put them at ±1196, outside the range below. The firmware
        // then *ignored* the offset entirely, so the two ankles have been running with no homing
        // offset at all. They land within 2 and 5 counts of HOME anyway (the stance measured
        // 83.4 mm wide, 117.5 mm high, 1.3 mm fore-aft — nominal is 83.6 / 117.1 / 0.0), so the
        // robot was not walking on a wrong stance; the values were simply inert and would have
        // mis-computed the next fold. Now they are small, legal, and honest.
        //
        // **Never write |offset| > 1024 here.** Homing Offset(20) is only honoured within
        // ±1,024 counts in Position Control Mode (operating mode 3); outside that the servo
        // ignores it silently (ROBOTIS e-Manual, XL330-M288, "Homing Offset"). Outside-range
        // values therefore look applied in EEPROM and do nothing — which is exactly how the
        // ankles went wrong. `every_homing_offset_is_legal` pins this.
        //
        // Re-dialled on 2026-11-24 on the operator's stance: 11 +163 → +10, 13 −1060 → −928,
        // 21 −196 → +1, 23 +142 → −81. Those four were dialled holds (Goal tracked Present, so
        // commanded, not load sag) of +13.4, −11.0, −16.7 and +18.6 degrees.
        //
        // **Right ankle re-folded +5 → +113 on 2026-11-25, against the operator's stance with
        // the duck's own legs as the reference.** The left ankle read −9 counts from HOME while
        // the right read −108 at the same instant, and the feet were 1.6 mm fore-aft; after the
        // fold the right ankle holds HOME to 0 counts and the forward kinematics moved from
        // 83.3 / +1.6 / 117.3 to the same numbers with the right foot at x = +0.0004 m (nominal
        // 83.6 / 0.0 / 117.1). The 108 counts were a stale fold, not load sag: a sagging joint
        // draws current, and this one read 0 mA.
        //
        // **Zero-pose calibration, 2026-12-01.** The values below were replaced wholesale.
        // Everything above this point was folded against the *stance* pose with torque on, so
        // it mixed three error sources into one number: the assembly error we actually want,
        // the load sag (servo 34 sat ~+95 counts off while carrying the head at kp = 200), and
        // whatever the pose itself contributed (hip pitch is −26 deg in the stance, so a stance
        // fold carries ±300 counts that have nothing to do with the mounting).
        //
        // The legs are now measured the way `jackwuwei/microduck-tools` does it, which is the
        // only way the three separate out: servos relaxed, the duck in its own 3D-printed
        // zero-pose tray (legs straight, toes forward, feet square to the shanks), and twelve
        // samples per joint with a rejection gate. Spread across the twelve was 0–1 counts on
        // every joint, against ±65 counts when the same joint is held by hand.
        //
        //     H = H_old + (2048 − mean_present)
        //
        // Each write was read back: Present = 2048 ± 0 on all ten.
        //
        // **Writing an offset reboots the servo, and a rebooted servo is released**, so the leg
        // settles a few counts and the next read no longer sits at 2048. The table below is the
        // *fixed point*: measured, written, allowed to settle, measured again, and the second
        // measurement asked for no change at all. A single pass would have left up to 54 counts
        // (4.8 deg) on the right knee — the same size as the error this whole exercise removes.
        //
        // The result independently confirms [`crate::JOINT_IDS`]. Under the factory convention
        // the hip pitches sit at H ≈ 0 and the knees at [`KNEE_HOMING_OFFSET`] = −512; measured
        // here the two hip pitches came out −22 / −20 and the two knees +508 / −503. Read 12
        // and 13 as hip pitch and knee the other way round and that pattern collapses. Servo 12
        // is a knee whose horn is seated ~95 deg from the factory knee position — legal once
        // folded (+508), but it is why its offset is nowhere near −512.
        //
        // The head went through the same tray, which has a cradle for it, so the neck and head
        // links sit collinear at the model's zero. 33 was +2 → −165 and 34 was +109 → −133: the
        // +109 came from a stance fold done with the head held and torque on, so it carried the
        // head's ~96-count load sag as if it were mounting error, leaving the neck 21 deg from
        // zero. 32 came out at +2, unchanged, which is a small cross-check that the cradle
        // really holds the model's zero pose rather than some other angle.
        //
        // **Re-done on 2026-12-03 after re-fitting the right knee and the neck.** Those two
        // had been taken apart, and a horn re-fitted 90 deg round moves the *shaft*, so their
        // readings jumped ~1024 counts while the pose stayed the same. The first pass after the
        // re-fit could not express that: it asked for +1529 on 12 and −1073 on 34, both outside
        // the ±1024 the firmware honours. The re-fit was redone against a commanded shaft angle
        // instead (`ducktune goto <id> 2048+H_old`, then fit the horn at the zero pose), and
        // this pass is its result. All fourteen converged in one iteration: the second
        // measurement asked for no change, spread 0–1 counts.
        //
        // Re-measured on the operator's own zero pose with forward kinematics alongside: the
        // two feet came out at z = −105.1 and −104.9 mm against the model's −105.3, and 15.4 mm
        // apart fore-aft. That check is what distinguishes "the reading says 2048" from "the
        // duck is actually at the model's zero pose", and it is worth running every time.
        // Operator restored the official stance after tightening/re-fitting the joint,
        // 2026-12-25: H_new = 5 + (2048 - 1820) = 233.
        // Applied on the robot; the operator confirmed a successful hardware test.
        10 => 233,  // left_hip_yaw
        11 => -9,   // left_hip_roll
        12 => 522,  // right_knee       (horn re-fitted 2026-12-03)
        13 => -43,  // right_hip_pitch
        14 => -10,  // left_ankle
        20 => -25,  // right_hip_yaw
        // Operator stance trim after tightening the leg/hip screws, 2026-12-06.
        // H_new = H_old + HOME - observed: 21 uses 2065 -> 2105; 24 uses 1811 -> 1753.
        21 => 33,   // right_hip_roll
        22 => -487, // left_knee
        23 => 29,   // left_hip_pitch
        24 => 51,   // right_ankle
        // Head chain: IDs are wired differently from the official build — see [`JOINT_IDS`].
        //
        // **Both pitch joints were mounted backwards** (found 2026-11-24 with
        // `ducktune signs`, which walks each joint +15 deg and prints what the MJCF says it
        // should do). At +15 deg the neck pitched the head *down* and the head-pitch joint
        // lifted it *up*, the opposite of the model, so the two links were re-fitted the other
        // way round and the offsets re-folded against the new mounting (+450 → +2,
        // +369 → +9). Directions now match: +20 deg on 33 nods down, on 34 rears up.
        //
        // Then the neck was folded once more (34 +9 → +109) onto the operator's official
        // stance, which sits the head ~100 counts lower than where the re-fit left it — the
        // previous pose had the head too far back, moving the centre of mass behind the ankle
        // axis. Verified after `ducktune home`: Present 2275 against HOME 2276, drawing 12 mA,
        // so the joint is holding that pose rather than sagging into it.
        //
        // A reversed joint cannot be fixed by an offset — `H` only shifts the coordinate. The
        // observation and the action would both have been mirrored, which is exactly the class
        // of fault the leg remap in [`JOINT_IDS`] turned out to be.
        // The head was measured the same way on the same tray (it has a head cradle, so the
        // neck and head links sit collinear at the model's zero). 33 was +2 → −165 and 34 was
        // +109 → −133. That last one matters: +109 came from a fold done with the head held at
        // the stance and torque on, so it carried the head's ~96-count load sag as if it were
        // mounting error. At the zero pose the correct offsets are −165 and −133, i.e. the old
        // table had the head 242 counts (21 deg) off on the neck and 167 (14.6 deg) on the head
        // pitch. 32 came out at +2, unchanged — the roll was already right, which is a small
        // cross-check that the cradle really is holding the model's zero pose rather than
        // some other angle.
        //
        // 30 mouth is deliberately left at +2: the model has no zero reference for it and the
        // policy neither observes nor commands it (obs.rs and Action drop MOUTH_INDEX).
        //
        // Re-measured 2026-12-03 with the legs: 33 −165 → −7, 34 −133 → −39, 31 +32 → +40,
        // 32 +2 → 0. The neck's 2026-12-01 value was −133, and the shaft moved a further
        // ~1024 counts when that link was re-fitted (the first pass asked for −1073, well past
        // the ±1024 limit), so this is the pose after the horn was re-seated against a commanded
        // shaft angle rather than the same pose measured twice.
        //
        // 34 was re-fitted a second time that evening (horn swapped again). Its reading moved
        // 415 counts (−39 → −453, 36.5 deg), which is what a horn moved round the spline looks
        // like; the offset absorbs it and nothing else in the chain moved.
        30 => 2,    // mouth        (not calibrated: no zero reference in the model)
        31 => 40,   // head_yaw
        32 => 0,    // head_roll
        33 => -7,   // head_pitch
        34 => -453, // neck_pitch   (horn re-fitted twice on 2026-12-03)
        _ => 0,
    }
}

/// Index of a joint by name. Linear scan over 15 entries, used at startup and in tests.
pub fn joint_index(name: &str) -> Option<usize> {
    JOINT_NAMES.iter().position(|n| *n == name)
}

// ── battery ──────────────────────────────────────────────────────────────────
//
// There is no fuel gauge and no ADC. The only measurement available is what the servos
// report as their own supply (`crate::bus::DynamixelIo::bus_voltage`), which is the pack
// seen through the bus — so it sags under load and recovers when the robot stands still.
// That is why the span below is *usable-under-load*, not the cell chemistry's range.
//
// The span is a statement about the *rail*, and it holds because that rail is the pack: the
// servos are fed the 2S battery, not a regulated 5 V. A servo on a bench supply reads its own
// supply voltage like any other, so 5 V lands under `BATTERY_EMPTY_V` and maps to 0% — the
// mapping working as defined rather than a fault to chase. Anything that regulates the servo
// rail has to move these two constants with it.

/// Off a full charge, under load. NP-F550, 2S Li-ion.
pub const BATTERY_FULL_V: f64 = 8.2;

/// The sag floor: below this the robot starts struggling, well before the pack's own
/// protection trips. Empty for our purposes, not empty for the cells'.
pub const BATTERY_EMPTY_V: f64 = 6.6;

/// Fraction of a pack, 0–100, for a bus voltage.
///
/// Linear, and the numbers come from `microduck_runtime`'s `check_battery`, where they were
/// arrived at by running a duck flat. It lives here rather than in `robotd` so there is one
/// mapping: the prototype had it in a CLI *and* re-derived in the app, which is how two
/// screens end up disagreeing about the same pack.
///
/// A non-finite or non-positive reading is 0 — those mean "no answer from the bus", and the
/// caller is expected to report that as unknown rather than to display this number.
pub fn battery_percent(volts: f64) -> f64 {
    if !volts.is_finite() || volts <= 0.0 {
        return 0.0;
    }
    ((volts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V)).clamp(0.0, 1.0) * 100.0
}

// ── voltage-compensated PWM ──────────────────────────────────────────────────
//
// The servos drive their motor with PWM straight off the pack, so a full 8.2 V pack puts
// 8.2 V across the motor at 100 % duty, where a nearly flat one puts 6.2 V. Capping Goal PWM
// at `MOTOR_MAX_V / pack` keeps the most the motor ever sees at about 6 V whatever the charge:
// the robot behaves the same at the top of the pack as near the bottom, and the gears are not
// asked for the extra torque a fresh pack would otherwise hand them.
//
// Goal PWM (100, RAM) rather than PWM Limit (36, EEPROM): PWM Limit only reaches Goal PWM at
// boot, so changing it would need a reboot per servo. Goal PWM takes effect at once and is
// itself capped by PWM Limit, which nothing here writes and so stays at its factory 885.

/// Goal PWM at 100 % duty: the XL330's factory PWM Limit.
pub const GOAL_PWM_MAX: u16 = 885;

/// The most the motor should see, in volts. Goal PWM is set to this fraction of the pack.
pub const MOTOR_MAX_V: f64 = 6.0;

/// Goal PWM that puts at most [`MOTOR_MAX_V`] across the motor on a pack at `volts`.
///
/// 8.2 V (full) gives 648, 73 %; 6.2 V gives 856, 97 %; at or below 6 V, 885. `None` for a
/// non-finite or non-positive reading — "no answer from the bus", the same meaning
/// [`battery_percent`] gives it — so the caller leaves the servos where they are rather than
/// guessing a pack.
pub fn goal_pwm_for(volts: f64) -> Option<u16> {
    if !volts.is_finite() || volts <= 0.0 {
        return None;
    }
    let fraction = (MOTOR_MAX_V / volts).min(1.0);
    Some((fraction * GOAL_PWM_MAX as f64).round() as u16)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The three tables are indexed by the same integer everywhere in the crate. If they
    /// ever diverge in length, every lookup silently reads the wrong joint.
    #[test]
    fn tables_agree_on_length() {
        assert_eq!(JOINT_IDS.len(), NUM_JOINTS);
        assert_eq!(JOINT_NAMES.len(), NUM_JOINTS);
        assert_eq!(DEFAULT_POSITION.len(), NUM_JOINTS);
    }

    /// A duplicated Dynamixel ID makes a `sync_read` return blocks that cannot be matched
    /// back to joints, and a `sync_write` command two joints at once. Both fail in ways
    /// that look like a wiring fault.
    #[test]
    fn ids_are_unique() {
        let mut seen = JOINT_IDS;
        seen.sort_unstable();
        seen.windows(2)
            .for_each(|w| assert_ne!(w[0], w[1], "duplicate Dynamixel ID {}", w[0]));
    }

    /// The default must be byte for byte the setting the robot test settled on; off must be
    /// unreachable rather than merely high, and keep V Fast off zero, which the firmware divides
    /// by.
    #[test]
    fn impact_guard_default_is_the_robot_setting_and_off_never_fires() {
        assert_eq!(
            ImpactGuard::DEFAULT.blocks(),
            [(40, [6, 20, 0x90, 0x01]), (56, [0xFF, 0x7F, 7, 40])]
        );
        let [(_, low), (_, high)] = ImpactGuard::OFF.blocks();
        assert_eq!(u16::from_le_bytes([low[2], low[3]]), 32767, "deceleration");
        assert_eq!(u16::from_le_bytes([high[0], high[1]]), 32767, "i hold");
        assert_eq!(high[3], 100, "pwm fast: no taper");
        assert_ne!(high[2], 0, "v fast");
    }

    /// `bus.impact_guard = false` has to reach V4's switch: off settings behind a switch left on
    /// are still the guard's code path.
    #[test]
    fn only_off_turns_the_v4_switch_off() {
        assert_eq!(ImpactGuard::OFF.enable(), 0);
        assert_eq!(ImpactGuard::DEFAULT.enable(), 1);
    }

    /// V3 has no switch, so off is its settings; V4 is switched off and keeps its own.
    #[test]
    fn off_writes_settings_only_to_the_firmware_without_a_switch() {
        assert!(ImpactGuard::OFF.written_to(3));
        assert!(!ImpactGuard::OFF.written_to(IMPACT_GUARD_ENABLE_FIRMWARE));
        assert!(ImpactGuard::DEFAULT.written_to(3));
        assert!(ImpactGuard::DEFAULT.written_to(IMPACT_GUARD_ENABLE_FIRMWARE));
        assert!(!ImpactGuard::DEFAULT.written_to(53));
    }

    /// Every setting lands at its own address, the two `u16`s little-endian.
    #[test]
    fn impact_guard_settings_fill_their_registers() {
        let guard = ImpactGuard {
            v_min: 2,
            brake_ms: 30,
            decel: 1000,
            i_hold_ma: 800,
            v_fast: 8,
            pwm_fast: 70,
        };
        assert_eq!(
            guard.blocks(),
            [(40, [2, 30, 0xE8, 0x03]), (56, [0x20, 0x03, 8, 70])]
        );
    }

    /// The IMU board shares the bus with the servos, so its ID must not collide with one.
    #[test]
    fn imu_id_does_not_collide_with_a_joint() {
        assert!(!JOINT_IDS.contains(&IMU_DXL_ID));
    }

    /// The replacement path finds a new servo by the ID it ships with. If a joint ever took
    /// ID 1, a fresh servo would be indistinguishable from it — and flashing "the missing
    /// joint" onto ID 1 would re-address a servo that was never missing.
    #[test]
    fn factory_defaults_are_unused_on_the_bus() {
        assert!(!JOINT_IDS.contains(&FACTORY_ID));
        assert_ne!(IMU_DXL_ID, FACTORY_ID);
        assert_ne!(FACTORY_BAUD_RATE, BAUD_RATE);
    }

    /// `shutdown` is the one register whose *bits* are the decision rather than the number:
    /// the input-voltage bit is cleared on purpose, and that is what lets the pack's range run
    /// across a servo rated to 6.0 V. The factory default is 53 — one bit away — so a later
    /// edit that "restores the default" should meet a test rather than a comment.
    #[test]
    fn the_shutdown_mask_clears_the_input_voltage_bit() {
        let want = EXPECTED_REGISTERS
            .iter()
            .find(|(n, _)| *n == "shutdown")
            .map(|&(_, v)| v)
            .expect("shutdown is an expected register");
        const OVERLOAD: u8 = 1 << 5;
        const ELECTRICAL_SHOCK: u8 = 1 << 4;
        const OVERHEATING: u8 = 1 << 2;
        const INPUT_VOLTAGE: u8 = 1 << 0;
        assert_eq!(
            want,
            OVERLOAD | ELECTRICAL_SHOCK | OVERHEATING,
            "the three faults worth latching on, with input-voltage clear"
        );
        assert_eq!(want & INPUT_VOLTAGE, 0);
    }

    /// Every offset must be one the servo will actually honour.
    ///
    /// Homing Offset(20) is only applied within ±1,024 counts in Position Control Mode
    /// (operating mode 3, what this robot runs); the firmware **silently ignores** anything
    /// outside that range while the EEPROM keeps the number, so an out-of-range value looks
    /// applied in every read-back and does nothing (ROBOTIS e-Manual, XL330-M288, "Homing
    /// Offset"). Two ankles sat at ±1196 that way on 2026-11-24. This is the check that would
    /// have caught them, and it is cheap enough to keep.
    #[test]
    fn every_homing_offset_is_legal() {
        const JOINT_MODE_LIMIT: i32 = 1024;
        for id in 0..=u8::MAX {
            let offset = homing_offset(id);
            assert!(
                offset.abs() <= JOINT_MODE_LIMIT,
                "servo {id}: homing offset {offset} is outside +-{JOINT_MODE_LIMIT}, \
                 which the firmware ignores in joint mode"
            );
        }
    }

    /// The knee IDs are positional facts about [`JOINT_IDS`]; a renumbering that moved them
    /// would put the offset on a hip.
    ///
    /// This duck carries a measured offset on every joint rather than the factory's
    /// knees-only convention, so what is worth asserting is that the table still reaches the
    /// knees at all — a `match` arm that fell off during a rebase would silently zero one.
    #[test]
    fn the_knees_carry_a_homing_offset() {
        for (i, &id) in JOINT_IDS.iter().enumerate() {
            if JOINT_NAMES[i].ends_with("_knee") {
                assert_ne!(homing_offset(id), 0, "{}", JOINT_NAMES[i]);
            }
        }
        assert_eq!(homing_offset(0), 0, "an id that is not a joint must be 0");
        assert_eq!(homing_offset(200), 0, "the imu board must be 0");
    }

    /// `MOUTH_INDEX` is used to skip a slot when mapping 14 policy actions onto 15 joints.
    /// Pointing it at the wrong joint would shift every action after it by one.
    #[test]
    fn mouth_index_names_the_mouth() {
        assert_eq!(JOINT_NAMES[MOUTH_INDEX], "mouth");
        assert_eq!(joint_index("mouth"), Some(MOUTH_INDEX));
    }

    /// The ends of the span and the middle of it. Getting the direction wrong here would
    /// report a full pack as flat, which is the kind of thing nobody double-checks.
    #[test]
    fn battery_percent_spans_the_usable_range() {
        assert_eq!(battery_percent(BATTERY_FULL_V), 100.0);
        assert_eq!(battery_percent(BATTERY_EMPTY_V), 0.0);
        assert!((battery_percent(7.4) - 50.0).abs() < 0.001);
    }

    /// Voltages outside the span are ordinary — a fresh pack reads over 8.2 V off the
    /// charger, and a robot being run into the ground reads under 6.6 V. Neither may
    /// produce a percentage outside 0–100 for a caller to display.
    #[test]
    fn battery_percent_clamps_rather_than_extrapolating() {
        assert_eq!(battery_percent(9.5), 100.0);
        assert_eq!(battery_percent(5.0), 0.0);
    }

    /// A bus that did not answer arrives here as 0.0, and NaN is what a mean over an empty
    /// set produces. Both must be 0 rather than a wild number a caller might print.
    #[test]
    fn goal_pwm_holds_the_motor_at_six_volts() {
        assert_eq!(goal_pwm_for(BATTERY_FULL_V), Some(648));
        assert_eq!(goal_pwm_for(6.2), Some(856));
        assert_eq!(goal_pwm_for(MOTOR_MAX_V), Some(GOAL_PWM_MAX));
        // A pack below the motor's voltage cannot be compensated for: full duty, never more.
        assert_eq!(goal_pwm_for(5.0), Some(GOAL_PWM_MAX));
        for v in [6.5, 7.0, 7.4, 8.0, 8.4] {
            let pwm = goal_pwm_for(v).unwrap();
            let motor_v = v * pwm as f64 / GOAL_PWM_MAX as f64;
            assert!(
                (motor_v - MOTOR_MAX_V).abs() < 0.01,
                "{v} V → {pwm} → {motor_v} V"
            );
        }
    }

    #[test]
    fn goal_pwm_is_not_guessed_without_a_reading() {
        assert_eq!(goal_pwm_for(0.0), None);
        assert_eq!(goal_pwm_for(-1.0), None);
        assert_eq!(goal_pwm_for(f64::NAN), None);
    }

    #[test]
    fn battery_percent_treats_no_reading_as_zero() {
        assert_eq!(battery_percent(0.0), 0.0);
        assert_eq!(battery_percent(f64::NAN), 0.0);
        assert_eq!(battery_percent(-1.0), 0.0);
    }

    /// The mouth range is the prototype's: −5° closed, +30° open. A fraction outside 0..1
    /// (or a NaN from a broken client) must clamp rather than command a servo past travel.
    #[test]
    fn mouth_target_spans_the_prototype_range() {
        assert!((mouth_target(0.0) - (-5.0f64.to_radians())).abs() < 1e-12);
        assert!((mouth_target(1.0) - 30.0f64.to_radians()).abs() < 1e-12);
        assert_eq!(mouth_target(-3.0), mouth_target(0.0));
        assert_eq!(mouth_target(7.0), mouth_target(1.0));
        assert_eq!(mouth_target(f64::NAN), mouth_target(0.0));
    }

    /// The legs are mirrored: the roll/pitch/ankle pairs are equal and opposite. A sign
    /// typo in the home pose is invisible by inspection and makes the robot stand crooked.
    #[test]
    fn home_pose_legs_are_mirrored() {
        for (left, right) in [
            ("left_hip_roll", "right_hip_roll"),
            ("left_hip_pitch", "right_hip_pitch"),
            ("left_knee", "right_knee"),
            ("left_ankle", "right_ankle"),
        ] {
            let l = DEFAULT_POSITION[joint_index(left).unwrap()];
            let r = DEFAULT_POSITION[joint_index(right).unwrap()];
            assert!(
                (l + r).abs() < 1e-9,
                "{left} ({l}) and {right} ({r}) should be equal and opposite"
            );
        }
    }
}
