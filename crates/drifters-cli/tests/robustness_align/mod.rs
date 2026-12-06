//! Arbitrary drives through the initial aligner, and what must survive them.
//!
//! One decoder and one set of properties, used twice: by the `align` target in
//! `fuzz/`, which searches for an input that breaks a property, and by
//! `tests/aligner_robustness.rs`, which replays seeded drives and every
//! regression on the stable toolchain.
//!
//! An input is a configuration, a vehicle, and a script. The script stops the
//! vehicle, pulls away, and turns, which a simulated IMU and GNSS
//! receiver report, and it can make either misbehave: samples out of order,
//! repeated or after a gap, values that are not numbers or are absurd, fixes
//! that are late, early, wrong, or invalid. The kinematics are the full
//! strapdown equations, so that a clean drive does align and the search reaches
//! the code past leveling, but the sensor itself is perfect apart from
//! vibration: what is under test is that there is an answer of the promised
//! form, not how accurate it is. `tests/alignment.rs` judges accuracy.
//!
//! After every call:
//!
//! - nothing has panicked;
//! - the phase returned is the phase reported, and the status is finite;
//! - an input the aligner documents as ignored, because it is invalid or does
//!   not advance time, changed nothing;
//! - once aligned, it stays aligned with the same result until reset;
//! - the result is finite, its attitude is a unit quaternion, every sigma can
//!   serve as one, it is stamped with the sample that completed it, and both
//!   engines accept it as their starting state and run from it.

use drifters_core::align::{AlignConfig, AlignPhase, Aligner, Alignment, HeadingSource};
use drifters_core::earth::Wgs84;
use drifters_core::frames::{Lla, Ned};
use drifters_core::math::{DEG_TO_RAD, Quat, Vec3};
use drifters_core::time::GpsTime;
use drifters_core::types::{GnssFix, ImuNoise, ImuSample, usable_sigma};
use drifters_eqf::{EqfEngine, EqfOptions};
use drifters_eskf::{GinsEngine, GinsOptions};

type F = f64;

/// Most script steps decoded from one input.
pub const MAX_STEPS: usize = 256;

/// Most IMU samples one input may generate, so that a run stays short.
pub const MAX_SAMPLES: usize = 40_000;

const PI: F = core::f64::consts::PI;

/// Values arithmetic does not like, for the glitches and ruined settings.
const SPECIAL: [F; 8] = [
    F::NAN,
    F::INFINITY,
    F::NEG_INFINITY,
    0.0,
    -1.0,
    1e300,
    1e-300,
    F::MAX,
];

/// Bytes consumed from the front; running out gives zeros, so every field of a
/// short input still has a value.
struct Input<'a> {
    bytes: &'a [u8],
}

impl Input<'_> {
    fn byte(&mut self) -> u8 {
        match self.bytes.split_first() {
            Some((&first, rest)) => {
                self.bytes = rest;
                first
            }
            None => 0,
        }
    }

    fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }

    fn count(&mut self, low: usize, high: usize) -> usize {
        low + usize::from(self.byte()) % (high - low + 1)
    }

    fn pick<T: Copy>(&mut self, choices: &[T]) -> T {
        choices[usize::from(self.byte()) % choices.len()]
    }

    /// A value within `scale` of `center`.
    fn value(&mut self, center: F, scale: F) -> F {
        center + scale * F::from(self.byte() as i8) / 128.0
    }
}

/// Run one input. Panics if a property fails.
pub fn exercise(bytes: &[u8]) {
    drive(bytes);
}

/// Run one input, and report how many times it aligned and the last result,
/// for the tests that check a clean drive gets that far.
#[allow(dead_code)]
pub fn alignments(bytes: &[u8]) -> (u32, Option<Alignment>) {
    drive(bytes).map_or((0, None), |d| (d.alignments, d.last))
}

fn drive(bytes: &[u8]) -> Option<Drive> {
    let mut input = Input { bytes };
    let config = config(&mut input);
    let Ok(aligner) = Aligner::new(config) else {
        assert!(config.validate().is_some(), "refused a valid configuration");
        return None;
    };
    assert!(
        config.validate().is_none(),
        "accepted an invalid configuration"
    );
    let mut drive = Drive {
        aligner,
        vehicle: Vehicle::new(&mut input),
        receiver: Receiver::default(),
        aligned: None,
        last_time: None,
        samples: 0,
        alignments: 0,
        last: None,
    };
    for _ in 0..MAX_STEPS {
        if input.is_empty() || drive.samples >= MAX_SAMPLES {
            break;
        }
        drive.step(&mut input);
    }
    Some(drive)
}

/// The configuration: a sensor grade, the aligner's timing and limits, and now
/// and then one setting ruined, which must be refused rather than trusted.
fn config(input: &mut Input<'_>) -> AlignConfig {
    let mut noise = ImuNoise::default();
    let grade = 10f64.powi(input.count(0, 4) as i32 - 2);
    noise.gyro_arw = noise.gyro_arw * grade;
    noise.accel_vrw = noise.accel_vrw * grade;
    noise.gyro_bias_std = noise.gyro_bias_std * grade;
    noise.accel_bias_std = noise.accel_bias_std * grade;

    let mut config = AlignConfig::new(noise);
    // A turn-on gyro bias small enough to gyrocompass, or too large to.
    config.gyro_bias_prior = config.gyro_bias_prior * input.pick(&[1e-3, 1.0, 1e3]);
    config.accel_bias_prior = config.accel_bias_prior * input.pick(&[0.1, 1.0, 10.0]);
    config.antenna_lever_arm = Vec3::new(
        input.value(0.0, 2.0),
        input.value(0.0, 2.0),
        input.value(0.0, 2.0),
    );
    config.block = input.pick(&[0.05, 0.1, 0.25, 1.0]);
    config.min_rest = config.block * input.count(4, 24) as F;
    config.max_motion = input.pick(&[2.0, 10.0, 60.0]);
    config.heading_std_target = input.pick(&[1.0, 3.0, 10.0, 30.0]) * DEG_TO_RAD;
    config.heading_std_limit = config.heading_std_target * input.pick(&[1.0, 2.0, 5.0]);
    config.max_imu_gap = input.pick(&[0.02, 0.25, 2.0]);
    let rest = input.pick(&[0.3, 1.0, 10.0]);
    let r = &mut config.rest;
    r.gyro_std_max *= rest;
    r.accel_std_max *= rest;
    r.gyro_step_max *= rest;
    r.accel_step_max *= rest;
    r.speed_max *= rest;
    r.position_gate *= rest;

    let ruin = input.byte();
    if ruin < 40 {
        let v = SPECIAL[usize::from(ruin) % SPECIAL.len()];
        match ruin / 8 {
            0 => config.block = v,
            1 => config.heading_std_target = v,
            2 => config.gyro_bias_prior.x = v,
            3 => config.imu_noise.gyro_arw.y = v,
            _ => config.antenna_lever_arm.z = v,
        }
    }
    config
}

/// A vehicle on a rotating Earth, carrying a perfect IMU on a tilted mount at
/// any yaw, and its antenna on the configured lever arm.
struct Vehicle {
    time: GpsTime,
    dt: F,
    position: Lla,
    speed: F,
    course: F,
    mount: Quat,
    vibration: F,
    state: u64,
}

impl Vehicle {
    fn new(input: &mut Input<'_>) -> Self {
        let lat = input.value(0.0, 85.0) * DEG_TO_RAD;
        let lon = input.value(0.0, 180.0) * DEG_TO_RAD;
        let height = input.value(0.0, 2000.0);
        let start = input.pick(&[
            GpsTime::from_nanos(1_000_000_000),
            GpsTime::new(2300, 345_600.0),
        ]);
        Self {
            time: start,
            dt: input.pick(&[0.0025, 0.005, 0.01, 0.02, 0.1]),
            position: Lla::new(lat, lon, height),
            speed: 0.0,
            course: input.value(0.0, PI),
            mount: Quat::from_euler(
                input.value(0.0, 0.2),
                input.value(0.0, 0.2),
                input.value(0.0, PI),
            ),
            vibration: input.pick(&[0.0, 0.003, 0.03, 0.3]),
            state: u64::from(input.byte()) | 0x100,
        }
    }

    /// Uniform on (−1, 1): its shape does not matter here, only that the
    /// rest is not perfectly still.
    fn jitter(&mut self) -> F {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        (self.state >> 11) as F / (1u64 << 52) as F - 1.0
    }

    fn attitude(&self) -> Quat {
        Quat::from_euler(0.0, 0.0, self.course) * self.mount
    }

    fn velocity(&self) -> Vec3 {
        Vec3::new(
            self.speed * self.course.cos(),
            self.speed * self.course.sin(),
            0.0,
        )
    }

    /// Move on by one sample under a forward acceleration and a turn rate.
    fn step(&mut self, accel: F, turn: F) -> ImuSample {
        let dt = self.dt;
        let speed = self.speed + 0.5 * accel * dt;
        let course = self.course + 0.5 * turn * dt;
        let (sin, cos) = course.sin_cos();
        let velocity = Vec3::new(speed * cos, speed * sin, 0.0);
        let acceleration =
            Vec3::new(cos, sin, 0.0) * accel + Vec3::new(-sin, cos, 0.0) * (speed * turn);
        let p = self.position;
        let earth = Wgs84::omega_ie_n(p.lat);
        let transport = Wgs84::omega_en_n(p.lat, p.height, velocity);
        let q = Quat::from_euler(0.0, 0.0, course) * self.mount;
        let rate = q.rotate_inverse(Vec3::new(0.0, 0.0, turn) + earth + transport);
        let force = q.rotate_inverse(
            acceleration - Wgs84::gravity_n(p.lat, p.height)
                + (earth * 2.0 + transport).cross(velocity),
        );
        let shake = Vec3::new(self.jitter(), self.jitter(), self.jitter()) * self.vibration;
        let wobble =
            Vec3::new(self.jitter(), self.jitter(), self.jitter()) * (0.1 * self.vibration);
        self.position = p.shifted_linear(Ned::from_vec3(velocity * dt));
        self.speed += accel * dt;
        self.course += turn * dt;
        self.time = self.time.add_seconds(dt);
        ImuSample::from_rates(self.time, dt, rate + wobble, force + shake)
    }

    /// What a receiver would report for its epoch `age` seconds ago.
    fn fix(&self, receiver: &Receiver, lever_arm: Vec3, age: F) -> GnssFix {
        let velocity = self.velocity();
        let antenna = self.attitude().rotate(lever_arm) - velocity * age;
        GnssFix {
            time: self.time.add_seconds(-age),
            position: self.position.shifted_linear(Ned::from_vec3(antenna)),
            position_std: Vec3::splat(receiver.sigma),
            velocity: receiver.velocity.then_some(Ned::from_vec3(velocity)),
            velocity_std: Vec3::splat(receiver.velocity_sigma),
        }
    }
}

/// How the receiver reports: how often, how well, and how late.
#[derive(Clone, Copy)]
struct Receiver {
    /// Samples between fixes; zero for none.
    every: usize,
    sigma: F,
    velocity: bool,
    velocity_sigma: F,
    /// Seconds between a fix's epoch and its delivery; negative is ahead.
    latency: F,
}

impl Default for Receiver {
    fn default() -> Self {
        Self {
            every: 100,
            sigma: 0.5,
            velocity: true,
            velocity_sigma: 0.05,
            latency: 0.0,
        }
    }
}

struct Drive {
    aligner: Aligner,
    vehicle: Vehicle,
    receiver: Receiver,
    /// The result, once aligned, which must not change until a reset.
    aligned: Option<Alignment>,
    /// The latest sample the aligner took, which a sample must follow to be
    /// taken.
    last_time: Option<GpsTime>,
    samples: usize,
    alignments: u32,
    last: Option<Alignment>,
}

impl Drive {
    fn step(&mut self, input: &mut Input<'_>) {
        match input.byte() % 8 {
            // Standing, or moving: forward acceleration and a turn rate.
            0 => self.run(4 * input.count(1, 250), 0.0, 0.0),
            1 => {
                let accel = input.value(0.0, 3.0);
                let turn = input.value(0.0, 0.4);
                self.run(4 * input.count(1, 250), accel, turn);
            }
            2 => {
                let period = input.pick(&[0.0, 0.2, 1.0, 5.0]);
                self.receiver = Receiver {
                    every: (period / self.vehicle.dt).round() as usize,
                    sigma: input.pick(&[0.02, 0.5, 3.0, 30.0]),
                    velocity: input.byte() & 1 == 0,
                    velocity_sigma: input.pick(&[0.01, 0.1, 1.0]),
                    latency: input.pick(&[0.0, 0.05, 0.3, 0.8, -0.1]),
                };
            }
            3 => self.imu_glitch(input),
            4 => self.gnss_glitch(input),
            5 => {
                self.aligner.reset();
                self.aligned = None;
                self.last_time = None;
            }
            6 => {
                let dt = input.pick(&[0.0025, 0.005, 0.01, 0.02, 0.1]);
                self.receiver.every =
                    (self.receiver.every as F * self.vehicle.dt / dt).round() as usize;
                self.vehicle.dt = dt;
            }
            _ => {
                let age = input.value(0.0, 2.0);
                let fix = self.vehicle.fix(&self.receiver, self.lever_arm(), age);
                self.gnss(&fix);
            }
        }
    }

    fn lever_arm(&self) -> Vec3 {
        self.aligner.config().antenna_lever_arm
    }

    fn run(&mut self, n: usize, accel: F, turn: F) {
        for _ in 0..n.min(MAX_SAMPLES.saturating_sub(self.samples)) {
            let sample = self.vehicle.step(accel, turn);
            self.imu(&sample);
            let every = self.receiver.every;
            if every > 0 && self.samples.is_multiple_of(every) {
                let fix = self
                    .vehicle
                    .fix(&self.receiver, self.lever_arm(), self.receiver.latency);
                self.gnss(&fix);
            }
        }
    }

    fn imu_glitch(&mut self, input: &mut Input<'_>) {
        let kind = input.byte() % 10;
        let v = SPECIAL[usize::from(input.byte()) % SPECIAL.len()];
        let mut sample = self.vehicle.step(0.0, 0.0);
        match kind {
            0 => sample.dtheta.x = v,
            1 => sample.dvel.z = v,
            2 => sample.dt = v,
            // Repeated, or from the past.
            3 => sample.time = self.last_time.unwrap_or(sample.time),
            4 => sample.time = sample.time.add_seconds(-input.value(1.0, 1.0)),
            // A hole in the stream, short or very long.
            5 => {
                let gap = input.pick(&[0.05, 0.3, 3.0, 1e5]);
                self.vehicle.time = self.vehicle.time.add_seconds(gap);
                sample.time = self.vehicle.time;
            }
            // Absurd but valid: a shock, or an interval that disagrees with
            // the time stamps.
            6 => {
                sample.dtheta = sample.dtheta * v.abs().min(1e12);
                sample.dvel = sample.dvel * v.abs().min(1e12);
            }
            7 => sample.dt = input.pick(&[1e-9, 0.5, 10.0]),
            8 => sample.dtheta = Vec3::splat(input.value(0.0, 10.0)),
            _ => sample.dvel = Vec3::splat(input.value(0.0, 100.0)),
        }
        self.imu(&sample);
    }

    fn gnss_glitch(&mut self, input: &mut Input<'_>) {
        let kind = input.byte() % 10;
        let v = SPECIAL[usize::from(input.byte()) % SPECIAL.len()];
        let mut fix = self.vehicle.fix(&self.receiver, self.lever_arm(), 0.0);
        match kind {
            0 => fix.position.lat = v,
            1 => fix.position.height = v,
            2 => fix.position_std.y = v,
            3 => fix.velocity = Some(Ned::new(v, 0.0, 0.0)),
            4 => fix.velocity_std.x = v,
            // Valid and wrong: a jump, a velocity from another vehicle, a
            // sigma far too small or far too large.
            5 => {
                let jump = Ned::new(input.value(0.0, 2000.0), input.value(0.0, 2000.0), 0.0);
                fix.position = fix.position.shifted(jump);
            }
            6 => {
                fix.velocity = Some(Ned::new(
                    input.value(0.0, 60.0),
                    input.value(0.0, 60.0),
                    0.0,
                ))
            }
            7 => fix.position_std = Vec3::splat(input.pick(&[1e-6, 1e5, 1e100])),
            8 => fix.velocity_std = Vec3::splat(input.pick(&[1e-6, 1e5, 1e100])),
            _ => fix.position = Lla::new(input.value(0.0, 1.6), input.value(0.0, 3.2), 0.0),
        }
        self.gnss(&fix);
    }

    fn imu(&mut self, sample: &ImuSample) {
        self.samples += 1;
        let ignored = !sample.is_valid()
            || self
                .last_time
                .is_some_and(|last| sample.time.seconds_since(last) <= 0.0);
        let before = (ignored && self.aligned.is_none()).then(|| format!("{:?}", self.aligner));
        let phase = self.aligner.add_imu(sample);
        if let Some(before) = before {
            assert_eq!(
                before,
                format!("{:?}", self.aligner),
                "an ignored sample changed the aligner: {sample:?}"
            );
        } else if !ignored && self.aligned.is_none() {
            self.last_time = Some(sample.time);
        }
        assert_eq!(
            phase,
            self.aligner.phase(),
            "add_imu returned a phase it is not in"
        );
        self.check_status();
        self.check_result(Some(sample));
    }

    fn gnss(&mut self, fix: &GnssFix) {
        let before =
            (!fix.is_valid() && self.aligned.is_none()).then(|| format!("{:?}", self.aligner));
        self.aligner.add_gnss(fix);
        if let Some(before) = before {
            assert_eq!(
                before,
                format!("{:?}", self.aligner),
                "an invalid fix changed the aligner: {fix:?}"
            );
        }
        self.check_status();
        self.check_result(None);
    }

    fn check_status(&self) {
        let status = self.aligner.status();
        assert_eq!(status.phase, self.aligner.phase());
        assert!(
            status.rest_time.is_finite() && status.rest_time >= 0.0,
            "{status:?}"
        );
        assert!(
            status.motion_time.is_finite() && status.motion_time >= 0.0,
            "{status:?}"
        );
        if let Some(h) = status.heading_std {
            assert!(h.is_finite() && h > 0.0, "{status:?}");
        }
    }

    /// The result, if there is one: unchanged since it appeared, or, the first
    /// time, stamped with `sample` and fit for an engine.
    fn check_result(&mut self, sample: Option<&ImuSample>) {
        let phase = self.aligner.phase();
        let Some(&result) = self.aligner.alignment() else {
            assert_ne!(phase, AlignPhase::Aligned, "aligned with no alignment");
            assert!(
                self.aligned.is_none(),
                "the alignment disappeared without a reset"
            );
            return;
        };
        assert_eq!(phase, AlignPhase::Aligned);
        if let Some(earlier) = self.aligned {
            assert_eq!(
                format!("{earlier:?}"),
                format!("{result:?}"),
                "the alignment changed"
            );
            return;
        }
        let sample = sample.expect("a fix completed the alignment; only a sample can");
        assert_eq!(
            result.time, sample.time,
            "not stamped with the sample that completed it"
        );
        check_alignment(&result, self.aligner.config());
        both_engines_start_from(&result, sample);
        self.aligned = Some(result);
        self.alignments += 1;
        self.last = Some(result);
    }
}

fn check_alignment(a: &Alignment, config: &AlignConfig) {
    assert!(a.pva.is_finite(), "{a:?}");
    assert!(a.pva.position.is_valid(), "{a:?}");
    let q = a.pva.attitude.quat();
    assert!(
        (q.norm() - 1.0).abs() < 1e-9,
        "attitude is not a unit quaternion: {a:?}"
    );
    let e = &a.imu_error;
    for v in [e.gyro_bias, e.accel_bias, e.gyro_scale, e.accel_scale] {
        assert!(v.is_finite(), "{a:?}");
    }
    for sigmas in [
        a.position_std,
        a.velocity_std,
        a.attitude_std,
        a.gyro_bias_std,
        a.accel_bias_std,
        a.gyro_scale_std,
        a.accel_scale_std,
    ] {
        assert!(
            sigmas.to_array().into_iter().all(usable_sigma),
            "a sigma that cannot serve as one: {sigmas:?} in {a:?}"
        );
    }
    assert_eq!(a.antenna_lever_arm, config.antenna_lever_arm);
    assert!(a.rest_time.is_finite() && a.rest_time >= 0.0, "{a:?}");
    assert!(a.motion_time.is_finite() && a.motion_time >= 0.0, "{a:?}");
    // With no rest, only the start in motion can have finished it, and from
    // velocity it saw change.
    if a.rest_time == 0.0 {
        assert!(
            config.in_motion
                && a.heading_source == HeadingSource::GnssVelocity
                && a.motion_time > 0.0,
            "aligned with neither a rest nor a start in motion: {a:?}"
        );
    }
    if a.heading_source == HeadingSource::Gyrocompass {
        assert_eq!(a.motion_time, 0.0, "gyrocompassed, yet used motion: {a:?}");
    }
}

/// Both engines take the alignment as their initial state and accept the
/// sample that completed it as their first.
fn both_engines_start_from(a: &Alignment, sample: &ImuSample) {
    let mut eskf = GinsEngine::new(GinsOptions::default().with_alignment(a))
        .unwrap_or_else(|e| panic!("the ESKF refused an alignment: {e:?}, {a:?}"));
    let mut eqf = EqfEngine::new(EqfOptions::default().with_alignment(a))
        .unwrap_or_else(|e| panic!("the EqF refused an alignment: {e:?}, {a:?}"));
    eskf.add_imu(*sample)
        .expect("the ESKF refused its first sample");
    eqf.add_imu(*sample)
        .expect("the EqF refused its first sample");
    assert!(eskf.nav_state().pva.is_finite());
    assert!(eqf.nav_state().pva.is_finite());
}
