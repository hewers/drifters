//! The pipeline from the driver's `Sample` onward, on the host: everything
//! but the SPI bus.

use drifters_core::align::AlignPhase;
use drifters_core::earth::Wgs84;
use drifters_core::frames::{Lla, Ned};
use drifters_core::math::{DEG_TO_RAD, Vec3};
use drifters_core::time::GpsTime;
use drifters_core::types::GnssFix;
use icm426xx::{Sample, Timestamp};
use icm42688_imu::{Feed, Pipeline, to_body};

const TICK: f64 = 16.0e-6;

fn sample(tick: u16, rate: Vec3, force: Vec3) -> Sample {
    // The chip's axes from the body's: the half turn is its own inverse.
    let chip = |v: Vec3| (v.x as f32, -v.y as f32, -v.z as f32);
    Sample {
        accel: Some(chip(force)),
        gyro: Some(chip(rate)),
        temperature_celsius: 25.0,
        timestamp: Timestamp::OdrTimestamp(tick),
    }
}

#[test]
fn the_chip_axes_become_forward_right_down() {
    // Face up and level, the chip feels gravity's reaction up its z axis,
    // which is up the body's down axis.
    assert_eq!(to_body((0.0, 0.0, 9.8)).z, -9.8_f32 as f64);
    // Turning left is positive about the chip's z, which points up.
    assert!(to_body((0.0, 0.0, 0.1)).z < 0.0);
    assert!(to_body((1.0, 0.0, 0.0)).x > 0.0);
}

#[test]
fn the_clock_counts_ticks_across_the_wrap() {
    let start = GpsTime::from_tow(100.0);
    let mut feed = Feed::new(start);
    let rest = Vec3::new(0.0, 0.0, -9.8);
    assert!(feed.sample(&sample(65_000, Vec3::ZERO, rest)).is_none());
    // 65 000 to 312 is 848 ticks across the wrap: 13.568 ms.
    let s = feed
        .sample(&sample(312, Vec3::ZERO, rest))
        .expect("an increment");
    assert_eq!(s.time.nanos_since(start), 848 * 16_000);
    assert!((s.dt - 0.013_568).abs() < 1e-12);
    assert!((s.dvel.z - -9.8_f32 as f64 * s.dt).abs() < 1e-9);
    // A packet without a rate is skipped and leaves the clock where it was.
    let mut gap = sample(624, Vec3::ZERO, rest);
    gap.gyro = None;
    assert!(feed.sample(&gap).is_none());
    let next = feed
        .sample(&sample(936, Vec3::ZERO, rest))
        .expect("an increment");
    assert_eq!(next.time.nanos_since(s.time), 624 * 16_000);
}

/// Fifteen seconds at rest, then a pull-away north at 1 m/s² for fifteen,
/// with a fix a second. The sensor carries a gyro bias inside the part's
/// typical offset and an accelerometer offset, which the rest measures.
#[test]
fn a_rest_and_a_pull_away_align_and_hand_over() {
    let here = Lla::from_degrees(47.4, 8.5, 400.0);
    let start = GpsTime::from_tow(5000.0);
    let gyro_bias = Vec3::new(0.3, -0.2, 0.4) * DEG_TO_RAD;
    let accel_bias = Vec3::new(0.05, -0.08, 0.12);
    let earth = Wgs84::omega_ie_n(here.lat);
    let gravity = Wgs84::gravity_n(here.lat, here.height);
    let (rest, accelerating) = (15.0, 15.0);
    let a = 1.0;
    let motion = |t: f64| {
        let s = (t - rest).clamp(0.0, accelerating);
        // Speed and distance north, and the acceleration.
        let after = (t - rest - accelerating).max(0.0);
        let speed = a * s;
        let north = 0.5 * a * s * s + speed * after;
        let accel = if t > rest && t <= rest + accelerating {
            a
        } else {
            0.0
        };
        (north, speed, accel)
    };

    let mut pipeline = Pipeline::new(start);
    let mut next_fix = 1.0;
    let first_tick: u16 = 40_000;
    let (mut ticks, mut handed_over) = (0_u64, None);
    while (ticks as f64) * TICK < rest + accelerating + 5.0 {
        // 200 Hz is 312.5 ticks: the sensor alternates.
        ticks += if ticks % 625 == 0 { 312 } else { 313 };
        let t = ticks as f64 * TICK;
        while next_fix <= t {
            let (north, speed, _) = motion(next_fix);
            let fix = GnssFix {
                velocity: Some(Ned::new(speed, 0.0, 0.0)),
                velocity_std: Vec3::splat(0.05),
                ..GnssFix::position_only(
                    start.add_seconds(next_fix),
                    here.shifted(Ned::new(north, 0.0, 0.0)),
                    Vec3::splat(0.3),
                )
            };
            pipeline.gnss(&fix);
            next_fix += 1.0;
        }
        let (_, _, accel) = motion(t);
        // Level and facing north, the body axes are north, east and down.
        let force = Vec3::new(accel, 0.0, 0.0) - gravity + accel_bias;
        let tick = first_tick.wrapping_add(ticks as u16);
        pipeline
            .imu(&sample(tick, earth + gyro_bias, force))
            .expect("every sample taken");
        if handed_over.is_none() && pipeline.nav_state().is_some() {
            handed_over = Some(t);
        }
    }

    let handed_over = handed_over.expect("aligned and handed over");
    assert_eq!(pipeline.phase(), AlignPhase::Aligned);
    let state = pipeline.nav_state().expect("the engine runs");
    let t = ticks as f64 * TICK;
    let (north, speed, _) = motion(t);
    let truth = here.shifted(Ned::new(north, 0.0, 0.0));
    let position = state.position().ned_from(truth).norm();
    let velocity = (state.velocity().to_vec3() - Vec3::new(speed, 0.0, 0.0)).norm();
    let heading = state.euler().yaw / DEG_TO_RAD;
    println!(
        "handed over at {handed_over:.1} s; at {t:.1} s: position {position:.2} m, \
         velocity {velocity:.3} m/s, heading {heading:.2} deg"
    );
    assert!(handed_over > rest, "aligned before the vehicle moved");
    assert!(position < 1.0, "position {position:.2} m");
    assert!(velocity < 0.1, "velocity {velocity:.3} m/s");
    assert!(heading.abs() < 1.0, "heading {heading:.2} deg");
}
