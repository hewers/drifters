//! The `align` fuzz target's properties, on stable.
//!
//! `fuzz/fuzz_targets/align.rs` searches for a drive that breaks one of the
//! aligner's promises. This replays seeded drives, so that every `cargo test`
//! covers the same ground without nightly; it is where an input the fuzzer
//! finds gets pinned. It also checks that clean drives align, by each source of
//! heading, without which the fuzzer would only be exploring leveling.

mod robustness_align;

use drifters_core::align::HeadingSource;
use robustness_align::{alignments, exercise};

/// Seeded drives.
const SEEDS: u64 = 64;

/// xorshift64*, so that a failure names a seed that reproduces it anywhere.
fn seeded_bytes(seed: u64, length: usize) -> Vec<u8> {
    let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
    (0..length)
        .map(|_| {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            (state.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 56) as u8
        })
        .collect()
}

/// A configuration and vehicle in the encoding `robustness_align` decodes:
/// `gyro` picks the turn-on gyro bias prior, so whether gyrocompassing can
/// meet the target.
fn header(gyro: u8) -> Vec<u8> {
    vec![
        2, // grade: the default sensor
        gyro, 1, // gyro prior, accel prior ×1
        0, 0, 0, // lever arm: none
        1, 16, // 0.1 s blocks, 2 s of rest (4 + 16 blocks)
        2, 1, 0, // 60 s of motion; a 3° target and a 3° limit
        1, 1,   // 0.25 s gap limit; default rest limits
        255, // nothing ruined
        40, 20, 0, // 28°N 28°E, 0 m
        1, // starting in week 2300
        2, // 100 Hz
        30, 0, 0, 90, // course, mount roll, pitch, yaw
        1, 77, // a little vibration; jitter seed
    ]
}

#[test]
fn a_clean_drive_aligns_from_motion() {
    // A large turn-on gyro bias, so heading has to come from the drive.
    let mut input = header(2);
    // Stand for 4 s; pull away at 1.5 m/s² while turning gently, for 10 s.
    input.extend([0, 100, 1, 48, 6, 249]);
    let (count, result) = alignments(&input);
    let source = result.map(|a| a.heading_source);
    assert_eq!(count, 1, "never aligned");
    assert!(
        matches!(
            source,
            Some(HeadingSource::GnssVelocity | HeadingSource::GnssDisplacement)
        ),
        "{source:?}"
    );
}

#[test]
fn a_clean_rest_gyrocompasses() {
    // A turn-on gyro bias small enough for the Earth's rate to show.
    let mut input = header(0);
    // Stand for 40 s.
    input.extend([0, 249, 0, 249, 0, 249, 0, 249]);
    let (count, result) = alignments(&input);
    assert_eq!(count, 1, "never aligned");
    assert_eq!(
        result.map(|a| a.heading_source),
        Some(HeadingSource::Gyrocompass)
    );
}

/// Found by this harness, shrunk from a seeded drive: a fix whose velocity was
/// finite and absurd, arriving before the heading fit had three epochs to test
/// it against, became the heading and the velocity the alignment handed over,
/// which the EqF then refused.
#[test]
fn an_absurd_fix_early_in_the_motion_is_kept_out() {
    let mut input = header(0);
    input.extend([
        171, 16, 70, // one sample with its increments scaled by 1e-300
        8, 128, // stand for 5.16 s
        65, 200, 41, 56, // reverse at 1.3 m/s² through a 0.13 rad/s turn, 2.28 s
        44, 253, 207, // a fix claiming 1.8e308 m/s north
        121, // four more samples
    ]);
    exercise(&input);
    let (_, result) = alignments(&input);
    if let Some(a) = result {
        assert!(a.pva.velocity.norm() < 30.0, "{a:?}");
    }
}

/// Found by the `align` fuzz target: three fixes at rest, one of them claiming
/// a sigma of 1e100 m, then 2.56 s of standing still. The aligner gyrocompassed
/// and handed over the rest fixes' sigma, 3.3e99 m, past the largest variance
/// either engine will start from, and the ESKF refused it.
#[test]
fn a_hopeless_fix_leaves_a_sigma_an_engine_can_take() {
    exercise(&[
        // Configuration, then vehicle.
        5, 254, 61, 255, 255, 252, 33, 233, 63, 255, 33, 53, 254, 254, //
        254, 255, 255, 211, 182, 0, 159, 23, 238, 0, 0, //
        159, 123, // a fix 1.9 s old
        156, 27, 182, 182, // a fix claiming a 1e100 m sigma
        111, 122, // a fix 1.9 s old
        232, 63, // standing still for 2.56 s
    ]);
}

/// Found by the `align` fuzz target: a configuration whose antenna lever arm
/// is 1.8e308 m down, which is finite and so passed validation, then one fix
/// and 30 s standing still. The aligner gyrocompassed and reduced the fix by
/// the lever arm to a height of 1.8e308 m. It now starts again rather than
/// hand that over, so with this configuration it never aligns.
#[test]
fn an_absurd_lever_arm_gives_no_alignment_rather_than_a_wrong_one() {
    let input = [
        // Configuration, its last byte putting `f64::MAX` in the lever arm's z.
        190, 161, 65, 61, 255, 182, 65, 61, 255, 255, 255, 182, 0, 39, //
        240, 127, 190, 231, 58, 190, 190, 190, 190, 188, 79, // vehicle, 50 Hz
        188, 79, 255, 255, 255, // a fix
        0, 190, 0, 182, // standing still for 15.3 s, then 14.6 s
    ];
    exercise(&input);
    assert_eq!(alignments(&input).0, 0);
}

#[test]
fn seeded_drives_keep_every_promise() {
    for seed in 0..SEEDS {
        for gyro in [0, 2] {
            // A clean start, then whatever the seed says.
            let mut input = header(gyro);
            input.extend([0, 100]);
            input.extend(seeded_bytes(seed, 600));
            exercise(&input);
            // And a configuration from the seed as well.
            exercise(&seeded_bytes(seed ^ 0xa5a5, 600));
        }
    }
}

#[test]
fn degenerate_inputs_are_inputs_too() {
    exercise(&[]);
    exercise(&[0xff; 64]);
    exercise(&[0x00; 64]);
    exercise(&header(2));
}
