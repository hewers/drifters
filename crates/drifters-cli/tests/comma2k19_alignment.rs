//! In-motion alignment on every comma2k19 segment present.
//!
//! The segments are **not committed**. `docs/datasets.md` fetches the 64 of
//! the demo split into `datasets/comma2k19/`. With fewer than
//! [`MIN_SEGMENTS`] there, this test says so and passes: one segment's
//! heading error is an anecdote, not a check of a sigma.
//!
//! # What this does and does not prove
//!
//! Nearly every segment starts at highway speed, so the aligner has no rest to
//! level from or to measure the gyro at, and the phone-class IMU's biases are
//! unknown. The heading it hands over is compared with comma's post-processed
//! pose at the same epoch, through the fitted mount, and each error is divided
//! by the sigma handed over with it. That holds the fit from a start in motion
//! to what the simulation in `alignment.rs` leaves out: a receiver that
//! reports no vertical velocity, ten fixes a second whose errors are
//! correlated, and an IMU whose errors are more than biases.
//!
//! The reference is comma's estimate, not survey truth, and the mount it is
//! seen through was fitted on the July drives. Both are good to a fraction of
//! a degree, well inside the errors judged here.

use std::path::Path;

use drifters_cli::{comma, gsdc_imu_noise};
use drifters_core::align::{AlignConfig, Aligner};
use drifters_core::math::{DEG_TO_RAD, wrap_pi};

/// Fewer segments than this, and the statistics below mean nothing.
const MIN_SEGMENTS: usize = 20;
/// Observed 62 of 64.
const MIN_ALIGNED_FRACTION: f64 = 0.9;
/// Observed 3.73°, with a median of 1.84°.
const MAX_HEADING_RMS_DEG: f64 = 6.0;
/// Observed 1.27. The simulated alignments are held to the same 1.6.
const MAX_NORMALIZED_RMS: f64 = 1.6;
/// Observed 3 of 62.
const MAX_BEYOND_THREE_SIGMA_FRACTION: f64 = 0.1;

/// One segment's alignment: its heading error and the sigma handed over, in
/// radians, and seconds from the first sample.
struct Outcome {
    error: f64,
    sigma: f64,
    time: f64,
}

/// Feed the segment as it was recorded, each fix once the IMU has caught up
/// with it, until the aligner finishes.
fn align(segment: &comma::Segment) -> Option<Outcome> {
    let config = AlignConfig::new(gsdc_imu_noise(1.0));
    let mut aligner = Aligner::new(config).expect("valid configuration");
    let mut next = 0;
    for sample in &segment.imu {
        aligner.add_imu(sample);
        while let Some(fix) = segment.fixes.get(next).filter(|f| f.time <= sample.time) {
            aligner.add_gnss(fix);
            next += 1;
        }
        if let Some(a) = aligner.alignment() {
            let vehicle = a.pva.attitude.quat() * segment.mounting.rotation.conjugate();
            let tow = a.time.tow();
            let i = segment.heading.partition_point(|(t, _)| *t < tow);
            let (_, reference) = segment.heading.get(i).or(segment.heading.last())?;
            return Some(Outcome {
                error: wrap_pi(vehicle.to_euler().yaw - reference),
                sigma: a.attitude_std.z,
                time: tow - segment.imu.first()?.time.tow(),
            });
        }
    }
    None
}

#[test]
fn segments_align_in_motion_with_honest_sigmas() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../datasets/comma2k19");
    let segments = comma::find_segments(&root).unwrap_or_default();
    if segments.len() < MIN_SEGMENTS {
        eprintln!(
            "skipping: {} comma2k19 segments present, {MIN_SEGMENTS} needed.\n\
             See docs/datasets.md for how to fetch the demo split into datasets/comma2k19/.",
            segments.len()
        );
        return;
    }
    let options = comma::ReadOptions {
        mount: (3.33_f64.to_radians(), 0.68_f64.to_radians()),
        ..Default::default()
    };

    let mut outcomes = Vec::new();
    for dir in &segments {
        let segment = comma::read_segment(dir, &options).expect("a readable segment");
        match align(&segment) {
            Some(o) => {
                println!(
                    "{:<50} {:5.1} s, heading error {:6.2} deg, sigma {:4.2} deg",
                    segment.name,
                    o.time,
                    o.error / DEG_TO_RAD,
                    o.sigma / DEG_TO_RAD
                );
                outcomes.push(o);
            }
            None => println!("{:<50} not aligned", segment.name),
        }
    }

    let n = outcomes.len() as f64;
    let rms =
        |f: fn(&Outcome) -> f64| (outcomes.iter().map(|o| f(o).powi(2)).sum::<f64>() / n).sqrt();
    let heading = rms(|o| o.error) / DEG_TO_RAD;
    let normalized = rms(|o| o.error / o.sigma);
    let beyond = outcomes
        .iter()
        .filter(|o| o.error.abs() > 3.0 * o.sigma)
        .count();
    let time = outcomes.iter().map(|o| o.time).sum::<f64>() / n;
    println!(
        "{} of {} aligned in {time:.1} s on average: heading RMS {heading:.2} deg, \
         normalized RMS {normalized:.2}, {beyond} beyond 3 sigma",
        outcomes.len(),
        segments.len()
    );

    let aligned = n / segments.len() as f64;
    assert!(aligned >= MIN_ALIGNED_FRACTION, "{aligned:.2} aligned");
    assert!(
        heading <= MAX_HEADING_RMS_DEG,
        "heading RMS {heading:.2} deg"
    );
    assert!(
        normalized <= MAX_NORMALIZED_RMS,
        "normalized RMS {normalized:.2}"
    );
    let wild = beyond as f64 / n;
    assert!(
        wild <= MAX_BEYOND_THREE_SIGMA_FRACTION,
        "{beyond} beyond 3 sigma"
    );
}
