//! How the u-blox fix error behaves over time, against comma's reference.
//!
//! ```text
//! cargo run --release -p drifters-cli --example comma_fix_error -- datasets/comma2k19-fit
//! ```
//!
//! Prints, per NED axis, the error's RMS, the spread of its mean from segment
//! to segment, its RMS change between fixes a tenth of a second and a second
//! apart, and its correlation at lags out to 45 s. These are the figures
//! `docs/comma2k19.md` quotes for choosing `--fix-correlation`: an error that
//! holds its mean through a segment and barely changes between fixes is an
//! offset, not noise.
//!
//! The correlation divides by the mean square over every fix, and a short lag
//! only finds pairs in the segments whose fixes come that close together, so
//! it can read above one where those segments' errors run larger.
use std::path::Path;

use drifters_cli::comma::{ReadOptions, find_segments, read_segment};

/// Lags at which the correlation is printed, seconds.
const LAGS: [f64; 10] = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 30.0, 45.0];
/// How far a pair's separation may be from the lag it is counted at.
const SLACK: f64 = 0.03;

/// Sums of products of each axis, and how many pairs went into them.
#[derive(Clone, Copy, Default)]
struct Sums {
    products: [f64; 3],
    pairs: u64,
}

impl Sums {
    fn add(&mut self, a: &[f64; 3], b: &[f64; 3]) {
        for (k, p) in self.products.iter_mut().enumerate() {
            *p += a[k] * b[k];
        }
        self.pairs += 1;
    }

    fn mean(&self) -> [f64; 3] {
        self.products.map(|p| p / self.pairs.max(1) as f64)
    }
}

/// Every pair of fixes `lag` seconds apart, within [`SLACK`].
fn pairs(errors: &[(f64, [f64; 3])], lag: f64, mut each: impl FnMut(&[f64; 3], &[f64; 3])) {
    let mut j = 0;
    for (t, a) in errors {
        while j < errors.len() && errors[j].0 < t + lag - SLACK {
            j += 1;
        }
        if let Some((u, b)) = errors.get(j)
            && (u - t - lag).abs() <= SLACK
        {
            each(a, b);
        }
    }
}

fn main() {
    let dir = std::env::args()
        .nth(1)
        .expect("usage: comma_fix_error <directory of comma2k19 segments>");
    let options = ReadOptions::default();
    let mut variance = Sums::default();
    let mut lagged = [Sums::default(); LAGS.len()];
    let (mut tenth, mut second) = (Sums::default(), Sums::default());
    let mut segment_means: Vec<[f64; 3]> = Vec::new();

    for path in find_segments(Path::new(&dir)).expect("segments") {
        let Ok(segment) = read_segment(&path, &options) else {
            continue;
        };
        // Fix minus reference, north, east, and down.
        let errors: Vec<(f64, [f64; 3])> = segment
            .fixes
            .iter()
            .filter_map(|fix| {
                let t = fix.time.tow();
                let e = fix.position.ned_from(segment.truth.at(t)?);
                Some((t, [e.n, e.e, e.d]))
            })
            .collect();
        if errors.len() < 10 {
            continue;
        }
        let mut mean = [0.0; 3];
        for (_, e) in &errors {
            variance.add(e, e);
            for (m, x) in mean.iter_mut().zip(e) {
                *m += x / errors.len() as f64;
            }
        }
        segment_means.push(mean);
        for (sums, lag) in lagged.iter_mut().zip(LAGS) {
            pairs(&errors, lag, |a, b| sums.add(a, b));
        }
        for (sums, lag) in [(&mut tenth, 0.1), (&mut second, 1.0)] {
            pairs(&errors, lag, |a, b| {
                let change = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                sums.add(&change, &change);
            });
        }
    }

    let rms = |s: &Sums| s.mean().map(f64::sqrt);
    let row = |name: &str, v: [f64; 3]| {
        println!("{name:<34} {:>7.3} {:>7.3} {:>7.3}", v[0], v[1], v[2]);
    };
    println!(
        "{} fixes in {} segments",
        variance.pairs,
        segment_means.len()
    );
    println!(
        "{:<34} {:>7} {:>7} {:>7}",
        "meters", "north", "east", "down"
    );
    row("error RMS", rms(&variance));
    let n = segment_means.len().max(1) as f64;
    let spread: [f64; 3] = core::array::from_fn(|k| {
        let mean = segment_means.iter().map(|m| m[k]).sum::<f64>() / n;
        (segment_means
            .iter()
            .map(|m| (m[k] - mean).powi(2))
            .sum::<f64>()
            / n)
            .sqrt()
    });
    row("spread of the segment means", spread);
    row("RMS change over 0.1 s", rms(&tenth));
    row("RMS change over 1 s", rms(&second));
    println!("\ncorrelation, against the error's own mean square:");
    let zero = variance.mean();
    for (sums, lag) in lagged.iter().zip(LAGS) {
        let c = sums.mean();
        row(
            &format!("{lag:>4} s ({} pairs)", sums.pairs),
            core::array::from_fn(|k| c[k] / zero[k]),
        );
    }
}
