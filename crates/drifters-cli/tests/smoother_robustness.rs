//! The `smoother` fuzz target's properties, on stable.
//!
//! `fuzz/fuzz_targets/smoother.rs` searches for a forward pass that breaks the
//! RTS backward pass. This replays seeded inputs through the same harness, so
//! that every `cargo test` covers the same ground without nightly; it is where
//! an input the fuzzer finds gets pinned.

// The engine harness supplies the decoder and the forward pass; its own entry
// points belong to `engine_robustness`.
#[allow(dead_code)]
mod robustness;
mod robustness_smoother;

use robustness_smoother::{coverage, exercise};

/// Inputs per run. Each is a debug-build ESKF forward pass with the recorder
/// on, a 21×21 product per sample, so the fuzzer is the tool for volume.
const SEEDS: u64 = 24;

/// Bytes per input, enough for roughly a hundred calls.
const INPUT_BYTES: usize = 2_000;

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

#[test]
fn seeded_forward_passes_smooth() {
    for seed in 0..SEEDS {
        exercise(&seeded_bytes(seed, INPUT_BYTES));
    }
}

/// The seeded inputs reach the backward pass with something to smooth, and
/// the bound on the smoothed covariance applies at nearly every epoch, those
/// before a held update included, or the test above would be checking much
/// less than it says. It misses an epoch only before an update that rounding
/// seems to have grown: in these inputs, at 21 states in `f64`, one update in
/// a forward pass whose prior variances span 36 orders of magnitude, and in
/// the other configurations none.
#[test]
fn seeded_forward_passes_reach_the_bound() {
    let (sealed, bounded) = (0..SEEDS)
        .map(|seed| coverage(&seeded_bytes(seed, INPUT_BYTES)))
        .fold((0, 0), |(s, b), (s1, b1)| (s + s1, b + b1));
    println!("{sealed} checkpoints, the bound applying at {bounded}");
    assert!(
        sealed >= 4 * SEEDS as usize,
        "only {sealed} checkpoints in {SEEDS} inputs"
    );
    assert!(
        bounded * 10 >= sealed * 9,
        "the bound applies at only {bounded} of {sealed}"
    );
}

#[test]
fn degenerate_inputs_are_inputs_too() {
    exercise(&[]);
    exercise(&[0]);
    exercise(&[0xff; 512]);
    exercise(&[0x00; 512]);
}

/// Found by the `smoother` fuzz target: one accelerometer sample claiming a
/// velocity change of 2.8e18 m/s, then two zero-rate updates. Propagating the
/// covariance across the next interval would have passed the filters' largest
/// variance, so the ESKF left it where it was, but it still multiplied that
/// interval's transition into what it recorded. The backward pass, given a
/// transition its prior had not been propagated through, returned a velocity
/// variance of −23 m²/s².
#[test]
fn a_declined_time_update_records_no_transition() {
    exercise(&[
        62, 36, 203, 35, 106, 3, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0, 255,
        255, 252, 252, 0, 193, 193, 197, 195, 195, 195, 195, 195, 195, 195, 11, 0, 0, 0, 11, 58,
        11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 58, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11,
        11, 11, 11, 11, 81, 81, 81, 81, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 195, 195, 195, 195,
        195, 195, 195, 195, 195, 195, 195, 195, 195, 0, 0, 0,
    ]);
}

/// Found by the `smoother` target: a measurement of the caller's own with an
/// innovation of 5.6e14 drove a velocity variance to 1.6e28 while the
/// scale-factor variances stayed near 1e-6. The smoothed position variance then
/// came out 4e-5 above the filter's, which is rounding in a solve against a
/// prior spanning 34 orders of magnitude, not a fault in the recursion, and the
/// harness's slack now grows with that spread.
#[test]
fn rounding_in_an_ill_conditioned_pass_is_not_a_failure() {
    exercise(&[
        255, 112, 195, 255, 250, 110, 254, 0, 0, 0, 0, 195, 4, 0, 0, 0, 195, 4, 0, 0, 0, 0, 0, 0,
        42, 0, 192, 9, 0, 147, 17, 254, 254, 195, 255, 250, 110, 254, 0, 0, 0, 0, 195, 4, 0, 0, 0,
        195, 4, 0, 0, 0, 0, 0, 0, 42, 0, 192, 9, 0, 147, 233, 188, 188, 188, 188, 188, 188, 188,
        188, 63, 193, 0, 0, 0, 195, 4, 193, 193, 17, 193, 193, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 193, 193, 193, 193, 254, 254, 193, 193, 193, 193, 193, 193, 193, 193, 193, 201,
        193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 193, 209,
        193, 193, 193,
    ]);
}

/// Found by the `smoother` target: the same kind of measurement put the
/// velocity near 1e14 m/s, and two samples later the prior's velocity variance
/// was 7.6e26, consistent with the transition but singular to working
/// precision, and the filter reported divergence on the next sample. The
/// backward pass solved against it anyway and gave a velocity variance of
/// −0.26 at the first epoch. It now names that prior as singular instead.
#[test]
fn a_prior_singular_to_working_precision_stops_the_pass() {
    exercise(&[
        255, 112, 195, 255, 250, 110, 254, 0, 0, 0, 0, 195, 4, 0, 0, 0, 195, 4, 0, 0, 0, 0, 0, 0,
        58, 0, 192, 9, 0, 147, 17, 254, 254, 195, 255, 250, 110, 254, 0, 107, 0, 0, 195, 4, 0, 0,
        62, 227, 66, 134, 0, 0, 0, 0, 0, 0, 48, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 193, 193,
        193, 193, 193, 254, 254, 193, 193, 193, 193, 193, 193, 193, 193, 193, 0, 0, 0, 74, 74, 131,
        143, 145, 63, 64, 233, 33, 252, 10, 74, 74, 74, 96, 74, 74, 193,
    ]);
}

/// Found by the `smoother` target, and shrunk by `cargo fuzz tmin`: a sample
/// whose specific force tied velocity to attitude left a prior whose variances,
/// scaled to one, had an eigenvalue near 1e-10, and the update after it seemed
/// to grow by about that much. The harness counted that as shrinking, within
/// an absolute slack of 1e-9, and held the epoch before it to the bound, which
/// the smoothed velocity variance exceeded. The slack is now relative to the
/// prior in every direction, which is what the bound needs.
#[test]
fn an_update_unresolved_from_its_prior_is_not_counted_as_shrinking() {
    exercise(&[
        255, 254, 145, 191, 255, 112, 255, 175, 0, 0, 4, 50, 228, 0, 0, 255, 0, 0, 0, 255, 255,
        209, 211, 211, 211, 211, 0, 0, 0, 93, 19, 0, 0, 0, 2, 0, 30, 30, 30, 30, 30, 16, 0, 0, 0,
        0, 0, 0, 0, 175, 0, 0, 0, 0, 0, 0, 175, 167, 161, 62, 88, 186, 228, 228, 40, 186, 186, 186,
        186, 186, 228, 228, 232, 252, 33, 36, 4, 0, 0, 0, 0, 255, 0, 0, 0, 255, 255, 209, 211, 211,
        211, 211, 0, 192, 192, 192, 192, 192, 192, 0, 0, 0, 0, 0, 252, 33, 233, 63, 0, 74, 74, 2,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ]);
}
