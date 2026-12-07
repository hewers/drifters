//! Fuzz the Rauch–Tung–Striebel smoother with arbitrary forward passes.
//!
//! The forward pass is the `engine` target's: the same decoder drives the ESKF
//! with its recorder on, held to every engine property, and every checkpoint it
//! seals goes to the backward pass. The properties live in
//! `crates/drifters-cli/tests/robustness_smoother/mod.rs`, shared with the
//! deterministic `smoother_robustness` test so that anything found here can be
//! pinned there and run on stable:
//!
//! - nothing has panicked;
//! - the backward pass completes, or stops only at a prior with no Cholesky
//!   factor, which it names;
//! - every smoothed state, correction and covariance is finite, and the last
//!   epoch is the filter's own;
//! - no smoothed variance exceeds the filter's where every later update shrank
//!   the covariance before what its epoch added, which a held update and an
//!   inflation after an update both record.
//!
//! ```text
//! cargo +nightly fuzz run smoother
//! cargo +nightly fuzz run --features f32-covariance smoother
//! cargo +nightly fuzz run --features reduced-state smoother
//! ```

#![no_main]

use libfuzzer_sys::fuzz_target;

// The engine harness supplies the decoder and the forward pass.
#[allow(dead_code)]
#[path = "../../crates/drifters-cli/tests/robustness/mod.rs"]
mod robustness;
#[path = "../../crates/drifters-cli/tests/robustness_smoother/mod.rs"]
mod robustness_smoother;

fuzz_target!(|data: &[u8]| {
    robustness_smoother::exercise(data);
});
