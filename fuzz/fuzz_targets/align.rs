//! Fuzz the initial aligner with arbitrary drives, sensors, and glitches.
//!
//! The decoder and the properties live in
//! `crates/drifters-cli/tests/robustness_align/mod.rs`, shared with the
//! deterministic `aligner_robustness` test so that anything found here can be
//! pinned there and run on stable. After every call:
//!
//! - nothing has panicked;
//! - the phase returned is the phase reported, and the status is finite;
//! - an input the aligner documents as ignored changed nothing;
//! - once aligned, it stays aligned with the same result until reset;
//! - the result is finite, every sigma can serve as one, and both engines
//!   accept it as their starting state.
//!
//! ```text
//! cargo +nightly fuzz run align
//! ```

#![no_main]

use libfuzzer_sys::fuzz_target;

#[path = "../../crates/drifters-cli/tests/robustness_align/mod.rs"]
mod robustness_align;

fuzz_target!(|data: &[u8]| {
    robustness_align::exercise(data);
});
