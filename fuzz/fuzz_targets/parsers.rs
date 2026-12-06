//! Fuzz every file reader: KF-GINS, Google Smartphone Decimeter Challenge,
//! comma2k19 and its `.npy` arrays, and RINEX observations.
//!
//! The decoder and the property live in
//! `crates/drifters-cli/tests/robustness_parsers/mod.rs`, shared with the
//! deterministic `parser_robustness` test so that anything found here can be
//! pinned there and run on stable. The property: every reader returns a value
//! or an error, and nothing panics.
//!
//! ```text
//! cargo +nightly fuzz run parsers
//! ```

#![no_main]

use libfuzzer_sys::fuzz_target;

#[path = "../../crates/drifters-cli/tests/robustness_parsers/mod.rs"]
mod robustness_parsers;

fuzz_target!(|data: &[u8]| {
    robustness_parsers::exercise(data);
});
