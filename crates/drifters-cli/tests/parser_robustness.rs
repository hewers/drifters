//! The `parsers` fuzz target's property, on stable.
//!
//! `fuzz/fuzz_targets/parsers.rs` searches for an input that makes a file
//! reader panic. This replays seeded inputs through every reader, as raw bytes
//! and as generated files with edits, so that every `cargo test` covers the
//! same ground without nightly; it is where an input the fuzzer finds gets
//! pinned. It also checks that each generated file parses before it is
//! edited, without which the fuzzer would be exploring error paths alone.

mod robustness_parsers;

use robustness_parsers::{GENERATED, READERS, exercise, read_unedited};

/// Inputs per reader and mode.
const SEEDS: u64 = 48;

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
fn every_generated_file_parses_before_it_is_edited() {
    for reader in 0..READERS {
        for seed in 0..SEEDS {
            let shape = seeded_bytes(seed * 101 + u64::from(reader), 4096);
            if let Err(reason) = read_unedited(reader, &shape) {
                panic!("reader {reader}, seed {seed}: generated file refused: {reason}");
            }
        }
    }
}

#[test]
fn seeded_inputs_never_panic_a_reader() {
    for reader in 0..READERS {
        for seed in 0..SEEDS {
            for mode in [0, GENERATED] {
                let mut input = vec![reader, mode];
                input.extend(seeded_bytes(seed * 997 + u64::from(reader), 1500));
                exercise(&input);
            }
        }
    }
}

#[test]
fn degenerate_inputs_are_inputs_too() {
    for reader in 0..READERS {
        for mode in [0, GENERATED] {
            exercise(&[reader, mode]);
            exercise(&[reader, mode, 0xff]);
            exercise(&[[reader, mode].as_slice(), &[0xff; 512]].concat());
            exercise(&[[reader, mode].as_slice(), &[0x00; 512]].concat());
        }
    }
    exercise(&[]);
}

/// Found while writing the harness: a comma2k19 segment whose
/// `frame_positions` had fewer rows than `frame_times` panicked on the first
/// missing row instead of being refused.
#[test]
fn a_comma_segment_with_a_short_trajectory_is_refused() {
    // Reader 8, generated: options (3 bytes), segment shape (5 bytes), then
    // one edit truncating array 2, `frame_positions`, to no rows.
    exercise(&[8, GENERATED, 0, 0, 0, 10, 10, 3, 0, 0, 2, 0, 0]);
}
