# Changelog

All crates in this workspace share a version and are released together, so this
one file covers all of them. Format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versioning follows
[Semantic Versioning](https://semver.org/spec/v2.0.0.html), with the pre-1.0
convention that a breaking change bumps the **minor**.

`drifters-proto`'s wire format is a separate compatibility surface from the Rust
API. It is versioned by its protobuf package path (`drifters.v1`), and a
breaking wire change becomes `v2` rather than a crate version bump.

## [Unreleased]

### Fixed

- `drifters_core::align`: with velocity fixes, the aligner checked each fix's
  velocity and not its position, and handed over the position of the newest
  fix it took. One fix whose velocity was right and whose position was not,
  arriving just before the heading was good enough, was handed over with that
  fix's sigma. Each velocity fix's position is now checked against the one
  carried from the fix before by the trapezoid of their velocities, with the
  IMU measuring what the trapezoid leaves out, and replaced by it when they
  disagree; three in a row that disagree are believed. No alignment of the
  phone, comma2k19 or KF-GINS recordings, or of the simulations, changes: the
  largest disagreement any of their fixes reaches is 20.3 against a bound
  of 25. `size_of::<Aligner>()` grows by 8 bytes, to 7,600 on Cortex-M. The
  peak stack of `add_gnss` grows from 2,488 bytes to 3,060 on the Cortex-M4
  and from 1,912 to 2,540 on the M7, still under that of `add_imu`, which is
  unchanged on the M4 at 6,612 and grows by 8 bytes on the M7, to 5,948.
- `docs/testing.md`: the mean `add_imu` of the aligner on the Cortex-M7 is
  5.1 µs at the floor used there, not 4.9 µs.
- `drifters_eskf::smoother`: after an update that held states, as a
  zero-velocity update holds attitude by default, the backward pass could
  return smoothed variances above the filter's at the epochs before it, by up
  to 30 % in the seeded robustness inputs. A held update is a full Kalman
  update followed by covariance added to the held states, and the backward
  pass now steps back across the two separately, which bounds the smoothed
  covariance by the filter's at every epoch. An inflation of the covariance
  after a run of rejections, applied after an update in the same epoch, is
  recorded and stepped back across in the same way. No figure measured on a
  recording changes, since no replay holds a state while it smooths. Across
  the seeded robustness inputs the bound now applies at 1,072 of 1,083
  checkpoints, where it applied at 528. On the Cortex-M4 in `f64`, the peak
  stack of a measurement update grows by 8 bytes, a zero-velocity update's
  to 7,456; the peak of each configuration, the time update's, is unchanged,
  and so is every figure on the M7 and with `f32-covariance`.
- `docs/design.md` and `docs/testing.md`: the Cortex-M4 stack of the
  magnetometer and position updates, and the size of the harness firmware,
  had not been measured since they changed. Each is now what the harness
  measures.

### Changed

- **Breaking** in `drifters-eskf`: `smoother::Checkpoint` has two more
  fields, `added`, the covariance its epoch added after its updates, and
  `withheld`, the correction it held back from held states. A checkpoint
  built by hand has to fill them, so the workspace version is 0.3.0; one
  taken from `GinsEngine::take_checkpoint` has them filled. A checkpoint is
  four 21×21 matrices where it was three, and the recorder seven where it was
  five: `GinsEngine` with `smoothing` grows from 22,200 bytes to 29,592 at 21
  states, and from 21,280 to 28,672 with `f32-covariance`. Without
  `smoothing` nothing changes size.
- Numbers are written the American way throughout the documentation and
  comments: digits grouped by commas from four up, `3,413` and `22,200`, where
  they were grouped by spaces, and a multiplier set against its number, `683k`.
  An instruction count is given to three significant figures with its
  multiplier, `1.60M` or `350k`, in the tables `cargo xtask measure` writes
  and by hand. `cargo xtask spelling` checks numbers too: a space between
  groups of digits, a number of five or more digits with no commas in prose,
  or a space before a multiplier fails it. Rust literals keep their
  underscores, `22_200`.

## [0.2.0] - 2026-12-06

### Added

- `apply_position` on both engines and both rewind layers (`Aid::Position`),
  and on `Estimator`, for a position from an aid other than GNSS: a map or
  terrain match, a lidar or camera localization, a UWB solution. A
  `PositionFix` carries a full NED covariance, so a match along a road can be
  tight across it and loose along it, its own body-frame lever arm, and its own
  gate, on by default at the 99.9th percentile. A fix the gate turns away does
  not count toward inflating the covariance, since a matcher stuck on the wrong
  road keeps disagreeing for the same reason. `Estimator::apply_position`
  defaults to the new `FilterError::Unsupported`, so other implementations
  keep compiling. Its peak stack on the Cortex-M4 is 7,504 bytes in the ESKF
  and 14,296 in the equivariant filter, under each engine's peak.
- `drifters_gnss::rinex::parse_base`, which reads an observation file from any
  `BufRead`. `read_base` opens a file and calls it.
- Fuzz targets for the file readers (`parsers`), the initial aligner (`align`)
  and the smoother (`smoother`), each with a stable test that shares its
  harness and holds its regressions. Every fuzz target now runs in CI with
  debug assertions, so that integer overflow is a crash. See
  [docs/testing.md](docs/testing.md#layer-19--arbitrary-input-beyond-the-engines).
- `cargo xtask spelling`, run in CI: every word in the repository, prose and
  identifiers alike, must be in aspell's American dictionary (`en_US`, from
  SCOWL) or in `spelling.txt`, the names and domain terms it does not know,
  such as `NEES` and `Kalman`. So a British or Canadian spelling fails as a
  typo does. `spelling.txt` may hold no word the American dictionary already
  has, nor one that only the British, Canadian or Australian dictionary has.
- `gnss_correlation` on `GinsOptions` and `EqfOptions`: a GNSS position error
  correlated over time, applied by Bryson and Henrikson's measurement
  differencing, which adds no state. Each fix is applied as its difference
  with the last one, so ten fixes a second that share one error no longer
  make the filter confident to a decimeter while it is a meter off. Off by
  default. On comma2k19 it brings the horizontal NEES from 214 to 3.9 and the
  vertical from 44 to 1.2, and costs accuracy on one of the two sets; see
  [docs/comma2k19.md](docs/comma2k19.md#a-fix-error-correlated-over-time).
  `drifters_core::correlated` holds the model, `FixCorrelation`, with its own
  correlation time for the vertical, and the carried fix, `Differencing`.
  `Eskf::predict_carrying`, `EqFilter::propagate_carrying` and
  `EqFilter::update_gated_carrying` carry that fix across the filters' own
  steps. In the equivariant filter a differenced position fix skips GCU, whose
  discount would lose the fix's information for good. The engine fuzz target
  and `engine_robustness` run both engines with it set, and the bare-metal
  harness measures it. On a Cortex-M4 a differenced fix goes no deeper than an
  independent one. The peak stacks are now 13,240 bytes for the ESKF, 8 more
  than before, and 15,800 and 14,912 for the equivariant filter, dense and
  factored, 184 and 296 more, whether it is set or not.
- `FixCorrelation` in the protobuf schema, and `gnss_correlation` in both
  engines' options messages, with validated conversions.
- `gnss-offset`, a feature of both engines, and `gnss_offset` on
  `GinsOptions` and `EqfOptions`: the GNSS position error as three more
  states, a slowly varying first-order Gauss-Markov offset, with each fix's
  sigma its white part alone. `drifters_core::correlated::GnssOffset` holds the
  model, with its own size and correlation time for the vertical. Additive:
  unset, the states are inert. Both engines and both rewind layers gain
  `gnss_offset()`, the estimate and its sigma, and position fixes in the
  equivariant filter skip GCU while it is set. Each engine's `ConfigError`
  gains `InvalidGnssOffset`, `GnssOffsetNotBuilt` and
  `GnssOffsetWithCorrelation`. On comma2k19 it brings the horizontal NEES from
  214 to 3.4 and the vertical from 44 to 1.04, and costs 0.9 % of horizontal
  RMS where differencing cost 7.5 %, and an outage ends no further off than
  with independent fixes; see
  [docs/comma2k19.md](docs/comma2k19.md#the-offset-as-a-state). With it, the
  ESKF has 24 states, or 18 under `reduced-state`, `GinsEngine` is 4,672 bytes
  and `EqfEngine` 6,544, and the peak stacks on a Cortex-M4 are 16,088 bytes
  for the ESKF and 19,424 and 17,800 for the equivariant filter, dense and
  factored. The bare-metal harness, the panic audit, `engine_robustness` and
  the engine fuzz target run both engines with it set.
- `GnssOffset` in the protobuf schema, `gnss_offset` in both engines' options
  messages, with validated conversions, and `drifters-proto`'s `gnss-offset`
  feature, which passes through to each engine whose feature is on.
- `drifters comma --gnss-offset <horizontal,vertical,horizontal-time,vertical-time>`,
  with the CLI's `gnss-offset` feature.
- `drifters comma --fix-correlation <horizontal[,vertical[,white]]>`, and the
  horizontal and vertical NEES in its report. The `comma_fix_error` example
  prints how the fix error behaves over time on a directory of segments.
- `drifters_core::align` aligns a vehicle already moving. With the new
  `AlignConfig::in_motion`, on by default, a second fit runs from the first
  sample until a rest of `min_rest` is found. It compares the specific force
  integrated in the body frame of the first sample with the change in GNSS
  velocity, after Wu and Pan, and estimates the gyro and accelerometer biases
  with the attitude. It needs fixes that carry velocity, and the vehicle to
  accelerate, brake or turn. It models what a gyro bias does to the body frame
  to first order, so it finishes only while the bias, at its prior or as found,
  turns the frame by 0.15 rad or less over the fit; a consumer part's raw gyro,
  half a degree a second off or more, waits for a rest instead. In simulation,
  all 200 runs align for each of three sensor grades, with a heading RMS of
  2.00° to 2.73° in 5.7 s to 21.3 s on average, and an error ÷ sigma RMS of
  0.90 to 0.96. See
  [docs/testing.md](docs/testing.md#against-a-simulated-vehicle).
- `comma2k19_alignment`, a test of the start in motion on comma2k19. 62 of the
  64 one-minute segments align, in 24.3 s on average, with a heading RMS of
  3.73°. Their sigmas are a quarter too small, an error ÷ sigma RMS of 1.27,
  all of it from the August drives, and the test holds that ratio under 1.6.
  On the raw gyro, 4 °/s off, the aligner told the part's typical offset
  aligns only the four segments that begin with a rest; without the bound on
  the bias turn it put 38 headings 88° out under 5° sigmas. See
  [docs/testing.md](docs/testing.md#against-comma2k19).
- `drifters_core::datasheet::ImuDatasheet`, an IMU's datasheet in the units
  datasheets print, with presets for the LSM6DS3, BMI088, ICM-42688-P and
  ADIS16470, each from a named datasheet revision. `imu_noise` turns it into
  `ImuNoise` with allowances for a vehicle, twice the white noise and the drift
  of a 10 K temperature swing, and `align_config` gives the aligner the turn-on
  offsets as its bias priors. In simulation all four align from a rest with
  honest sigmas.
- `examples/icm42688-imu`: an ICM-42688-P read through `icm426xx`, an
  embedded-hal 1.0 driver from crates.io, into the aligner and the ESKF. It
  maps the chip's axes to the body's, counts the sensor's own clock across its
  wrap, and describes the part with `ImuDatasheet::ICM_42688_P`. CI builds it
  for the Cortex-M4F and tests the pipeline on the host.
- Each crate README opens with an example that runs as a doctest, and the
  repository README's quick start, now at the top, is the ESKF crate's, kept
  the same by a test.
- The bare-metal harness aligns a fourth time, on a vehicle already moving.

### Fixed

The first six were found by the new fuzzing.

- `drifters_gnss::rinex::read_base` no longer panics, in a debug build, on an
  epoch line whose date fields are out of range, such as a year of `inf`. It
  skips the line, as it does other corrupt lines.
- `drifters_core::align`: one GNSS fix whose velocity was finite and absurd,
  among the first few of the motion, could finish the alignment with a tiny
  heading sigma and hand over that velocity. A fix whose speed or displacement
  differs from the inertial one by more than 25σ is now dropped. Every result
  in the alignment tests, simulated and on phone data, is unchanged.
- `drifters_core::align`: a fix claiming an enormous sigma could give an
  alignment whose sigma neither engine would start from. Every sigma in an
  `Alignment` is now within `MAX_VARIANCE`.
- `drifters_core::align`: a configuration that is valid but absurd, such as a
  lever arm of 1e308 m, could give an alignment at an impossible position. The
  aligner now finishes only with a state an engine can start from, and
  otherwise starts again. A NaN sigma no longer becomes the floor sigma.
- `drifters-eskf`: when a time update would have passed `MAX_VARIANCE`, the
  engine kept the covariance but still advanced the error state and the
  transition it records for smoothing, and the smoother's backward pass could
  then return a negative variance. All three now stay as they were.
- `drifters_eskf::smoother::smooth`: a forward pass that had all but diverged
  could record a prior with a Cholesky factor that was still singular to
  working precision, and the backward pass returned a negative variance. A
  variance below zero by more than rounding now stops the pass with
  `SmootherError::Singular`, naming that prior. No pass over the GSDC traces or
  the NEES simulations is refused, even with no allowance for rounding at all.
- `drifters comma` started the filter at the start fix's position, while the
  engine's clock starts at the first IMU sample after it. On segments that log
  the IMU at 10 Hz that put the start up to three meters behind at highway
  speed. The start fix is now carried forward at its own velocity.
- Smoother and NEES figures in `docs/testing.md`, `docs/gsdc.md` and
  `drifters_eskf::smoother` that had gone stale are re-measured.
- `drifters gsdc` and `drifters tune`: the Doppler velocity solved from a
  phone's pseudorange rates carried a sigma two to three times too small, taken
  from the residuals' scatter alone, without the satellite geometry. It is now
  the solution's formal covariance, `σ₀² (AᵀWA)⁻¹`, scaled by the residuals'
  variance of unit weight. Against survey truth on the four GSDC traces, the
  median three-axis `(error/σ)²` goes from 11–25 to 2.7–4.6, where an honest
  sigma gives 2.37, and the ESKF no longer spends Doppler runs refusing fixes
  and inflating its covariance. Every GSDC figure in the README,
  `docs/gsdc.md`, `docs/gsdc-observables.md`, `docs/eqf.md` and
  `docs/testing.md`, and both GSDC figures, is re-measured. On trace A the
  consistent tunings move from ×95 and ×36 to ×17 and ×9, the raw-range refit
  from ×600 and ×60 to ×400 and ×100, and the published configuration's score
  from 3.24 m to 3.18 m.
- `drifters_core::align`: an accelerometer whose turn-on offset put the
  specific force more than 1 m/s² from gravity could never rest, and so never
  level. An LSM6DS3 105 mg off, 2.6 times its typical offset, waited forever.
  The rest test now allows four of the accelerometer-bias priors, where that is
  more than 1 m/s².

### Changed

- **Breaking:** everything is now in American English, documentation,
  comments, messages and names alike, and four public names change with it:

  <!-- spellchecker:off -->

  | crate | was | is now |
  |---|---|---|
  | `drifters-eskf` | `Eskf::normalised_innovation_squared` | `normalized_innovation_squared` |
  | `drifters-gnss` | `robust::centre_scale` | `robust::center_scale` |
  | `drifters-gnss` | `wls::Observation::modelled` | `modeled` |
  | `drifters-gnss` | `differential::SatelliteState::modelled` | `modeled` |

  Nothing else in any public API changes, which `cargo semver-checks` confirms,
  and no serialized form changes: neither struct is serialized, and the
  protobuf schemas change only in comments. The command-line tool's messages
  and figures say meters, and `cargo xtask licences` is now
  `cargo xtask licenses`.

  <!-- spellchecker:on -->
- **Breaking** in `drifters-proto`: the generated `GinsOptions` and
  `EqfOptions` messages each gain the `gnss_correlation` and `gnss_offset`
  fields, which breaks a struct literal of either. Building them from
  `Default` and the setters is unaffected, and so is the wire format: the
  fields are optional, and a message without them decodes as before, with
  fixes independent and no offset. The engines' own options structs are
  `#[non_exhaustive]`, so their new fields break nothing.
- **Breaking** in `drifters-proto`: `eqf_state_std` returns the slice,
  `Option<&[F]>`, as `eskf_state_std` does, since a build with `gnss-offset`
  writes 24 elements rather than 21. The repeated fields are sized for the
  largest build, so `EskfSolution.state_std` and `EqfSolution.state_std` hold
  24 elements and `EskfCovariance.row_major` 576, and the generated types
  change with them; the wire format does not.
- `tests/alignment.rs` runs the ESKF on the phone traces at ×300 the datasheet
  noise, the hand-picked tuning of `docs/gsdc.md`, where it ran the datasheet's
  own figures; the aligner keeps them. The aligned start is now never worse
  than the coarse one, and nine starts within 3 mm of each other agree to the
  centimeter on every trace.
- `drifters_eskf::smoother`: the documentation no longer says the smoothed
  covariance is never larger than the filter's. That holds at an epoch only
  when every later update was a full Kalman update, and a zero-velocity update
  holds attitude by default, which can break it by about 30 %.
- Each record a rewind layer keeps grows from 120 bytes to 128, to hold a
  position fix, and each engine's options by 40 bytes, for `gnss_offset`,
  whether the feature is on or not. `GinsEngine` is 3,952 bytes, from 3,912,
  and `EqfEngine` 5,336, from 5,296. `RewindEngine<120, 32>` is 23,712 bytes,
  from 23,336, and `EqfRewindEngine<120, 32>` 27,864, from 27,488.
- A vehicle that moves before `min_rest` of rest now aligns from that motion
  when its fixes carry velocity, where it used to wait in `Leveling` for a rest.
  Set `AlignConfig::in_motion` to `false` to keep waiting. Of the GSDC phone
  runs, only `gsdc2023-c` with Doppler changes: it aligns from its motion, with
  no rest.
- `size_of::<Aligner>()` grows from 4,744 bytes to 7,592 on Cortex-M, 7,608 on a
  64-bit host. Its peak stack is 6,612 bytes on the Cortex-M4 and 5,940 on the
  M7, against 5,356 and 4,256, under the 8 KiB CI holds it to. The fit that
  starts in motion costs time, which it spreads over the IMU samples a Newton
  step at a time, so that no call carries a whole solve. On the M4 the mean
  `add_imu` goes from 28.9k instructions to 65.2k, the worst `add_imu` from
  383k to 626k, 3.7 ms at 168 MHz, and the worst `add_gnss` from 59.0k to
  248k, 1.5 ms.

## [0.1.1] - 2026-12-05

No crate's code or API has changed since 0.1.0.

### Added

- A [security policy](SECURITY.md): report a vulnerability privately, through
  GitHub, and see what counts as one. A panic, a hang, or a non-finite output on
  any input does.

### Changed

- Each crate's README shows its crates.io version and its docs.rs build status.
- Each crate's description on crates.io says what it holds or estimates, in
  the same terms for both filters.
- Releases are published from CI, through crates.io trusted publishing, once CI
  has passed on the tagged commit; no publish token is stored anywhere. This is
  the first release made that way, and [docs/releasing.md](docs/releasing.md)
  has the procedure.

## [0.1.0] - 2026-12-05

The first release. Everything below is new.

### Added

- **`drifters-core`**: `no_std`, allocation-free foundations shared by both
  estimators. It provides fixed-size matrices with Cholesky, Hamilton quaternions
  with the exponential and logarithm maps, the WGS-84 ellipsoid and gravity model,
  `Lla`, `Ecef`, and `Ned` frames, local Cartesian frames, and `GpsTime` as an
  integer nanosecond count. Its modules:
  - `estimator`: the `Estimator` trait both engines implement, the rule for
    where a GNSS epoch falls in an IMU interval, and the shared gates and errors.
    The trait is open to other engines, and a method added to it after 0.1.0
    comes with a default implementation.
  - `rewind`: `Rewind<E>`, which applies a GNSS fix that arrives after its epoch
    by restoring a snapshot and replaying, bit-identically to on-time delivery,
    for any `Rewindable` engine.
  - `align`: initial alignment from a rest, covering leveling, the biases, and
    heading by gyrocompass or from motion against GNSS, with a sigma for each
    output.
  - `magnetometer` and `mounting`: hard- and soft-iron calibration, and the
    IMU-to-vehicle mounting estimated from a GNSS-aided drive.
- **`drifters-eskf`**: the error-state Kalman filter, after
  [KF-GINS](https://github.com/i2Nav-WHU/KF-GINS). It has 21 states (15 with
  `reduced-state`) over a local-level (NED) strapdown mechanization with
  two-sample coning and sculling. The covariance is held as `U D Uᵀ`, in `f32`
  with `f32-covariance`. GNSS enters as position and velocity fixes with a lever
  arm, or as single-differenced pseudoranges. The other aids are zero velocity,
  zero angular rate, non-holonomic constraints, wheel speed, barometric height,
  heading, and a three-axis magnetometer, with chi-squared gates and covariance
  inflation after repeated rejection. `GinsEngine` is sans-IO, `RewindEngine`
  applies late fixes, and `smoother` is a Rauch–Tung–Striebel backward pass into
  a caller's slice, with the engine's recorder behind `smoothing`.
- **`drifters-eqf`**: an equivariant filter after Fornasier et al. (ICRA 2024).
  It uses an `SE₂(3)`-based symmetry with a self-calibrating GNSS lever arm and
  magnetometer, a fixed linearization origin, and generalized-covariance-union
  innovation inflation. The covariance is dense `f64` or factored `Ud<f32>`. The
  Earth's rate is either compensated in the input or carried inside the group,
  with an optional horizontal gravity gradient. `EqfEngine` and `EqfRewindEngine`
  are the counterparts of the ESKF's engines.
- **`drifters-proto`**: `no_std`, allocation-free protobuf messages in the
  `drifters.v1` package, for sensor input, both estimators' options, and their
  solutions, with validated conversions. The two estimators are treated alike:
  each one's conversions are a feature named for it, `eskf` or `eqf`, and
  decoding either's solution needs neither engine. The `.proto` schemas ship in
  the crate under `proto/`.
- **`drifters-gnss`**: the host-side half, which uses `std` and allocates. It
  covers robust pseudorange positioning, time-differenced carrier phase with
  cycle-slip detection, RINEX 2.11 ingest, reference-station corrections, and a
  banded trajectory fit.
- **`drifters-interop`**: opt-in adapters to `nav-types` (MIT) and `gnss-rtk`
  (AGPL-3.0). With no feature on, the crate is empty and depends on nothing.

Features: `defmt` puts `defmt::Format` on every public type that implements
`Debug`, in `drifters-core`, `-eskf`, `-eqf`, and `-proto`. `serde` derives
`Serialize` and `Deserialize` for configuration loaded on a host, in
`drifters-core`, `-eskf`, and `-eqf`. `std` marks a build that links the
standard library and adds no API. `reduced-state` and `f32-covariance` change
what the ESKF computes, so they are not additive.

### Notes on this release

- **No `unsafe`.** Every crate is `#![forbid(unsafe_code)]`.
- **Ready for any async runtime.** The engines never block or await. Every
  engine is `Send + Sync + Copy + 'static`, and every rewind layer
  `Send + Sync + Clone + 'static`, asserted when each crate compiles, so any
  executor's task can own one. `examples/rtic-imu` and `examples/embassy-imu` run
  the same firmware under RTIC and Embassy on QEMU.
- **No heap on the target.** `drifters-core`, `-eskf`, `-eqf`, and `-proto`
  are `no_std` and require no allocator, and CI fails if one of them names
  `extern crate alloc`. Everything that needs a heap is in `drifters-gnss` and
  the tooling.
- **Few dependencies.** The target crates depend on `libm` alone, plus `defmt`
  and `serde` when asked. `drifters-proto` adds `micropb` and `heapless`.
- **Rust:** edition 2024, and a minimum of 1.85, or 1.88 for `drifters-proto`.
- **Measured, not asserted.** The accuracy, footprint, and consistency figures
  in the documentation come from tests in this repository, and the results that
  did not work are recorded alongside the ones that did. The README's measured
  tables are generated from them by `cargo xtask measure`. See
  [`docs/testing.md`](docs/testing.md).
- **Not yet run on silicon or a physical IMU.** Every result is a dataset
  replay, a simulation, or a QEMU emulation.
- **License:** Zero-Clause BSD (`0BSD`). The error-state filter's design is
  credited to KF-GINS in the README's acknowledgments.
- **The API can change.** This is `0.x`. The local-frame work parked in
  [`docs/adr/0009`](docs/adr/0009-local-first-architecture.md) would touch the
  core types, and pre-1.0 that would land as a minor bump.

[Unreleased]: https://github.com/hewers/drifters/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/hewers/drifters/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/hewers/drifters/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/hewers/drifters/releases/tag/v0.1.0
