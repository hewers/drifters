//! Error-state Kalman filter for aided inertial navigation.
//!
//! Estimates extended pose — position, velocity, and attitude — plus IMU biases
//! and scale factors, from an inertial core with GNSS, barometric, magnetic and
//! odometric aiding.
//!
//! Only the IMU drives the propagation. Every other sensor enters through
//! [`measurement`], as a correction to it; that asymmetry is what the word
//! *inertial* refers to, rather than the sensor list.
//!
//! The architecture follows [KF-GINS](https://github.com/i2Nav-WHU/KF-GINS): a
//! loosely-coupled 21-state error-state EKF over a local-level (NED)
//! mechanization, with feedback correction of the navigation state after every
//! measurement. What differs is that this is `no_std`, allocation-free and
//! sans-IO — the engine is a state machine you push samples into.
//!
//! # Async runtimes
//!
//! The engines are sans-IO and never await, so they run under any async runtime
//! without depending on one. Every engine is `Send + Sync + Copy + 'static`, and
//! every rewind layer `Send + Sync + Clone + 'static`, which this crate asserts
//! when it compiles, so any executor's task can own one. A step runs to
//! completion, so under a cooperative executor give the filter an executor of
//! its own. The repository README's
//! [Using drifters with async runtimes](https://github.com/hewers/drifters#using-drifters-with-async-runtimes)
//! has the pattern, and `examples/embassy-imu` and `examples/rtic-imu` run it.
//!
//! # Usage
//!
//! ```
//! use drifters_core::prelude::*;
//! use drifters_eskf::{GinsEngine, GinsOptions};
//!
//! let options = GinsOptions::default().with_initial_state(
//!     Lla::from_degrees(30.5282, 114.3569, 25.0),
//!     Ned::ZERO,
//!     drifters_core::math::Euler::default(),
//! );
//! let mut engine = GinsEngine::new(options).expect("valid configuration");
//!
//! // Push IMU increments as they arrive, and GNSS fixes whenever available.
//! let imu = ImuSample {
//!     time: GpsTime::from_tow(1.0),
//!     dt: 0.01,
//!     dtheta: Vec3::ZERO,
//!     dvel: Vec3::new(0.0, 0.0, -0.0981),
//! };
//! engine.add_imu(imu).unwrap();
//!
//! let solution = engine.nav_state();
//! let _ = solution.position();
//! ```
//!
//! # Crate layout
//!
//! - [`mechanization`] — the strapdown INS integration.
//! - [`measurement`] — auxiliary sensor models (ZUPT, NHC, odometer, …).
//! - [`eskf`] — transition matrix, predict, and the factored update.
//! - [`engine`] — the orchestration, including GNSS epoch alignment.
//! - [`rewind`] — applying a GNSS fix that arrived after its epoch.
//! - [`state`] — the error-state index map.
//! - [`config`] — configuration and its validation.
//!
//! # Features
//!
//! - `reduced-state` and `f32-covariance` change what the filter computes and
//!   are not additive; see the manifest.
//! - `smoothing` records what [`smoother`] needs from the forward pass.
//! - `defmt`: `defmt::Format` on every public type that implements `Debug`.
//! - `serde`: `Serialize` and `Deserialize` on [`GinsOptions`] and
//!   [`StationarityConfig`], for configuration read on a host.
//! - `std`: links `std` and adds no API; see `docs/adr/0004-linear-algebra.md`.

// On docs.rs, mark each feature-gated item with the feature it needs.
#![cfg_attr(docsrs, feature(doc_cfg))]
#![cfg_attr(drifters_nightly_simd, feature(portable_simd))]
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

#[cfg(feature = "std")]
extern crate std;

// The README's example runs as a doctest, so what crates.io shows compiles.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;

pub mod anchor;
pub mod config;
pub mod engine;
pub mod eskf;
pub mod measurement;
pub mod mechanization;
pub mod range;
pub mod rewind;
pub mod smoother;
pub mod state;
pub mod ud;

pub use config::{ConfigError, GinsOptions};
pub use drifters_core::estimator::Estimator;
pub use engine::{GinsEngine, GnssQueued};
pub use eskf::{Eskf, FilterError};
pub use measurement::{
    Measurement, StationarityConfig, StationarityDetector, WheelScaleConfig, WheelSpeedScale,
};
pub use mechanization::mechanize;
pub use rewind::{FixOutcome, RewindEngine};

// Every engine, and its rewind layer, can move between tasks and threads and be
// shared by reference: any executor's task can own one, and a task on another
// executor can be handed one. The engine is also `Copy`; the rewind layer is
// `Clone` and deliberately not `Copy`, at three engines and two rings. Checked
// here, when the crate compiles, so that a change that would break it fails to
// build. The EqF's engines are checked the same way in `drifters-eqf`.
const _: () = {
    const fn task_ready<T: Send + Sync + Copy + 'static>() {}
    const fn task_ready_clone<T: Send + Sync + Clone + 'static>() {}
    task_ready::<GinsEngine>();
    task_ready_clone::<RewindEngine<120, 32>>();
    task_ready::<Eskf>();
    task_ready::<GinsOptions>();
    task_ready::<measurement::WheelSpeedScale>();
};
