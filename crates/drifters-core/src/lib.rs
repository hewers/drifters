//! Core types for aided inertial navigation on embedded targets.
//!
//! The state these describe is an *extended pose* — position, velocity and
//! attitude as one object — together with the sensor errors that corrupt it.
//! See [`types::Pva`] and [`types::NavState`]. Nothing here estimates anything;
//! this crate is the vocabulary the estimators share.
//!
//! This crate is `#![no_std]` and allocation-free. Every type it exposes is
//! `Copy`, fixed size, and safe to keep in a `static` or on a small stack. The
//! only required dependency is [`libm`], which keeps scalar math bit-identical
//! between a host test run and a Cortex-M target (see
//! `docs/adr/0004-linear-algebra.md`).
//!
//! # Features
//!
//! Both off by default, both additive:
//!
//! - `defmt`: `defmt::Format` on every public type that implements `Debug`,
//!   for logging on target.
//! - `serde`: `Serialize` and `Deserialize` on the value types configuration
//!   is made of. Unknown fields are errors. [`types::Attitude`] is written as
//!   its quaternion alone, and [`time::GpsTime`] as `gps_nanos`, which names
//!   its epoch.
//!
//! # Layout
//!
//! - [`math`] — fixed-size matrices, 3-vectors, and unit quaternions.
//! - [`earth`] — WGS-84 ellipsoid, normal gravity, and earth-rotation terms.
//! - [`frames`] — geodetic/ECEF/local-level conversions and frame conventions.
//! - [`time`] — GPS time of week arithmetic.
//! - [`types`] — sensor samples and navigation state shared by every crate.
//! - [`estimator`] — the interface the estimators share: the [`Estimator`]
//!   trait, GNSS epoch placement, gate thresholds.
//! - [`correlated`] — GNSS position error correlated over time, applied by
//!   measurement differencing with no state added, for any engine.
//! - [`rewind`] — applying a GNSS fix after its epoch, for any engine that
//!   implements [`Rewindable`].
//! - [`align`] — initial alignment: the starting state and its sigmas, worked
//!   out from the IMU and GNSS, for any engine.
//! - [`magnetometer`] — hard and soft iron calibration of a three-axis
//!   magnetometer, with or without an attitude to fit against.
//!
//! [`Estimator`]: estimator::Estimator
//! [`Rewindable`]: rewind::Rewindable
//!
//! # Conventions
//!
//! Frames follow `docs/frames.md`: body is forward-right-down (FRD), the local
//! level frame is north-east-down (NED), and attitude is stored as the unit
//! quaternion `q_nb` rotating a body vector into the navigation frame.

// On docs.rs, mark each feature-gated item with the feature it needs.
#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod align;
pub mod correlated;
pub mod datasheet;
pub mod earth;
pub mod estimator;
pub mod frames;
pub mod local;
pub mod magnetometer;
pub mod math;
pub mod mounting;
pub mod rewind;
pub mod time;
pub mod types;

// Every value a task owns or hands to another can move between tasks and
// threads and be shared by reference: any executor's task can own one, and a
// channel can carry one. Checked here, when the crate compiles, so that a change
// that would break it (a `Cell`, an `Rc`, a raw pointer) fails to build rather
// than surfacing in a user's executor. The engines are checked the same way in
// `drifters-eskf` and `drifters-eqf`.
const _: () = {
    const fn task_ready<T: Send + Sync + Copy + 'static>() {}
    task_ready::<types::ImuSample>();
    task_ready::<types::GnssFix>();
    task_ready::<types::NavState>();
    task_ready::<types::Pva>();
    task_ready::<estimator::PvaStd>();
    task_ready::<mounting::VehicleMounting>();
    task_ready::<mounting::MountingEstimator>();
    task_ready::<align::Aligner>();
    task_ready::<align::Alignment>();
    task_ready::<magnetometer::EllipsoidFit>();
    task_ready::<magnetometer::AidedMagFit>();
};

// The README's example runs as a doctest, so what crates.io shows compiles.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;

/// The scalar type used by every state, measurement, and matrix in the stack.
///
/// This is deliberately a single alias rather than a generic parameter. A
/// geodetic latitude carries roughly 1e-9 rad of meaningful resolution (~6 mm),
/// which `f32` cannot represent, so the position and attitude states require
/// `f64` regardless of the target. Centralizing the alias keeps the door open
/// for a future generic scalar without an API-wide churn; see
/// `docs/adr/0005-scalar-type.md`.
pub type F = f64;

/// Frequently used items, re-exported for `use drifters_core::prelude::*;`.
pub mod prelude {
    pub use crate::F;
    pub use crate::earth::Wgs84;
    pub use crate::estimator::{Estimator, GnssQueued};
    pub use crate::frames::{Ecef, Lla, Ned};
    pub use crate::math::{Mat3, Matrix, Quat, Real, Vec3};
    pub use crate::time::GpsTime;
    pub use crate::types::{
        Attitude, GnssFix, ImuError, ImuNoise, ImuSample, NavState, PositionFix, Pva,
    };
}
