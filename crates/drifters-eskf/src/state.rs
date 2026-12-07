//! Error-state layout.
//!
//! The filter estimates a 21-element *error* state rather than the navigation
//! state itself. That keeps the estimated quantity small and near-linear even
//! while the vehicle's actual attitude swings through the full sphere, and it
//! lets attitude live on the quaternion manifold instead of in a
//! singularity-prone three-parameter form.
//!
//! ```text
//! index  size  symbol  meaning                        unit
//!  0..3    3   δr      position error, NED            m
//!  3..6    3   δv      velocity error, NED            m/s
//!  6..9    3   φ       attitude error, NED            rad
//!  9..12   3   δb_g    gyroscope bias                 rad/s
//! 12..15   3   δb_a    accelerometer bias             m/s²
//! 15..18   3   δs_g    gyroscope scale factor         -
//! 18..21   3   δs_a    accelerometer scale factor     -
//! 21..24   3   δo      GNSS offset, NED               m     with `gnss-offset`
//! ```
//!
//! Under `reduced-state` the scale factors go and the GNSS offset, if built,
//! follows the accelerometer bias at 15..18. It is last either way, and like
//! the IMU errors it is first-order Gauss-Markov, so it joins them in the
//! partitioned time update.
//!
//! Position error is carried in **meters** in the local NED frame, not in
//! radians of latitude and longitude. That makes the covariance isotropic and
//! directly interpretable — a diagonal entry is a variance in m² at every
//! latitude — and it makes the GNSS measurement Jacobian the identity.
//!
//! The block order and the index names, `P_ID` to `SA_ID` for the states and
//! `VRW_ID` to `SASTD_ID` for the noise channels, are
//! [KF-GINS](https://github.com/i2Nav-WHU/KF-GINS)'s `StateID` and `NoiseID`,
//! kept so that the two can be read side by side.

use drifters_core::math::Matrix;

/// How many error states the IMU model has: 21, or 15 under `reduced-state`.
const N_IMU_STATE: usize = if cfg!(feature = "reduced-state") {
    15
} else {
    21
};
/// How many noise channels drive them: 18, or 12 under `reduced-state`.
const N_IMU_NOISE: usize = if cfg!(feature = "reduced-state") {
    12
} else {
    18
};

/// Whether the GNSS position error is a state.
pub const ESTIMATES_GNSS_OFFSET: bool = cfg!(feature = "gnss-offset");

/// Number of error states.
///
/// 21 by default, or 15 with the `reduced-state` feature, which drops the six
/// scale-factor states; `gnss-offset` adds three to either. Every matrix in the
/// filter is sized from this, so the reduced configuration takes the factored
/// covariance from 1,848 to 960 bytes and `StateMatrix` from 3,528 to 1,800.
pub const N_STATE: usize = N_IMU_STATE + if ESTIMATES_GNSS_OFFSET { 3 } else { 0 };

/// Number of driving process-noise channels.
pub const N_NOISE: usize = N_IMU_NOISE + if ESTIMATES_GNSS_OFFSET { 3 } else { 0 };

/// Whether the scale-factor states are estimated.
///
/// Reading this is preferable to `cfg!(feature = ...)` at call sites: it keeps
/// the *reason* — "are there scale-factor states?" — rather than the mechanism.
pub const ESTIMATES_SCALE_FACTORS: bool = cfg!(not(feature = "reduced-state"));

/// Index of the position error block.
pub const P_ID: usize = 0;
/// Index of the velocity error block.
pub const V_ID: usize = 3;
/// Index of the attitude error block.
pub const PHI_ID: usize = 6;
/// Index of the gyroscope bias block.
pub const BG_ID: usize = 9;
/// Index of the accelerometer bias block.
pub const BA_ID: usize = 12;
/// Index of the gyroscope scale-factor block.
///
/// Absent under `reduced-state`.
#[cfg(not(feature = "reduced-state"))]
pub const SG_ID: usize = 15;
/// Index of the accelerometer scale-factor block.
///
/// Absent under `reduced-state`.
#[cfg(not(feature = "reduced-state"))]
pub const SA_ID: usize = 18;

/// Index of the GNSS position error block, the last.
#[cfg(feature = "gnss-offset")]
pub const GO_ID: usize = N_IMU_STATE;

/// Index of the velocity random walk noise channel.
pub const VRW_ID: usize = 0;
/// Index of the angle random walk noise channel.
pub const ARW_ID: usize = 3;
/// Index of the gyroscope bias driving-noise channel.
pub const BGSTD_ID: usize = 6;
/// Index of the accelerometer bias driving-noise channel.
pub const BASTD_ID: usize = 9;
/// Index of the gyroscope scale-factor driving-noise channel.
///
/// Absent under `reduced-state`.
#[cfg(not(feature = "reduced-state"))]
pub const SGSTD_ID: usize = 12;
/// Index of the accelerometer scale-factor driving-noise channel.
///
/// Absent under `reduced-state`.
#[cfg(not(feature = "reduced-state"))]
pub const SASTD_ID: usize = 15;

/// Index of the GNSS position error's driving-noise channel, the last.
#[cfg(feature = "gnss-offset")]
pub const GOSTD_ID: usize = N_IMU_NOISE;

/// How many states have general dynamics: position, velocity, and attitude.
///
/// Every state from here up is an IMU error parameter, a first-order
/// Gauss-Markov process that depends on nothing but itself and is driven by its
/// own noise channel alone. [`crate::ud::Ud::predict_partitioned`] relies on
/// that to run Gram-Schmidt over these nine and nothing else, and
/// `the_parameter_states_are_self_contained` in `eskf` pins the structure.
pub const N_NAV: usize = BG_ID;

/// How many noise channels drive the navigation states: velocity and angle
/// random walk.
///
/// Every channel from here up drives exactly one parameter state, in state
/// order: channel `N_NAV_NOISE + k` drives state `N_NAV + k`.
pub const N_NAV_NOISE: usize = BGSTD_ID;

// One channel per parameter state, in either state layout.
const _: () = assert!(N_STATE - N_NAV == N_NOISE - N_NAV_NOISE);

/// The `21 × 21` covariance and transition matrix shape.
pub type StateMatrix = Matrix<N_STATE, N_STATE>;
/// The `21 × 1` error-state vector shape.
pub type StateVector = Matrix<N_STATE, 1>;
/// The `21 × 18` process-noise mapping shape.
pub type NoiseMatrix = Matrix<N_STATE, N_NOISE>;
/// The `18 × 18` process-noise spectral-density shape.
pub type NoiseCovariance = Matrix<N_NOISE, N_NOISE>;
/// The `9 × 6` block of the noise mapping that drives the navigation states.
///
/// All [`crate::ud::Ud::predict_partitioned`] needs of `G`: the rest is the
/// identity that drives each parameter state from its own channel.
pub type NavNoiseMatrix = Matrix<N_NAV, N_NAV_NOISE>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blocks_tile_the_state_without_gaps_or_overlap() {
        #[cfg(not(feature = "reduced-state"))]
        let starts = [P_ID, V_ID, PHI_ID, BG_ID, BA_ID, SG_ID, SA_ID];
        #[cfg(feature = "reduced-state")]
        let starts = [P_ID, V_ID, PHI_ID, BG_ID, BA_ID];
        for (i, s) in starts.iter().enumerate() {
            assert_eq!(*s, i * 3, "block {i} must start at {}", i * 3);
        }
        assert_eq!(starts[starts.len() - 1] + 3, N_IMU_STATE);
        #[cfg(feature = "gnss-offset")]
        assert_eq!(GO_ID + 3, N_STATE);
    }

    #[test]
    fn noise_blocks_tile_the_noise_vector() {
        #[cfg(not(feature = "reduced-state"))]
        let starts = [VRW_ID, ARW_ID, BGSTD_ID, BASTD_ID, SGSTD_ID, SASTD_ID];
        #[cfg(feature = "reduced-state")]
        let starts = [VRW_ID, ARW_ID, BGSTD_ID, BASTD_ID];
        for (i, s) in starts.iter().enumerate() {
            assert_eq!(*s, i * 3);
        }
        assert_eq!(starts[starts.len() - 1] + 3, N_IMU_NOISE);
        #[cfg(feature = "gnss-offset")]
        assert_eq!(GOSTD_ID + 3, N_NOISE);
    }
}

#[cfg(test)]
mod size_tests {
    use super::*;
    use core::mem::size_of;

    /// Footprint regression guard.
    ///
    /// These types go in a `static` or on a small stack, so their size is part
    /// of the interface on an embedded target. If a change here is intended,
    /// update the numbers *and* the "Resource budget" table in docs/design.md.
    #[cfg(not(any(feature = "reduced-state", feature = "gnss-offset")))]
    #[test]
    fn types_have_their_documented_footprint() {
        assert_eq!(size_of::<StateMatrix>(), 3_528, "21x21 f64 covariance");
        assert_eq!(size_of::<StateVector>(), 168, "21 f64 error state");
        assert_eq!(size_of::<NoiseMatrix>(), 3_024, "21x18 f64 noise mapping");
        assert_eq!(
            size_of::<crate::eskf::Eskf>(),
            if cfg!(feature = "f32-covariance") {
                1_104
            } else {
                2_024
            },
            "factored covariance + error state, plus the recorded NIS"
        );
        // The factored covariance is n(n+1)/2 scalars against a dense n², which
        // is the storage half of the case for it. 231 against 441 for the
        // 21-state filter.
        assert_eq!(
            size_of::<crate::ud::Ud>(),
            if cfg!(feature = "f32-covariance") {
                924
            } else {
                1_848
            },
            "231 scalars: 210 strictly-upper, 21 diagonal"
        );
        assert!(
            size_of::<crate::ud::Ud>() < size_of::<StateMatrix>(),
            "the factored form must not be larger than what it replaces"
        );

        // The smoothing recorder is seven 21x21 matrices, several times the
        // rest of the engine, so it is behind `smoothing` and a default build
        // does not have the field at all. A regression that puts it in
        // unconditionally shows up here as the larger number.
        assert_eq!(
            size_of::<crate::engine::GinsEngine>(),
            match (
                cfg!(feature = "smoothing"),
                cfg!(feature = "f32-covariance")
            ) {
                (true, false) => 29_592,
                (true, true) => 28_672,
                (false, false) => 3_952,
                (false, true) => 3_032,
            },
            "whole engine"
        );
    }

    /// The point of the reduced configuration: every matrix shrinks.
    #[cfg(all(feature = "reduced-state", not(feature = "gnss-offset")))]
    #[test]
    fn the_reduced_configuration_is_substantially_smaller() {
        assert_eq!(size_of::<StateMatrix>(), 1_800, "15x15 f64 covariance");
        assert_eq!(size_of::<StateVector>(), 120, "15 f64 error state");
        assert_eq!(size_of::<NoiseMatrix>(), 1_440, "15x12 f64 noise mapping");
        // Roughly half the 21-state covariance, which is what the feature buys.
        assert!(size_of::<StateMatrix>() * 2 < 3_528 + 300);

        // The factored form shrinks with it: 120 scalars against 231.
        let f32_covariance = cfg!(feature = "f32-covariance");
        assert_eq!(
            size_of::<crate::ud::Ud>(),
            if f32_covariance { 480 } else { 960 },
            "120 scalars: 105 strictly-upper, 15 diagonal"
        );
        assert_eq!(
            size_of::<crate::eskf::Eskf>(),
            if f32_covariance { 608 } else { 1_088 }
        );
        assert_eq!(
            size_of::<crate::engine::GinsEngine>(),
            match (cfg!(feature = "smoothing"), f32_covariance) {
                (true, false) => 16_224,
                (true, true) => 15_744,
                (false, false) => 2_872,
                (false, true) => 2_392,
            },
            "whole engine"
        );
    }

    /// What the three GNSS offset states cost, over either IMU model.
    #[cfg(feature = "gnss-offset")]
    #[test]
    fn the_gnss_offset_has_its_documented_footprint() {
        let reduced = cfg!(feature = "reduced-state");
        let f32_covariance = cfg!(feature = "f32-covariance");
        let (states, scalars) = if reduced { (18, 171) } else { (24, 300) };
        assert_eq!(N_STATE, states);
        assert_eq!(size_of::<StateMatrix>(), states * states * 8);
        assert_eq!(
            size_of::<crate::ud::Ud>(),
            scalars * if f32_covariance { 4 } else { 8 },
            "n(n+1)/2 scalars"
        );
        assert_eq!(
            size_of::<crate::engine::GinsEngine>(),
            match (reduced, cfg!(feature = "smoothing"), f32_covariance) {
                (false, true, false) => 37_968,
                (false, true, true) => 36_768,
                (false, false, false) => 4_672,
                (false, false, true) => 3_472,
                (true, true, false) => 22_440,
                (true, true, true) => 21_760,
                (true, false, false) => 3_448,
                (true, false, true) => 2_768,
            },
            "whole engine"
        );
    }

    /// Nothing on the data path may carry a destructor: every type must be
    /// trivially copyable so it can live in an interrupt handler's frame.
    #[test]
    fn filter_types_are_copy() {
        fn assert_copy<T: Copy>() {}
        assert_copy::<StateMatrix>();
        assert_copy::<crate::eskf::Eskf>();
        assert_copy::<crate::engine::GinsEngine>();
        assert_copy::<crate::config::GinsOptions>();
    }
}
