//! GNSS position error that is correlated over time: by measurement
//! differencing, with no state added, or as a state.
//!
//! # Why
//!
//! A receiver's position error is mostly a slowly varying offset: atmosphere,
//! orbit and clock errors and multipath change over minutes, not between one
//! fix and the next. On comma2k19 the u-blox error is 1.2 m north and 0.6 m
//! east, and it changes by 0.2 m and 0.1 m between fixes a tenth of a second
//! apart. An engine that takes each fix as independent averages ten a second,
//! and reports a position uncertainty far smaller than its error. Its
//! innovations are small, because the offset moves slowly, and its NIS falls
//! below what a consistent filter reads.
//!
//! # How
//!
//! Bryson and Henrikson's measurement differencing (1968). Model the error as
//! first-order Gauss-Markov, `v_k = Ψ v_{k−1} + η_{k−1}` with
//! `ψ = exp(−Δt/τ)` on each axis, and apply the difference `z_k − Ψ z_{k−1}`,
//! whose noise `η` is white, in place of the fix. The filter then takes from
//! each fix only what is new in it.
//!
//! In error-state form, with each fix's residual `r = h(x̂) − z ≈ H δx − v`,
//! the difference is
//!
//! ```text
//! ζ_k = r_k − Ψ c,    H* = H_k − Ψ B,    R* = R_k − Ψ R_k Ψ
//! ```
//!
//! where `c` is the residual of the last fix used and `B` its Jacobian, both
//! carried forward to now, so that `c ≈ B δx_k − v_{k−1}`:
//!
//! - across a propagation `δx ← Φ δx`, `B ← B Φ⁻¹`
//!   ([`Differencing::propagated`]);
//! - across a correction `dx` fed back into the estimate, `c ← c − B dx`
//!   ([`Differencing::corrected`]): the last fix's residual against the
//!   trajectory as it is now corrected;
//! - across a change of error coordinates `δx ← T δx`, such as the
//!   equivariant filter's reset, `B ← B T⁻¹` ([`Differencing::transformed`]).
//!
//! An engine therefore carries one residual and a `3 × N` matrix from fix to
//! fix, and the update stays the ordinary one, with a diagonal noise when `R`
//! is diagonal, which the factored covariances need.
//!
//! Left out: the process noise between the two fixes, which enters the
//! difference through `B` and is correlated with the prior. Over the interval
//! between fixes it is millimeters, against decimeters of GNSS error.
//!
//! # Horizontal and vertical
//!
//! The two decorrelate at different rates. On comma2k19 the vertical error
//! changes by 2 cm between fixes a tenth of a second apart, against 8 to 16 cm
//! horizontally, so [`FixCorrelation`] has a correlation time for each, and
//! `Ψ = ψ_h I + (ψ_v − ψ_h) d dᵀ` for the local vertical `d`. A single time
//! fitted to the horizontal took the vertical error there from 2.4 m to 3.4 m.
//! Written about `d`, `Ψ` turns with any rotation of the axes the fix is
//! expressed in, so `R*` stays positive definite when `R` is a diagonal turned
//! into a filter's own axes.
//!
//! # The white share
//!
//! [`FixCorrelation::white`] is the share of each fix's variance that is new
//! at every fix, on top of the slow part, and the difference's noise is then
//!
//! ```text
//! R* = R − (1 − 2w) Ψ R Ψ
//! ```
//!
//! for a white share `w`. That treats the difference's noise as white, which
//! with a white share it is not: consecutive differences share a white term,
//! with opposite signs. The closer together the fixes, the larger that term is
//! against the slow part's, and at 10 Hz on comma2k19 every white share tried
//! cost accuracy against none. It is there for fixes far enough apart that
//! the slow part dominates their difference.
//!
//! # As a state
//!
//! Differencing can carry one correlation time per axis and no more, and
//! the white share it allows is approximate. With the `gnss-offset` feature
//! on either engine, [`GnssOffset`] makes the error three states instead: a
//! slowly varying offset the engine estimates, and on top of it each fix's own
//! sigma, now the white part alone. That model is exact for an offset plus
//! white noise, and it is the one that fits a receiver whose error holds a
//! meter for minutes and jitters by decimeters between fixes. On comma2k19 it
//! keeps the accuracy of taking each fix as independent and reports an
//! uncertainty that covers the error, where differencing does the second and
//! not the first; docs/comma2k19.md measures both.
//!
//! The offset is the receiver's, so it enters GNSS position fixes alone. A
//! position from any other aid sees the trajectory without it, and that is
//! what makes the offset observable: a surveyed point, or any position aid
//! more accurate than the receiver, calibrates it.
//!
//! # References
//!
//! - A. E. Bryson and L. J. Henrikson, "Estimation using sampled data
//!   containing sequentially correlated noise", *J. Spacecraft and Rockets*
//!   5(6), 1968.
//! - M. G. Petovello, K. O'Keefe, G. Lachapelle, and M. E. Cannon,
//!   "Consideration of time-correlated errors in a Kalman filter applicable to
//!   GNSS", *J. Geodesy* 83(1), 2009.

use crate::F;
use crate::math::{Mat3, Matrix, Vec3};
use crate::time::GpsTime;

/// How a receiver's position error is correlated over time.
///
/// The error is taken as a slowly varying part, first-order Gauss-Markov with
/// correlation time [`horizontal_time`](Self::horizontal_time) across the
/// track and [`vertical_time`](Self::vertical_time) along the local vertical,
/// and a white part, a share [`white`](Self::white) of each fix's variance.
/// Each fix's own sigma is the total. See [the module documentation](self).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct FixCorrelation {
    /// Correlation time of the horizontal error's slow part, seconds.
    /// Positive.
    pub horizontal_time: F,
    /// Correlation time of the vertical error's slow part, seconds. Positive.
    pub vertical_time: F,
    /// The share of each fix's variance that is new at every fix, from zero
    /// up to but not including one.
    pub white: F,
}

impl FixCorrelation {
    /// An error with a correlation time of `time` seconds on every axis, and
    /// a share `white` of its variance new at every fix.
    pub const fn new(time: F, white: F) -> Self {
        Self {
            horizontal_time: time,
            vertical_time: time,
            white,
        }
    }

    /// The same, with a correlation time of `time` seconds for the vertical
    /// error instead.
    #[must_use]
    pub const fn with_vertical_time(mut self, time: F) -> Self {
        self.vertical_time = time;
        self
    }

    /// Whether this can be used: positive, finite correlation times and a
    /// white share in `[0, 1)`.
    ///
    /// A share of one would be an error with no slow part, which is white
    /// noise, and differencing white noise adds noise. Leave the setting off
    /// for that.
    pub fn is_valid(&self) -> bool {
        let time = |t: F| t.is_finite() && t > 0.0;
        time(self.horizontal_time) && time(self.vertical_time) && (0.0..1.0).contains(&self.white)
    }

    /// The correlations `ψ = exp(−Δt/τ)` between fixes `seconds` apart,
    /// horizontal and vertical.
    pub fn correlation(&self, seconds: F) -> (F, F) {
        (
            libm::exp(-seconds / self.horizontal_time),
            libm::exp(-seconds / self.vertical_time),
        )
    }

    /// `Ψ = ψ_h I + (ψ_v − ψ_h) d dᵀ` between fixes `seconds` apart, in axes
    /// where `down` is the local vertical, a unit vector: `(0, 0, 1)` in NED.
    pub fn correlation_matrix(&self, seconds: F, down: Vec3) -> Mat3 {
        let (horizontal, vertical) = self.correlation(seconds);
        let mut psi = Mat3::identity() * horizontal;
        let d = down.to_array();
        for (i, row) in psi.data.iter_mut().enumerate() {
            for (j, x) in row.iter_mut().enumerate() {
                *x += (vertical - horizontal) * d[i] * d[j];
            }
        }
        psi
    }

    /// The noise `R − (1 − 2w) Ψ R Ψ` of a fix's difference with one
    /// correlated with it by `psi`, for the fix's own noise `noise`.
    pub fn differenced_noise(&self, noise: &Mat3, psi: &Mat3) -> Mat3 {
        *noise - psi.matmul(noise).matmul(psi) * (1.0 - 2.0 * self.white)
    }
}

/// A receiver's position error as a state: a slowly varying offset,
/// first-order Gauss-Markov on each axis, which an engine built with the
/// `gnss-offset` feature estimates alongside the trajectory.
///
/// Each fix's [`position_std`](crate::types::GnssFix::position_std) is then
/// the white part of its error alone, on top of this. A start position taken
/// from a fix carries the offset too, so its sigma should be the two
/// combined. See [the module documentation](self).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct GnssOffset {
    /// Steady-state one-sigma of the offset on each horizontal axis, meters.
    /// Positive.
    pub horizontal_std: F,
    /// Steady-state one-sigma of the offset along the local vertical, meters.
    /// Positive.
    pub vertical_std: F,
    /// Correlation time of the horizontal offset, seconds. Positive.
    pub horizontal_time: F,
    /// Correlation time of the vertical offset, seconds. Positive.
    pub vertical_time: F,
}

impl GnssOffset {
    /// An offset of `std` meters with a correlation time of `time` seconds on
    /// every axis.
    pub const fn new(std: F, time: F) -> Self {
        Self {
            horizontal_std: std,
            vertical_std: std,
            horizontal_time: time,
            vertical_time: time,
        }
    }

    /// The same, with `std` meters and `time` seconds along the vertical
    /// instead.
    #[must_use]
    pub const fn with_vertical(mut self, std: F, time: F) -> Self {
        self.vertical_std = std;
        self.vertical_time = time;
        self
    }

    /// Whether this can be used: positive, finite sigmas and correlation
    /// times.
    pub fn is_valid(&self) -> bool {
        let positive = |x: F| x.is_finite() && x > 0.0;
        positive(self.horizontal_std)
            && positive(self.vertical_std)
            && positive(self.horizontal_time)
            && positive(self.vertical_time)
    }

    /// The steady-state sigmas north, east and down.
    pub fn std_ned(&self) -> Vec3 {
        Vec3::new(self.horizontal_std, self.horizontal_std, self.vertical_std)
    }

    /// The decay rates `1/τ` north, east and down, per second.
    pub fn decay_ned(&self) -> Vec3 {
        Vec3::new(
            1.0 / self.horizontal_time,
            1.0 / self.horizontal_time,
            1.0 / self.vertical_time,
        )
    }

    /// The spectral densities `2σ²/τ` of the noise driving the offset north,
    /// east and down, which hold its variance at `σ²`.
    pub fn density_ned(&self) -> Vec3 {
        let density = |std: F, time: F| 2.0 * std * std / time;
        Vec3::new(
            density(self.horizontal_std, self.horizontal_time),
            density(self.horizontal_std, self.horizontal_time),
            density(self.vertical_std, self.vertical_time),
        )
    }
}

/// A GNSS position measurement as the engine should apply it: differenced
/// against the last fix used, or the fix as it came.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Differenced<const N: usize> {
    /// The innovation, predicted minus measured, meters.
    pub residual: Vec3,
    /// Its Jacobian with respect to the error state.
    pub rows: Matrix<3, N>,
    /// Its noise covariance.
    pub noise: Mat3,
    /// The correlation `Ψ` with the last fix used. Zero for a fix applied as
    /// it came: the first, or one at or before the last.
    pub psi: Mat3,
}

/// The last fix used, carried forward to the present.
///
/// An engine holds one, `N` being its error-state dimension, and keeps it
/// current: [`propagated`](Self::propagated) at every propagation,
/// [`corrected`](Self::corrected) at every correction it feeds back, and
/// [`transformed`](Self::transformed) whenever its error coordinates change.
/// At a fix it asks for the [`measurement`](Self::measurement) to apply, and
/// once that is applied [`restart`](Self::restart)s from the fix.
///
/// 544 bytes at 21 states, 400 at 15: a `3 × N` matrix, a residual and a
/// time.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Differencing<const N: usize> {
    /// The epoch of the last fix used, or `None` before the first.
    time: Option<GpsTime>,
    /// That fix's residual against the trajectory as corrected since.
    residual: Vec3,
    /// That fix's Jacobian with respect to the current error state.
    rows: Matrix<3, N>,
}

impl<const N: usize> Default for Differencing<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Differencing<N> {
    /// Nothing carried yet.
    pub const fn new() -> Self {
        Self {
            time: None,
            residual: Vec3::ZERO,
            rows: Matrix::zeros(),
        }
    }

    /// Whether a fix is being carried, so that the next one is differenced
    /// against it.
    pub const fn is_carrying(&self) -> bool {
        self.time.is_some()
    }

    /// Forget the last fix: the next is applied as it comes.
    pub fn clear(&mut self) {
        *self = Self::new();
    }

    /// The measurement to apply for a fix at `time` with residual `residual`
    /// (predicted minus measured), Jacobian `rows` and noise `noise`, all in
    /// axes where `down` is the local vertical: `(0, 0, 1)` for NED.
    ///
    /// Differenced against the last fix used, if there is one and it is
    /// earlier. Otherwise the fix as it came, and the same when the two are so
    /// far apart that they are not correlated at all.
    ///
    /// `noise` should be a diagonal in the local NED axes, as a fix's sigmas
    /// give it, or one turned from there into other axes. A correlation across
    /// the vertical and the horizontal can leave the difference's noise
    /// indefinite when their correlation times differ.
    pub fn measurement(
        &self,
        correlation: &FixCorrelation,
        time: GpsTime,
        residual: Vec3,
        rows: &Matrix<3, N>,
        noise: &Mat3,
        down: Vec3,
    ) -> Differenced<N> {
        let as_it_came = Differenced {
            residual,
            rows: *rows,
            noise: *noise,
            psi: Mat3::zeros(),
        };
        let Some(previous) = self.time else {
            return as_it_came;
        };
        let seconds = time.seconds_since(previous);
        if seconds.is_nan() || seconds <= 0.0 {
            return as_it_came;
        }
        let psi = correlation.correlation_matrix(seconds, down);
        if !psi.is_finite() || psi.amax() == 0.0 {
            return as_it_came;
        }
        Differenced {
            residual: residual - psi * self.residual,
            rows: *rows - psi.matmul(&self.rows),
            noise: correlation.differenced_noise(noise, &psi),
            psi,
        }
    }

    /// Carry from a fix at `time` just applied: its residual and Jacobian,
    /// evaluated at the corrected estimate.
    pub fn restart(&mut self, time: GpsTime, residual: Vec3, rows: &Matrix<3, N>) {
        self.time = Some(time);
        self.residual = residual;
        self.rows = *rows;
    }

    /// A correction `dx` was fed back into the estimate: the estimate became
    /// `x̂ ⊖ dx`, and the error state `δx − dx`.
    pub fn corrected(&mut self, dx: &[F; N]) {
        if !self.is_carrying() {
            return;
        }
        // A row at a time into a new `Vec3`, not through its index, whose
        // out-of-range arm the optimizer cannot rule out: the panic audit
        // would find it on the data path.
        let shift = |row: &[F; N]| -> F { row.iter().zip(dx).map(|(b, d)| b * d).sum() };
        let [x, y, z] = &self.rows.data;
        self.residual -= Vec3::new(shift(x), shift(y), shift(z));
    }

    /// The error state was propagated, `δx ← Φ δx`. `times_phi` returns
    /// `X Φ` for a `3 × N` matrix `X`.
    ///
    /// `B ← B Φ⁻¹`, by two steps of the fixed point `X = B + X − X Φ`, which
    /// is exact to third order in `Φ − I`. A transition across one IMU interval
    /// is close enough to the identity for that to be far below anything a
    /// GNSS fix can resolve.
    pub fn propagated(&mut self, times_phi: impl Fn(&Matrix<3, N>) -> Matrix<3, N>) {
        if !self.is_carrying() {
            return;
        }
        let b = self.rows;
        let mut x = b;
        for _ in 0..2 {
            x = b + x - times_phi(&x);
        }
        self.rows = x;
    }

    /// The error coordinates changed, `δx ← T δx`. `times_inverse` returns
    /// `X T⁻¹` for a `3 × N` matrix `X`.
    pub fn transformed(&mut self, times_inverse: impl FnOnce(&Matrix<3, N>) -> Matrix<3, N>) {
        if !self.is_carrying() {
            return;
        }
        self.rows = times_inverse(&self.rows);
    }

    /// The last fix's Jacobian with respect to the current error state.
    pub fn rows(&self) -> &Matrix<3, N> {
        &self.rows
    }

    /// The last fix's residual against the trajectory as corrected since.
    pub fn residual(&self) -> Vec3 {
        self.residual
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_offset_model_needs_positive_finite_figures() {
        assert!(
            GnssOffset::new(1.2, 3000.0)
                .with_vertical(3.0, 3000.0)
                .is_valid()
        );
        for bad in [0.0, -1.0, F::NAN, F::INFINITY] {
            assert!(!GnssOffset::new(bad, 3000.0).is_valid());
            assert!(!GnssOffset::new(1.2, bad).is_valid());
            assert!(
                !GnssOffset::new(1.2, 3000.0)
                    .with_vertical(bad, 3000.0)
                    .is_valid()
            );
            assert!(
                !GnssOffset::new(1.2, 3000.0)
                    .with_vertical(3.0, bad)
                    .is_valid()
            );
        }
    }

    #[test]
    fn an_offset_model_holds_its_variance() {
        // dσ²/dt = −2σ²/τ + q is zero at q = 2σ²/τ.
        let model = GnssOffset::new(1.2, 3000.0).with_vertical(3.0, 600.0);
        let (std, decay, density) = (model.std_ned(), model.decay_ned(), model.density_ned());
        for i in 0..3 {
            let rate = -2.0 * decay[i] * std[i] * std[i] + density[i];
            assert!(rate.abs() < 1e-15, "axis {i}: {rate}");
        }
        assert_eq!(std, Vec3::new(1.2, 1.2, 3.0));
    }

    const DOWN: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    fn at(seconds: F) -> GpsTime {
        GpsTime::new(2000, seconds)
    }

    fn close(a: &Mat3, b: &Mat3, tolerance: F) -> bool {
        (*a - *b).amax() <= tolerance
    }

    #[test]
    fn validity_needs_positive_times_and_a_share_below_one() {
        assert!(FixCorrelation::new(60.0, 0.0).is_valid());
        assert!(FixCorrelation::new(60.0, 0.5).is_valid());
        assert!(
            FixCorrelation::new(60.0, 0.0)
                .with_vertical_time(3000.0)
                .is_valid()
        );
        assert!(!FixCorrelation::new(0.0, 0.0).is_valid());
        assert!(!FixCorrelation::new(-1.0, 0.0).is_valid());
        assert!(!FixCorrelation::new(F::INFINITY, 0.0).is_valid());
        assert!(!FixCorrelation::new(F::NAN, 0.0).is_valid());
        assert!(
            !FixCorrelation::new(60.0, 0.0)
                .with_vertical_time(0.0)
                .is_valid()
        );
        assert!(
            !FixCorrelation::new(60.0, 0.0)
                .with_vertical_time(F::NAN)
                .is_valid()
        );
        assert!(!FixCorrelation::new(60.0, 1.0).is_valid());
        assert!(!FixCorrelation::new(60.0, -0.1).is_valid());
        assert!(!FixCorrelation::new(60.0, F::NAN).is_valid());
    }

    #[test]
    fn the_correlation_matrix_is_horizontal_across_and_vertical_along_down() {
        let c = FixCorrelation::new(10.0, 0.0).with_vertical_time(1000.0);
        let (h, v) = c.correlation(1.0);
        assert!((h - (-0.1_f64).exp()).abs() < 1e-15);
        assert!((v - (-0.001_f64).exp()).abs() < 1e-15);
        let psi = c.correlation_matrix(1.0, DOWN);
        assert!(close(&psi, &Mat3::from_diagonal(&[h, h, v]), 1e-15));
        // Turned with the axes: the vertical correlation along the new down.
        let turn = crate::math::Quat::from_euler(0.3, -0.2, 1.1).to_dcm();
        let turned = c.correlation_matrix(1.0, turn * DOWN);
        assert!(close(
            &turned,
            &turn.matmul(&psi).mul_transpose(&turn),
            1e-14
        ));
    }

    #[test]
    fn the_noise_runs_from_white_to_the_gauss_markov_innovation() {
        let slow = FixCorrelation::new(100.0, 0.0);
        let r = Mat3::from_diagonal(&[1.0, 4.0, 9.0]);
        // Uncorrelated fixes keep their noise; identical ones have none left.
        assert!(close(
            &slow.differenced_noise(&r, &Mat3::zeros()),
            &r,
            1e-15
        ));
        assert!(slow.differenced_noise(&r, &Mat3::identity()).amax() < 1e-15);
        let psi = slow.correlation(0.1).0;
        let expected = r * (1.0 - psi * psi);
        let got = slow.differenced_noise(&r, &(Mat3::identity() * psi));
        assert!(close(&got, &expected, 1e-15));
        // A white share leaves a floor of about twice itself.
        let jittery = FixCorrelation::new(100.0, 0.01);
        let floor = jittery.differenced_noise(&r, &Mat3::identity());
        assert!(close(&floor, &(r * 0.02), 1e-15));
    }

    #[test]
    fn the_first_fix_is_applied_as_it_came() {
        let d = Differencing::<4>::new();
        let rows = Matrix::<3, 4>::splat(1.0);
        let m = d.measurement(
            &FixCorrelation::new(60.0, 0.0),
            at(10.0),
            Vec3::new(1.0, 2.0, 3.0),
            &rows,
            &Mat3::identity(),
            DOWN,
        );
        assert_eq!(m.psi.data, Mat3::zeros().data);
        assert_eq!(m.residual, Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(m.rows.data, rows.data);
        assert_eq!(m.noise.data, Mat3::identity().data);
    }

    #[test]
    fn a_fix_is_differenced_against_the_last_one() {
        let correlation = FixCorrelation::new(10.0, 0.0).with_vertical_time(100.0);
        let mut d = Differencing::<2>::new();
        let previous_rows = Matrix::from_rows([[1.0, 0.0], [0.0, 1.0], [1.0, 0.0]]);
        d.restart(at(10.0), Vec3::new(1.0, -1.0, 0.5), &previous_rows);
        let rows = Matrix::from_rows([[2.0, 0.0], [0.0, 2.0], [1.0, 1.0]]);
        let m = d.measurement(
            &correlation,
            at(11.0),
            Vec3::new(3.0, 1.0, 1.0),
            &rows,
            &Mat3::identity(),
            DOWN,
        );
        let (h, v) = ((-0.1_f64).exp(), (-0.01_f64).exp());
        assert!((m.psi[(0, 0)] - h).abs() < 1e-15);
        assert!((m.psi[(2, 2)] - v).abs() < 1e-15);
        assert!((m.residual.x - (3.0 - h)).abs() < 1e-15);
        assert!((m.residual.y - (1.0 + h)).abs() < 1e-15);
        assert!((m.residual.z - (1.0 - 0.5 * v)).abs() < 1e-15);
        assert!((m.rows[(0, 0)] - (2.0 - h)).abs() < 1e-15);
        assert!((m.rows[(2, 0)] - (1.0 - v)).abs() < 1e-15);
        assert!((m.rows[(2, 1)] - 1.0).abs() < 1e-15);
        assert!((m.noise[(1, 1)] - (1.0 - h * h)).abs() < 1e-15);
        assert!((m.noise[(2, 2)] - (1.0 - v * v)).abs() < 1e-15);
        assert_eq!(m.noise[(0, 1)], 0.0);
        assert_eq!(m.noise[(0, 2)], 0.0);
    }

    /// The same fix in axes turned from NED gives the same measurement,
    /// turned: nothing about the differencing depends on the axes.
    #[test]
    fn the_difference_turns_with_the_axes() {
        let correlation = FixCorrelation::new(10.0, 0.05).with_vertical_time(1000.0);
        let turn = crate::math::Quat::from_euler(0.02, -0.01, 0.7).to_dcm();
        let r = Mat3::from_diagonal(&[1.0, 0.5, 4.0]);
        let previous = (
            Vec3::new(1.0, -1.0, 0.5),
            Matrix::<3, 2>::from_rows([[1.0, 0.0], [0.0, 1.0], [1.0, 0.0]]),
        );
        let now = (
            Vec3::new(3.0, 1.0, 1.0),
            Matrix::<3, 2>::from_rows([[2.0, 0.0], [0.0, 2.0], [1.0, 1.0]]),
        );

        let mut ned = Differencing::<2>::new();
        ned.restart(at(10.0), previous.0, &previous.1);
        let a = ned.measurement(&correlation, at(11.0), now.0, &now.1, &r, DOWN);

        let mut turned = Differencing::<2>::new();
        turned.restart(at(10.0), turn * previous.0, &turn.matmul(&previous.1));
        let b = turned.measurement(
            &correlation,
            at(11.0),
            turn * now.0,
            &turn.matmul(&now.1),
            &turn.matmul(&r).mul_transpose(&turn),
            turn * DOWN,
        );
        assert!((b.residual - turn * a.residual).norm() < 1e-14);
        assert!((b.rows - turn.matmul(&a.rows)).amax() < 1e-14);
        assert!(close(
            &b.noise,
            &turn.matmul(&a.noise).mul_transpose(&turn),
            1e-14
        ));
    }

    #[test]
    fn a_fix_at_or_before_the_last_one_is_applied_as_it_came() {
        let mut d = Differencing::<1>::new();
        d.restart(at(10.0), Vec3::splat(1.0), &Matrix::splat(1.0));
        let correlation = FixCorrelation::new(10.0, 0.0);
        for t in [10.0, 9.0] {
            let m = d.measurement(
                &correlation,
                at(t),
                Vec3::ZERO,
                &Matrix::zeros(),
                &Mat3::identity(),
                DOWN,
            );
            assert_eq!(m.psi.data, Mat3::zeros().data);
        }
    }

    #[test]
    fn a_correction_moves_the_carried_residual() {
        let mut d = Differencing::<2>::new();
        d.corrected(&[1.0, 1.0]);
        assert_eq!(d.residual(), Vec3::ZERO, "nothing carried, nothing to move");
        d.restart(
            at(0.0),
            Vec3::new(1.0, 2.0, 3.0),
            &Matrix::from_rows([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]),
        );
        d.corrected(&[0.25, -0.5]);
        assert_eq!(d.residual(), Vec3::new(0.75, 2.5, 3.25));
    }

    #[test]
    fn propagation_carries_the_jacobian_back_through_the_transition() {
        // Position driven by velocity over 0.01 s, in a two-state model.
        let dt = 0.01;
        let phi = Matrix::<2, 2>::from_rows([[1.0, dt], [0.0, 1.0]]);
        let mut d = Differencing::<2>::new();
        d.restart(
            at(0.0),
            Vec3::ZERO,
            &Matrix::from_rows([[1.0, 0.0], [0.0, 0.0], [0.0, 0.0]]),
        );
        for _ in 0..100 {
            d.propagated(|x| x.matmul(&phi));
        }
        // A second later, the position then is the position now less a
        // second of velocity.
        assert!((d.rows()[(0, 0)] - 1.0).abs() < 1e-12);
        assert!(
            (d.rows()[(0, 1)] + 1.0).abs() < 1e-9,
            "{}",
            d.rows()[(0, 1)]
        );
    }

    #[test]
    fn the_carried_jacobian_inverts_a_general_transition_to_third_order() {
        let a = Matrix::<3, 3>::from_rows([
            [0.01, 0.02, -0.01],
            [0.0, -0.02, 0.03],
            [0.015, 0.0, 0.01],
        ]);
        let phi = Mat3::identity() + a;
        let b = Matrix::<3, 3>::from_rows([[1.0, 2.0, 3.0], [-1.0, 0.5, 0.0], [0.0, 1.0, -2.0]]);
        let mut d = Differencing::<3>::new();
        d.restart(at(0.0), Vec3::ZERO, &b);
        d.propagated(|x| x.matmul(&phi));
        // Exact: B Φ⁻¹ Φ = B.
        let back = d.rows().matmul(&phi);
        let error = (back - b).amax();
        assert!(error < 1e-4 * b.amax(), "{error}");
    }

    #[test]
    fn a_change_of_coordinates_is_applied_to_the_jacobian_alone() {
        let mut d = Differencing::<2>::new();
        d.restart(at(0.0), Vec3::new(1.0, 1.0, 1.0), &Matrix::splat(1.0));
        d.transformed(|x| *x * 2.0);
        assert_eq!(d.rows()[(1, 1)], 2.0);
        assert_eq!(d.residual(), Vec3::new(1.0, 1.0, 1.0));
    }

    #[test]
    fn it_has_its_documented_footprint() {
        use core::mem::size_of;
        assert_eq!(size_of::<Differencing<21>>(), 544);
        assert_eq!(size_of::<Differencing<15>>(), 400);
        assert_eq!(size_of::<FixCorrelation>(), 24);
    }

    #[test]
    fn clearing_forgets_the_last_fix() {
        let mut d = Differencing::<1>::new();
        d.restart(at(1.0), Vec3::splat(1.0), &Matrix::splat(1.0));
        assert!(d.is_carrying());
        d.clear();
        assert!(!d.is_carrying());
    }
}
