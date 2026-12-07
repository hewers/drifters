//! Attitude from a start already in motion, with no rest.
//!
//! # The fit
//!
//! Wu and Pan's velocity integration formula. Freeze the body frame `b₀` and
//! the navigation frame `n₀` in inertial space at the start. The specific
//! force integrated in `b₀` from one GNSS epoch to another,
//!
//! ```text
//! β = ∫ C(b₀ ← b) f dt
//! ```
//!
//! is what the IMU alone knows about the motion, and the same change seen from
//! the ground is
//!
//! ```text
//! α = C(n₀ ← n) v − v_r + ∫ C(n₀ ← n) (ω_ie × v − g) dt
//! ```
//!
//! from the GNSS velocities `v` and the reference fix's `v_r`, gravity, and
//! the Earth's rate. One constant rotation takes the first to the second,
//! `C(n₀ ← b₀) β = α`, whatever the vehicle does. Gravity dominates every `α`,
//! which fixes roll and pitch. Heading comes from the horizontal change in
//! velocity, so it needs the vehicle to accelerate, brake or turn. A start at
//! a steady speed in a straight line leaves heading unobserved, and the fit
//! waits for it.
//!
//! Nothing is subtracted from the IMU, because nothing could be measured at
//! rest, and nothing assumes the vehicle moves along its body axis.
//!
//! # The sensor errors
//!
//! Without a rest, the biases are unknown, and over a minute they are not
//! small. A gyro bias `b_g` turns the frozen body frame by `Q b_g`, with
//! `Q = ∫ C(b₀ ← b) dt`. That tips gravity into the horizontal and moves `β`
//! by `J b_g`, with `J = ∫ [C f ×] Q dt`, an error that grows as the square of
//! the time. An accelerometer bias `b_a` moves `β` by `−Q b_a`. Charged to
//! the attitude at their priors, a phone's biases would leave a heading no
//! better than twenty degrees, so they are estimated instead, with the
//! reference fix's velocity error `e_r`, which every pair shares.
//!
//! Each pair is linear in all twelve unknowns once rotated into `b₀`:
//!
//! ```text
//! Ĉᵀ α − β = −[β ×] φ + J b_g − Q b_a − e_r
//! ```
//!
//! for a rotation `C = Ĉ (I + [φ ×])` near a guess `Ĉ`. The normal matrix of
//! that least-squares problem needs no rotation, so it is kept as sums, and
//! only its right-hand side needs `Ĉ`, through `Σ w α_l J` and `Σ w α_l Q` for
//! each axis `l` of `α`. The turn-on priors from [`AlignConfig`] weigh against
//! the biases, so that what the motion cannot tell apart stays near zero
//! instead of absorbing the noise.
//!
//! # The steps
//!
//! The biases, in which the pairs are linear, are solved out of each step,
//! and the rotation steps by Newton's method on what is left. The same sums
//! give its derivative exactly. The normal matrix's own block for the
//! rotation is built from `β` where the pairs have `Ĉᵀ α`, and the two differ
//! by as much as the biases move `β`, which on a phone is as much as the
//! motion itself: steps with that block circle the answer instead of reaching
//! it. From far off, Newton's step can head for a saddle as readily as for
//! the answer, so where its curvature is not positive the normal matrix's
//! step, always downhill, is taken instead. The first fit starts from
//! Davenport's q-method on `Σ w α βᵀ`, each later one from the last, and a
//! fit that has not converged in a few steps reports nothing.
//!
//! What it cannot separate is fundamental. In a steady turn, a bias along the
//! direction of travel looks exactly like a heading error of `b / a`, for the
//! centripetal acceleration `a`, and only a change of maneuver tells them
//! apart. The sigma says so.
//!
//! # The weights
//!
//! Each pair is weighted by its velocity sigmas, horizontal and vertical
//! apart, so that a receiver that reports no vertical velocity, with a sigma
//! to match, costs what it should and no more. The vertical is taken along
//! one direction in `b₀` for every pair, the first pair's `−β`, which gravity
//! puts within a few degrees of it, so that the weighted sums are one cost at
//! any rotation. Each pair's own guess at the vertical would be closer, but
//! the sums would then be the cost of nothing: on comma2k19's highway drives
//! the fit made the reference fix's vertical velocity error sixteen meters a
//! second, and a misfit came out negative. Off by `ε`, the one direction lets
//! a vertical velocity error into the horizontal at `ε` of its size.
//!
//! Receivers smooth their velocity, so fixes ten a second do not carry ten
//! times what one does: each pair's variance is widened by how much of
//! `VELOCITY_CORRELATION`, a second, it shares with the one before.
//!
//! # The sigma
//!
//! The inverse of the normal matrix with the priors, widened, as the heading
//! at rest is, when the pairs fit each other worse than their sigmas promise,
//! with the pairs counted as the independent ones they amount to.
//! The attitude handed over is corrected for the gyro bias found, and its
//! sigma carries what remains unknown of that bias through `Q`. The biases
//! found are handed over too, with their sigmas.
//!
//! # References
//!
//! - M. Wu and X. Pan, "Velocity/position integration formula part I:
//!   Application to in-flight coarse alignment", *IEEE TAES* 49(2), 2013.
//! - P. B. Davenport, "A vector approach to the algebra of rotations with
//!   applications", NASA TN D-4696, 1968.
//! - F. L. Markley and J. L. Crassidis, *Fundamentals of Spacecraft Attitude
//!   Determination and Control*, Springer, 2014, §5.5.

// A refusal here has to happen for NaN as well, and `!(a <= b)` says so where
// `a > b` would let it through.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::{
    AlignConfig, FixAt, GROSS_ERROR, HEADING_PATIENCE, MAX_HEADING_REJECTIONS, MIN_HEADING_EPOCHS,
    PositionCheck, Reference, Snapshot, Track, usable_velocity,
};
use crate::F;
use crate::earth::Wgs84;
use crate::frames::Lla;
// `Real` supplies the no_std float math; see math::real for why the test
// harness's injected `std` makes this look unused.
#[cfg_attr(any(test, feature = "std", feature = "serde"), allow(unused_imports))]
use crate::math::Real;
use crate::math::{Cholesky, Mat3, Matrix, Quat, Vec3};
use crate::time::GpsTime;
use crate::types::{GnssFix, ImuSample};

/// Snapshots in the track's history, one every eighth of a second. The
/// specific force a vehicle feels changes smoothly, so interpolating over that
/// gap costs millimeters per second, and saves most of the memory of the finer
/// history at rest.
const HISTORY: usize = 8;

/// Sweeps of the Jacobi eigenvalue iteration. A symmetric `4 × 4` converges to
/// working precision in well under this.
const JACOBI_SWEEPS: usize = 20;

/// Normalized squared residual, over three axes, beyond which a fix
/// disagrees with the fit so far.
const OUTLIER: F = 20.0;

/// Largest turn, radians, a gyro bias may give the frozen body frame over the
/// fit, at its prior or as found, whichever is larger. The fit takes that
/// turn to first order, `Q b_g`, and what it leaves out grows as its square
/// and tips gravity: at 0.15 rad, about half a degree of heading and a tenth
/// of a m/s² of vertical accelerometer bias, of which the sigmas know nothing.
/// A consumer part's turn-on offset, half a degree a second or more, passes
/// this within seconds, and then only a rest, which measures the bias
/// outright, can level the sensor. On comma2k19's raw gyro, four degrees a
/// second off, the fit without this put headings 80° out under 5° sigmas.
const MAX_BIAS_TURN: F = 0.15;

/// Seconds over which a receiver's velocity errors stay correlated. Receivers
/// smooth their velocity, so ten fixes a second carry about as much as one,
/// and each is weighted as such.
const VELOCITY_CORRELATION: F = 1.0;

/// The groups of unknowns: the rotation's correction `φ`, the gyro bias, the
/// accelerometer bias, and the reference fix's velocity error, each three
/// wide and all in `b₀`, in that order.
const GROUPS: usize = 4;
const UNKNOWNS: usize = 3 * GROUPS;
/// The unknowns other than the rotation, in which the pairs are linear.
const BIASES: usize = UNKNOWNS - 3;
/// Blocks in the upper triangle of the normal matrix.
const BLOCKS: usize = GROUPS * (GROUPS + 1) / 2;

/// Steps allowed. The pairs are linear in everything but the rotation, so
/// from the previous solution two or three suffice, and from the q-method's
/// guess a few more.
const STEPS: usize = 10;
/// Largest turn of the rotation in one step, radians: far from the answer the
/// linearization is poor, and a longer step can overshoot.
const STEP_LIMIT: F = 0.3;
/// A step this small, radians, is converged.
const CONVERGED: F = 1.0e-7;
/// IMU time for each step of a fit, seconds: one step with each sample at
/// 100 Hz, and more with each from a slower IMU, which leaves more time
/// between samples. A fit is the first guess and up to `STEPS` steps.
const STEP_TIME: F = 0.01;
/// How a constant sensor bias moves the body-frame integrals, since the start.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Sensitivity {
    /// `Q = ∫ C(b₀ ← b) dt`: what a constant accelerometer bias adds to `β`,
    /// and how far a constant gyro bias has turned the body frame.
    accel: Mat3,
    /// `J = ∫ [C(b₀ ← b) f ×] Q dt`: what a constant gyro bias takes from `β`.
    gyro: Mat3,
}

impl Sensitivity {
    const ZERO: Self = Self {
        accel: Mat3::zeros(),
        gyro: Mat3::zeros(),
    };
}

/// The navigation side, from the reference fix on.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Nav {
    /// The newest fix folded in.
    epoch: GpsTime,
    /// `C(n₀ ← n)` at that fix.
    to_start: Quat,
    /// `ω_in` there, in its own navigation frame.
    rate: Vec3,
    /// `C(n₀ ← n) (ω_ie × v − g)` there.
    term: Vec3,
    /// `∫ C(n₀ ← n) (ω_ie × v − g) dt` since the reference fix.
    integral: Vec3,
    /// The reference fix's velocity and its variance, in `n₀`, which is its
    /// own navigation frame.
    velocity: Vec3,
    velocity_variance: Vec3,
    /// Track time of the reference fix.
    t: F,
    /// `β` at the reference fix, of the antenna.
    body: Vec3,
    /// The sensitivities at the reference fix.
    sensitivity: Sensitivity,
}

/// The sums the fit and its sigma are built from. Nothing else of the pairs
/// is kept.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Sums {
    pairs: u32,
    /// The pairs as independent ones: each counts for the fraction of a
    /// correlation time it covers.
    independent: F,
    /// `Σ w α βᵀ`: Wahba's attitude profile matrix, for the first guess.
    profile: Mat3,
    /// The normal matrix `Σ Hᵀ W H`, by blocks of the four groups: the upper
    /// triangle, row by row.
    normal: [Mat3; BLOCKS],
    /// `Σ w α_l ΔJ` and `Σ w α_l ΔQ`, for each axis `l` of `α`: with these,
    /// the right-hand side at any rotation.
    gyro_alpha: [Mat3; 3],
    accel_alpha: [Mat3; 3],
    /// `Σ w α`.
    alpha: Vec3,
    /// Per group, the parts of the right-hand side that need no rotation.
    rest: [Vec3; GROUPS],
    /// The vertical `u` in `b₀` that every pair's weight is taken along,
    /// fixed at the first pair. Zero before.
    down: Vec3,
    /// Per group, `Σ δ p αᵀ`, with `p = Hᵀ u`, for the vertical's part of the
    /// right-hand side at any rotation.
    projected: [Mat3; GROUPS],
    /// `Σ w (|α|² + |β|²) + δ (u · β)²`, `Σ δ α αᵀ`, which is symmetric and
    /// kept as its six entries, and `Σ δ (u · β) α`, for the misfit at any
    /// rotation.
    squares: F,
    alpha_outer: Symmetric,
    alpha_down: Vec3,
}

impl Sums {
    const ZERO: Self = Self {
        pairs: 0,
        independent: 0.0,
        profile: Mat3::zeros(),
        normal: [Mat3::zeros(); BLOCKS],
        gyro_alpha: [Mat3::zeros(); 3],
        accel_alpha: [Mat3::zeros(); 3],
        alpha: Vec3::ZERO,
        rest: [Vec3::ZERO; GROUPS],
        down: Vec3::ZERO,
        projected: [Mat3::zeros(); GROUPS],
        squares: 0.0,
        alpha_outer: Symmetric::ZERO,
        alpha_down: Vec3::ZERO,
    };
}

/// A sum of `k v vᵀ`, by its upper triangle: `xx, yy, zz, xy, xz, yz`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Symmetric([F; 6]);

impl Symmetric {
    const ZERO: Self = Self([0.0; 6]);

    fn add(&mut self, v: Vec3, k: F) {
        let m = &mut self.0;
        m[0] += k * v.x * v.x;
        m[1] += k * v.y * v.y;
        m[2] += k * v.z * v.z;
        m[3] += k * v.x * v.y;
        m[4] += k * v.x * v.z;
        m[5] += k * v.y * v.z;
    }

    /// `vᵀ M v`.
    fn quadratic(&self, v: Vec3) -> F {
        let m = &self.0;
        m[0] * v.x * v.x
            + m[1] * v.y * v.y
            + m[2] * v.z * v.z
            + 2.0 * (m[3] * v.x * v.y + m[4] * v.x * v.z + m[5] * v.y * v.z)
    }
}

/// Where block `(i, j)`, `i ≤ j`, of the normal matrix is kept.
const fn block(i: usize, j: usize) -> usize {
    i * (2 * GROUPS - 1 - i) / 2 + j
}

/// The newest fix used.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) struct LastFix {
    /// The antenna, meters from the aligner's origin: the fix's own, or the
    /// one [`PositionCheck`] carried there from the fix before.
    pub(super) position: Vec3,
    pub(super) position_std: Vec3,
    pub(super) velocity: Vec3,
    pub(super) velocity_std: Vec3,
    /// The track at the fix's epoch.
    pub(super) track: Snapshot,
    /// `C(n₀ ← n)` there.
    pub(super) to_start: Quat,
    /// Where it was, for gravity.
    pub(super) geodetic: Lla,
}

impl LastFix {
    /// What [`PositionCheck`] needs of it.
    fn checked(&self) -> FixAt {
        FixAt {
            position: self.position,
            position_std: self.position_std,
            velocity: self.velocity,
            velocity_std: self.velocity_std,
            track: self.track,
        }
    }
}

/// The rotation, the biases, and how far to trust them.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) struct Solution {
    /// `C(n₀ ← b₀)`.
    pub(super) rotation: Quat,
    /// The attitude sigma about north, east and down, of the attitude handed
    /// over, in the navigation frame of the newest fix.
    pub(super) std: Vec3,
    /// How much worse the pairs fit than their sigmas promised, at least one.
    pub(super) inflation: F,
    /// The biases, in body axes, and their sigmas.
    pub(super) gyro_bias: Vec3,
    pub(super) gyro_bias_std: Vec3,
    pub(super) accel_bias: Vec3,
    pub(super) accel_bias_std: Vec3,
    /// The reference fix's velocity error, in `b₀`.
    reference: Vec3,
}

/// A fit under way: the newest pair is in the sums, and the rotation steps
/// toward its answer a few steps at a time.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Pending {
    /// Where the steps have reached, `None` before the first guess.
    rotation: Option<Quat>,
    /// Newton's steps taken.
    steps: usize,
    /// What the sigma needs, as of the fix: `C(n₀ ← n)` there, `Q`, and the
    /// track's time and path.
    to_start: Quat,
    drift: Mat3,
    t: F,
    path: F,
}

/// What one step of a fit under way did.
enum Progress {
    Stepped,
    /// The fit is over, with an answer or without.
    Done(Option<Solution>),
}

/// A converged fit, before its sigma is expressed.
struct Found {
    gyro_bias: Vec3,
    accel_bias: Vec3,
    /// The reference fix's velocity error, in `b₀`.
    reference: Vec3,
    misfit: F,
    known: Uncertainty,
}

/// What a fix did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum FixUse {
    /// It became the reference, or was folded into the fit.
    Used,
    /// It disagreed, and was left out.
    Rejected,
    /// It could not be used: no velocity, or outside the track's history.
    Ignored,
}

/// What [`Moving::decide`] concludes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Decision {
    Wait,
    Finish,
    /// Out of time without an acceptable attitude: start again.
    Expire,
}

/// The fit from a start in motion: a track in frozen frames, and sums.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) struct Moving {
    pub(super) track: Track<HISTORY>,
    sensitivity: Sensitivity,
    nav: Option<Nav>,
    sums: Sums,
    pub(super) solution: Option<Solution>,
    pending: Option<Pending>,
    rejections: u32,
    /// Track time at which the heading sigma last improved, and its best.
    improved_at: F,
    best: F,
    pub(super) last: Option<LastFix>,
    position_check: PositionCheck,
    /// A fix newer than the newest IMU sample.
    pub(super) held: Option<GnssFix>,
    /// Whether a fix has shown the vehicle moving.
    pub(super) moved: bool,
}

impl Moving {
    /// A fit whose frames freeze at `epoch`, the time of the sample that
    /// starts it. That sample's own interval is before the start.
    pub(super) fn new(epoch: GpsTime) -> Self {
        Self {
            track: Track::new(epoch),
            sensitivity: Sensitivity::ZERO,
            nav: None,
            sums: Sums::ZERO,
            solution: None,
            pending: None,
            rejections: 0,
            improved_at: 0.0,
            best: F::INFINITY,
            last: None,
            position_check: PositionCheck::default(),
            held: None,
            moved: false,
        }
    }

    /// Pairs in the fit.
    pub(super) fn pairs(&self) -> u32 {
        self.sums.pairs
    }

    /// Steps of a fit to take with an IMU sample of interval `dt`: at least
    /// one, and at most a whole fit.
    pub(super) fn budget(dt: F) -> usize {
        // Rounded, and saturating, NaN to zero, in the conversion.
        let steps = (dt / STEP_TIME + 0.5).floor() as usize;
        steps.clamp(1, STEPS + 1)
    }

    /// Integrate one IMU sample, raw: nothing is known to subtract.
    pub(super) fn step(&mut self, s: &ImuSample, lever_arm: Vec3) {
        // The same midpoint rotation the track takes.
        let half = Quat::from_rotation_vector(s.dtheta * 0.5);
        let middle = (self.track.q * half).to_dcm();
        let before = self.sensitivity.accel;
        let after = before + middle * s.dt;
        let force = (middle * s.dvel).skew();
        self.sensitivity.gyro += force.matmul(&((before + after) * 0.5));
        self.sensitivity.accel = after;
        let zero = Reference {
            gyro: Vec3::ZERO,
            accel: Vec3::ZERO,
            coriolis: Vec3::ZERO,
        };
        self.track.step(s, &zero, lever_arm);
    }

    /// How far the gyro bias of `solution` has turned the body frame since
    /// the start: the true attitude is the integrated one turned back by this,
    /// in `b₀`.
    pub(super) fn drift(&self, solution: &Solution) -> Vec3 {
        self.sensitivity.accel * solution.gyro_bias
    }

    /// Fold one fix into the fit. `position` is its antenna, meters from the
    /// aligner's origin.
    pub(super) fn use_fix(
        &mut self,
        fix: &GnssFix,
        position: Vec3,
        config: &AlignConfig,
    ) -> FixUse {
        let Some((velocity, velocity_std)) = usable_velocity(fix) else {
            return FixUse::Ignored;
        };
        let t = fix.time.seconds_since(self.track.epoch);
        if t <= 0.0 {
            return FixUse::Ignored;
        }
        let Some(at) = self.track.at(t) else {
            return FixUse::Ignored;
        };
        if velocity.x.hypot(velocity.y) > config.rest.speed_max {
            self.moved = true;
        }
        let geodetic = fix.position;
        let (lat, height) = (geodetic.lat, geodetic.height);
        let gravity = Wgs84::gravity_n(lat, height);
        let rate = Wgs84::omega_ie_n(lat) + Wgs84::omega_en_n(lat, height, velocity);
        let local = Wgs84::omega_ie_n(lat).cross(velocity) - gravity;
        let variance = velocity_std.squared();

        let Some(mut nav) = self.nav else {
            // The first: the reference every later fix is measured from.
            self.nav = Some(Nav {
                epoch: fix.time,
                to_start: Quat::IDENTITY,
                rate,
                term: local,
                integral: Vec3::ZERO,
                velocity,
                velocity_variance: variance,
                t: at.t,
                body: at.velocity,
                sensitivity: self.sensitivity,
            });
            self.remember(fix, position, velocity, velocity_std, at, Quat::IDENTITY);
            return FixUse::Used;
        };
        let dt = fix.time.seconds_since(nav.epoch);
        if dt <= 0.0 {
            return FixUse::Ignored;
        }
        // The navigation frame turns at `ω_in`, and the ground's side of the
        // pair is integrated in the frame it started in.
        let to_start = (nav.to_start * Quat::from_rotation_vector((nav.rate + rate) * (0.5 * dt)))
            .normalized();
        let term = to_start.rotate(local);
        nav.integral += (nav.term + term) * (0.5 * dt);
        nav.epoch = fix.time;
        nav.to_start = to_start;
        nav.rate = rate;
        nav.term = term;
        self.nav = Some(nav);

        let alpha = to_start.rotate(velocity) - nav.velocity + nav.integral;
        let beta = at.velocity - nav.body;
        let gyro = self.sensitivity.gyro - nav.sensitivity.gyro;
        let accel = self.sensitivity.accel - nav.sensitivity.accel;
        // The IMU's own noise in `β`: the accelerometer's random walk, the
        // gyro's, which tips gravity, and the gyro's scale error on the turns.
        let noise = &config.imu_noise;
        let since = at.t - nav.t;
        let horizontal_alpha = alpha.x.hypot(alpha.y);
        let tipped = gravity.norm() * noise.gyro_arw.amax();
        let inertial = noise.accel_vrw.amax().powi(2) * since
            + tipped * tipped * since.powi(3) / 3.0
            + (config.gyro_scale_prior.amax() * self.track.path * horizontal_alpha).powi(2);
        let crowded = (VELOCITY_CORRELATION / dt).max(1.0);
        let pair_variance = variance * crowded + Vec3::splat(inertial);

        // A rotation keeps lengths, so a pair whose lengths disagree is wrong
        // whatever the attitude: the one test there is before an attitude.
        // The length is mostly the vertical's, so it is judged by that axis's
        // sigma, with the biases at their priors. Written so that a NaN fails
        // it.
        let length = alpha.norm();
        if !(length > 0.0 && beta.norm() > 0.0) {
            return FixUse::Ignored;
        }
        let along = alpha * (1.0 / length);
        let biases = (frobenius(&gyro) * config.gyro_bias_prior.amax()).powi(2)
            + (frobenius(&accel) * config.accel_bias_prior.amax()).powi(2);
        let length_variance = along.squared().dot(pair_variance + nav.velocity_variance) + biases;
        if !((length - beta.norm()).abs() <= GROSS_ERROR * length_variance.sqrt()) {
            return FixUse::Ignored;
        }
        // Once there is an attitude, a pair that disagrees with it badly is
        // an outlier. Several in a row, and it is the fit that was wrong,
        // possibly from its reference: start again from the next fix.
        if self.sums.pairs >= MIN_HEADING_EPOCHS {
            if let Some(solution) = self.solution {
                let predicted = solution.rotation.rotate(
                    beta + gyro * solution.gyro_bias
                        - accel * solution.accel_bias
                        - solution.reference,
                );
                let residual = alpha - predicted;
                let angular = (length * solution.std.amax()).powi(2);
                let spread = pair_variance + nav.velocity_variance + Vec3::splat(angular);
                let normalized = residual.x * residual.x / spread.x
                    + residual.y * residual.y / spread.y
                    + residual.z * residual.z / spread.z;
                if !(normalized <= OUTLIER) {
                    self.rejections += 1;
                    if self.rejections >= MAX_HEADING_REJECTIONS {
                        self.restart();
                    }
                    return FixUse::Rejected;
                }
            }
        }
        self.rejections = 0;

        // Weights per axis: one horizontal, one vertical, the vertical taken
        // in `b₀` along the one direction every pair shares, so that the
        // weighted sum is one cost whatever the rotation. That direction is
        // the first pair's: gravity dominates `α`, so the vertical in `b₀`
        // lies within the angle `α` makes with it of `−β`, at most a few
        // degrees for any vehicle's acceleration. Off by `ε`, the weights let
        // a vertical velocity error into the horizontal at `ε` of its size.
        let w = 1.0 / pair_variance.x.max(pair_variance.y);
        let delta = 1.0 / pair_variance.z - w;
        let s = &mut self.sums;
        s.pairs += 1;
        s.independent += 1.0 / crowded;
        s.profile += outer(alpha, beta) * w;
        if s.down == Vec3::ZERO {
            s.down = beta * (-1.0 / beta.norm());
        }
        let down = s.down;
        let along = down.dot(beta);
        let columns = [
            beta.skew() * -1.0,
            gyro,
            accel * -1.0,
            Mat3::identity() * -1.0,
        ];
        let projected = [
            columns[0].transpose() * down,
            columns[1].transpose() * down,
            columns[2].transpose() * down,
            columns[3].transpose() * down,
        ];
        // The blocks are kept in the order these loops visit them.
        let mut blocks = s.normal.iter_mut();
        for i in 0..GROUPS {
            for j in i..GROUPS {
                if let Some(b) = blocks.next() {
                    *b += columns[i].transpose().matmul(&columns[j]) * w
                        + outer(projected[i], projected[j]) * delta;
                }
            }
            s.rest[i] -= projected[i] * (delta * along) + columns[i].transpose() * beta * w;
            s.projected[i] += outer(projected[i], alpha) * delta;
        }
        for (l, a) in alpha.to_array().into_iter().enumerate() {
            s.gyro_alpha[l] += gyro * (w * a);
            s.accel_alpha[l] += accel * (w * a);
        }
        s.alpha += alpha * w;
        s.squares += w * (alpha.dot(alpha) + beta.dot(beta)) + delta * along * along;
        s.alpha_outer.add(alpha, delta);
        s.alpha_down += alpha * (delta * along);

        // The steps come later, a few with each IMU sample, so that no one
        // call takes them all. What the sigma needs of the track is taken
        // now, so that the answer is this fix's whenever the steps finish.
        let rotation = match (self.pending, self.solution) {
            (Some(under_way), _) => under_way.rotation,
            (None, Some(previous)) => Some(previous.rotation),
            (None, None) => None,
        };
        self.pending = Some(Pending {
            rotation,
            steps: 0,
            to_start,
            drift: self.sensitivity.accel,
            t: self.track.t,
            path: self.track.path,
        });
        self.remember(fix, position, velocity, velocity_std, at, to_start);
        FixUse::Used
    }

    /// Take up to `budget` steps of the fit under way, if one is. Returns
    /// whether any were taken.
    ///
    /// The steps run inside [`Aligner::add_imu`](super::Aligner::add_imu),
    /// so this and the step's parts are out of line: inlined, their buffers
    /// are laid out side by side in one frame rather than over one another,
    /// and that frame sits beneath the step. The bare-metal harness's
    /// `PEAK_ALIGN` measures what this saves.
    #[inline(never)]
    pub(super) fn work(&mut self, config: &AlignConfig, budget: usize) -> bool {
        let mut worked = false;
        for _ in 0..budget {
            let Some(mut pending) = self.pending else {
                break;
            };
            worked = true;
            match self.advance(&mut pending, config) {
                Progress::Stepped => self.pending = Some(pending),
                Progress::Done(solution) => {
                    self.pending = None;
                    self.solution = solution;
                    if let Some(solution) = solution {
                        if solution.std.z < self.best {
                            self.best = solution.std.z;
                            self.improved_at = pending.t;
                        }
                    }
                }
            }
        }
        worked
    }

    /// Drop the fit, to start again from the next fix.
    fn restart(&mut self) {
        self.nav = None;
        self.sums = Sums::ZERO;
        self.solution = None;
        self.pending = None;
        self.rejections = 0;
        self.best = F::INFINITY;
        self.improved_at = self.track.t;
    }

    fn remember(
        &mut self,
        fix: &GnssFix,
        position: Vec3,
        velocity: Vec3,
        velocity_std: Vec3,
        at: Snapshot,
        to_start: Quat,
    ) {
        let now = FixAt {
            position,
            position_std: fix.position_std,
            velocity,
            velocity_std,
            track: at,
        };
        let (position, position_std) = match self.last {
            Some(before) => self.position_check.keep(&before.checked(), &now),
            None => {
                self.position_check.unchecked();
                (position, fix.position_std)
            }
        };
        self.last = Some(LastFix {
            position,
            position_std,
            velocity,
            velocity_std,
            track: at,
            to_start,
            geodetic: fix.position,
        });
    }

    /// The right-hand side `Σ Hᵀ W (Ĉᵀ α − β)` at the rotation `c`, by group.
    // Out of line, as `work` explains.
    #[inline(never)]
    fn gradient(&self, c: &Mat3) -> [Vec3; GROUPS] {
        let s = &self.sums;
        // `u · Ĉᵀ α = (Ĉ u) · α`.
        let up = *c * s.down;
        // `Σ w β × (Ĉᵀ α)`, from `Ĉᵀ Σ w α βᵀ`.
        let m = c.transpose().matmul(&s.profile);
        let torque = Vec3::new(
            m[(2, 1)] - m[(1, 2)],
            m[(0, 2)] - m[(2, 0)],
            m[(1, 0)] - m[(0, 1)],
        );
        let (mut gyro, mut accel) = (Vec3::ZERO, Vec3::ZERO);
        for l in 0..3 {
            let row = c.row(l);
            gyro += s.gyro_alpha[l].transpose() * row;
            accel += s.accel_alpha[l].transpose() * row;
        }
        [
            torque + s.rest[0] + s.projected[0] * up,
            gyro + s.rest[1] + s.projected[1] * up,
            s.rest[2] - accel + s.projected[2] * up,
            s.rest[3] - c.transpose() * s.alpha + s.projected[3] * up,
        ]
    }

    /// `−∂g/∂φ`, for the right-hand side `g` at the rotation `c` turned by
    /// `φ`, by group: exactly, from the same sums. At a perfect fit it is the
    /// normal matrix's first block column, but the biases make the pairs fit
    /// the rotation imperfectly until they are found, and only the exact
    /// derivative steps straight to the answer.
    // Out of line, as `work` explains.
    #[inline(never)]
    fn turning(&self, c: &Mat3) -> [Mat3; GROUPS] {
        let s = &self.sums;
        let m = c.transpose().matmul(&s.profile);
        // `Ĉ u` turns by `−Ĉ [u ×] φ`.
        let up = c.matmul(&s.down.skew());
        let (mut gyro, mut accel) = (Mat3::zeros(), Mat3::zeros());
        for l in 0..3 {
            let turn = c.row(l).skew();
            gyro += s.gyro_alpha[l].transpose().matmul(&turn);
            accel += s.accel_alpha[l].transpose().matmul(&turn);
        }
        [
            Mat3::identity() * m.trace() - m + s.projected[0].matmul(&up),
            s.projected[1].matmul(&up) - gyro,
            accel + s.projected[2].matmul(&up),
            (c.transpose() * s.alpha).skew() + s.projected[3].matmul(&up),
        ]
    }

    /// The normal matrix with the priors, at the rotation `c`, which the
    /// reference fix's prior needs to be turned into `b₀`: the biases' block
    /// `N_bb`, with no room spent on the whole. The rest is the rotation's row
    /// of blocks, which no prior touches.
    // Out of line, as `work` explains.
    #[inline(never)]
    fn system(&self, c: &Mat3, config: &AlignConfig, reference: Vec3) -> Matrix<BIASES, BIASES> {
        let mut biases = Matrix::<BIASES, BIASES>::zeros();
        // The blocks after the rotation's row, in the order they are kept.
        let mut blocks = self.sums.normal.iter().skip(GROUPS);
        for g in 0..3 {
            for h in g..3 {
                let Some(b) = blocks.next() else { break };
                for r in 0..3 {
                    for k in 0..3 {
                        biases.data[3 * g + r][3 * h + k] = b.data[r][k];
                        biases.data[3 * h + k][3 * g + r] = b.data[r][k];
                    }
                }
            }
        }
        let gyro = config.gyro_bias_prior.squared();
        let accel = config.accel_bias_prior.squared();
        let inverse =
            Mat3::from_diagonal(&[1.0 / reference.x, 1.0 / reference.y, 1.0 / reference.z]);
        let information = c.transpose().matmul(&inverse).matmul(c);
        for r in 0..3 {
            biases.data[r][r] += 1.0 / gyro[r];
            biases.data[3 + r][3 + r] += 1.0 / accel[r];
            for k in 0..3 {
                biases.data[6 + r][6 + k] += information.data[r][k];
            }
        }
        biases
    }

    /// One step of the fit under way: the first guess, or one of Newton's.
    /// The first guess is the previous answer, which the newest pair moves
    /// only a little, or else the q-method's, which knows nothing of the
    /// biases.
    fn advance(&self, pending: &mut Pending, config: &AlignConfig) -> Progress {
        let s = &self.sums;
        let Some(nav) = self.nav.filter(|_| s.pairs >= 2) else {
            return Progress::Done(None);
        };
        let Some(rotation) = pending.rotation else {
            return match davenport(&s.profile) {
                Some(guess) => {
                    pending.rotation = Some(guess);
                    Progress::Stepped
                }
                None => Progress::Done(None),
            };
        };
        pending.steps += 1;
        match self.newton(rotation, config, nav.velocity_variance) {
            Some((next, Some(found))) => {
                Progress::Done(self.conclude(next, &found, pending, config))
            }
            Some((next, None)) if pending.steps < STEPS => {
                pending.rotation = Some(next);
                Progress::Stepped
            }
            // An answer the steps never reach has no sigma worth the name.
            _ => Progress::Done(None),
        }
    }

    /// One of Newton's steps on the rotation, from `rotation`, with the
    /// biases solved out: the rotation it reaches, and the answer there if
    /// the step was too small to matter. `reference` is the reference fix's
    /// velocity variance.
    // Out of line, as `work` explains.
    #[inline(never)]
    fn newton(
        &self,
        mut rotation: Quat,
        config: &AlignConfig,
        reference: Vec3,
    ) -> Option<(Quat, Option<Found>)> {
        let s = &self.sums;
        {
            let c = rotation.to_dcm();
            let mut normal = self.system(&c, config, reference);
            let mut gauss = s.normal[block(0, 0)];
            // Each unknown to unit scale: the biases and the rotation differ
            // by orders of magnitude.
            let mut scale = [0.0; UNKNOWNS];
            scale[..3].copy_from_slice(&gauss.diagonal().map(|d| 1.0 / d.sqrt()));
            scale[3..].copy_from_slice(&normal.diagonal().map(|d| 1.0 / d.sqrt()));
            for (r, row) in normal.data.iter_mut().enumerate() {
                for (k, x) in row.iter_mut().enumerate() {
                    *x *= scale[3 + r] * scale[3 + k];
                }
            }
            let biases = Cholesky::factor(normal)?;
            let gradient = self.gradient(&c);
            let turning = self.turning(&c);
            // A step on the rotation, with the biases, in which the pairs are
            // linear, solved out: `N_bb⁻¹` of the right-hand side, of how it
            // turns, and of the normal matrix's coupling of the two, which is
            // its rotation's row of blocks, one per bias group.
            let coupling = [
                &s.normal[block(0, 1)],
                &s.normal[block(0, 2)],
                &s.normal[block(0, 3)],
            ];
            let mut y = Matrix::<BIASES, 7>::zeros();
            for g in 0..3 {
                let along = gradient[1 + g].to_array();
                for i in 0..3 {
                    let d = scale[3 + 3 * g + i];
                    let row = &mut y.data[3 * g + i];
                    row[0] = along[i] * d;
                    for j in 0..3 {
                        row[1 + j] = turning[1 + g].data[i][j] * d;
                        row[4 + j] = coupling[g].data[j][i] * d;
                    }
                }
            }
            biases.solve_in_place(&mut y);
            let mut newton = turning[0];
            let mut torque = gradient[0].to_array();
            for (r, t) in torque.iter_mut().enumerate() {
                for g in 0..3 {
                    for i in 0..3 {
                        let n = coupling[g].data[r][i] * scale[3 + 3 * g + i];
                        let row = &y.data[3 * g + i];
                        *t -= n * row[0];
                        for j in 0..3 {
                            newton.data[r][j] -= n * row[1 + j];
                            gauss.data[r][j] -= n * row[4 + j];
                        }
                    }
                }
            }
            let torque = Vec3::from_array(torque);
            // Newton's step goes straight to the answer from near it, where
            // the pairs fit the rotation as well as the biases let them. From
            // far, it can as well head for a saddle or the worst rotation,
            // which the normal matrix's own step, always downhill, never does.
            let (hessian, column) = if positive(&newton) {
                (newton, 1)
            } else {
                (gauss, 4)
            };
            let step = solve3(&hessian, torque)?;
            let mut unknowns = [0.0; BIASES];
            for ((row, x), d) in y.data.iter().zip(&mut unknowns).zip(&scale[3..]) {
                let [a, b, c] = if column == 1 {
                    [row[1], row[2], row[3]]
                } else {
                    [row[4], row[5], row[6]]
                };
                *x = d * (row[0] - (a * step.x + b * step.y + c * step.z));
            }
            // The misfit at this rotation, less what the unknowns explain.
            let mut explained = gradient[0].dot(step);
            let [g1, g2, g3] = [gradient[1], gradient[2], gradient[3]];
            let along = [g1.x, g1.y, g1.z, g2.x, g2.y, g2.z, g3.x, g3.y, g3.z];
            for (g, x) in along.iter().zip(&unknowns) {
                explained += g * x;
            }
            let mut cross = 0.0;
            for i in 0..3 {
                cross += c.row(i).dot(s.profile.row(i));
            }
            let up = c * s.down;
            let vertical = s.alpha_outer.quadratic(up) - 2.0 * up.dot(s.alpha_down);
            let misfit = s.squares - 2.0 * cross + vertical - explained;
            let size = step.norm();
            let taken = if size > STEP_LIMIT {
                step * (STEP_LIMIT / size)
            } else {
                step
            };
            rotation = (rotation * Quat::from_rotation_vector(taken)).normalized();
            if !(size < CONVERGED) {
                return Some((rotation, None));
            }
            let known = uncertainty(&biases, &y, &gauss, &scale)?;
            let [g0, g1, g2, a0, a1, a2, r0, r1, r2] = unknowns;
            let found = Found {
                gyro_bias: Vec3::new(g0, g1, g2),
                accel_bias: Vec3::new(a0, a1, a2),
                reference: Vec3::new(r0, r1, r2),
                misfit,
                known,
            };
            Some((rotation, Some(found)))
        }
    }

    /// The solution from a fit converged at `rotation`, with the sigma of
    /// the attitude handed over, expressed in the navigation frame of the fix
    /// it is for.
    // Out of line, as `work` explains.
    #[inline(never)]
    fn conclude(
        &self,
        rotation: Quat,
        found: &Found,
        pending: &Pending,
        config: &AlignConfig,
    ) -> Option<Solution> {
        let s = &self.sums;
        let Found {
            gyro_bias,
            accel_bias,
            reference,
            misfit,
            ref known,
        } = *found;
        let freedom = 3.0 * s.independent - 3.0;
        let inflation = if s.pairs >= MIN_HEADING_EPOCHS && freedom > 0.0 {
            (misfit.max(0.0) / freedom).sqrt().max(1.0)
        } else {
            1.0
        };
        let diagonal = |d: Vec3| {
            Vec3::new(
                d.x.max(0.0).sqrt(),
                d.y.max(0.0).sqrt(),
                d.z.max(0.0).sqrt(),
            )
        };
        let Uncertainty {
            rotation: rotation_rotation,
            rotation_gyro,
            gyro: gyro_gyro,
            accel,
        } = *known;
        // The attitude now is turned back by `Q b_g`, so what is unknown of
        // the bias turns it too: `φ − Q δb_g`, in `b₀`.
        let q = pending.drift;
        let mut attitude = rotation_rotation
            - rotation_gyro.matmul(&q.transpose())
            - q.matmul(&rotation_gyro.transpose())
            + q.matmul(&gyro_gyro).matmul(&q.transpose());
        attitude = attitude * (inflation * inflation);
        // Angle random walk and the scale factor turn it too, in no particular
        // direction.
        let noise = &config.imu_noise;
        let scale_error = config.gyro_scale_prior.amax() * pending.path;
        let walk = noise.gyro_arw.amax().powi(2) * pending.t + scale_error * scale_error;
        attitude += Mat3::identity() * walk;
        // From `b₀` to `n₀`, and on to the navigation frame of the fix.
        let turn = (pending.to_start.conjugate() * rotation).to_dcm();
        let attitude = turn.matmul(&attitude).matmul(&turn.transpose());
        let std = diagonal(Vec3::from_array(attitude.diagonal()));
        if !std.is_finite() {
            return None;
        }
        Some(Solution {
            rotation,
            std,
            inflation,
            gyro_bias,
            gyro_bias_std: diagonal(Vec3::from_array(gyro_gyro.diagonal())) * inflation,
            accel_bias,
            accel_bias_std: diagonal(accel) * inflation,
            reference,
        })
    }

    /// Whether to finish, wait, or give up and start again.
    pub(super) fn decide(&self, config: &AlignConfig) -> Decision {
        // A fit under way finishes within a few samples, and its answer
        // replaces the one before.
        if self.pending.is_some() {
            return Decision::Wait;
        }
        let expired = self.track.t >= config.max_motion;
        let solution = self
            .solution
            .filter(|_| self.sums.pairs >= MIN_HEADING_EPOCHS && self.last.is_some());
        let settled = expired || self.track.t - self.improved_at >= HEADING_PATIENCE;
        match solution {
            Some(s) => {
                let tilt = s.std.x.max(s.std.y);
                let level = tilt <= config.heading_std_limit;
                let good = s.std.z <= config.heading_std_target;
                let good_enough = settled && s.std.z <= config.heading_std_limit;
                let bias = s.gyro_bias.norm().max(config.gyro_bias_prior.norm());
                let linear = bias * self.track.t <= MAX_BIAS_TURN;
                if linear && level && (good || good_enough) {
                    Decision::Finish
                } else if expired {
                    Decision::Expire
                } else {
                    Decision::Wait
                }
            }
            None if expired => Decision::Expire,
            None => Decision::Wait,
        }
    }
}

/// What is still unknown of the rotation and the biases the attitude and the
/// sigmas handed over need: blocks of the normal matrix's inverse.
struct Uncertainty {
    /// Of the rotation, in `b₀`.
    rotation: Mat3,
    /// Between the rotation and the gyro bias.
    rotation_gyro: Mat3,
    /// Of the gyro bias.
    gyro: Mat3,
    /// The accelerometer bias's variances.
    accel: Vec3,
}

/// The blocks of the inverse of the normal matrix `N` that [`Uncertainty`]
/// holds, from what a step already has: the biases' factor, `N_bb⁻¹ N_bφ` in
/// columns 4 to 6 of `y`, and the rotation's Schur complement `S`, all at the
/// scale of `scale`. Then `P_φφ = S⁻¹`, `P_bφ = −N_bb⁻¹ N_bφ S⁻¹` and
/// `P_bb = N_bb⁻¹ + N_bb⁻¹ N_bφ S⁻¹ N_φb N_bb⁻¹`, with no second factor of all
/// twelve unknowns on a small stack. `None` if `S` is not positive definite,
/// and so neither is `N`.
// Out of line, as `work` explains.
#[inline(never)]
fn uncertainty(
    biases: &Cholesky<BIASES>,
    y: &Matrix<BIASES, 7>,
    schur: &Mat3,
    scale: &[F; UNKNOWNS],
) -> Option<Uncertainty> {
    // At unit scale, as the factor is.
    let mut unit = *schur;
    for (r, row) in unit.data.iter_mut().enumerate() {
        for (k, x) in row.iter_mut().enumerate() {
            *x *= scale[r] * scale[k];
        }
    }
    let rotation = Cholesky::new(&unit)?.inverse();
    // How a bias's estimate leans on the rotation's, from its row of `y`.
    let lean = |row: &[F; 7]| Vec3::new(row[4] * scale[0], row[5] * scale[1], row[6] * scale[2]);
    let mut known = Uncertainty {
        rotation: Mat3::zeros(),
        rotation_gyro: Mat3::zeros(),
        gyro: Mat3::zeros(),
        accel: Vec3::ZERO,
    };
    let mut accel = [0.0; 3];
    for r in 0..3 {
        // A column of `N_bb⁻¹` at a time: the gyro's `r`, then the
        // accelerometer's.
        let mut gyro = Matrix::<BIASES, 1>::zeros();
        gyro.data[r][0] = 1.0;
        biases.solve_in_place(&mut gyro);
        let leaning = rotation * lean(&y.data[r]);
        let leans = leaning.to_array();
        for k in 0..3 {
            known.rotation.data[r][k] = rotation.data[r][k] * scale[r] * scale[k];
            known.rotation_gyro.data[k][r] = -leans[k] * scale[k] * scale[3 + r];
            known.gyro.data[r][k] =
                (gyro.data[k][0] + leaning.dot(lean(&y.data[k]))) * scale[3 + r] * scale[3 + k];
        }
        let a = 3 + r;
        let mut column = Matrix::<BIASES, 1>::zeros();
        column.data[a][0] = 1.0;
        biases.solve_in_place(&mut column);
        let row = lean(&y.data[a]);
        accel[r] = (column.data[a][0] + row.dot(rotation * row)) * scale[6 + r] * scale[6 + r];
    }
    known.accel = Vec3::from_array(accel);
    Some(known)
}

/// Whether `m`'s symmetric part is positive definite, by its leading minors.
fn positive(m: &Mat3) -> bool {
    let p = (*m + m.transpose()) * 0.5;
    let minor = p[(0, 0)] * p[(1, 1)] - p[(0, 1)] * p[(1, 0)];
    let determinant = p.row(0).dot(p.row(1).cross(p.row(2)));
    p[(0, 0)] > 0.0 && minor > 0.0 && determinant > 0.0
}

/// `m⁻¹ b`, from the adjugate, or `None` when `m` is singular.
fn solve3(m: &Mat3, b: Vec3) -> Option<Vec3> {
    let (r0, r1, r2) = (m.row(0), m.row(1), m.row(2));
    let (c0, c1, c2) = (r1.cross(r2), r2.cross(r0), r0.cross(r1));
    let x = (c0 * b.x + c1 * b.y + c2 * b.z) * (1.0 / r0.dot(c0));
    x.is_finite().then_some(x)
}

/// `a bᵀ`.
fn outer(a: Vec3, b: Vec3) -> Mat3 {
    Mat3::from_columns(a * b.x, a * b.y, a * b.z)
}

/// `M diag(v) Mᵀ`.
fn frobenius(m: &Mat3) -> F {
    m.data.iter().flatten().map(|x| x * x).sum::<F>().sqrt()
}

/// The rotation `C` that best takes each `β` to its `α`, from
/// `B = Σ w α βᵀ`: the eigenvector of Davenport's `K` with the largest
/// eigenvalue. `None` when `B` holds nothing usable.
fn davenport(b: &Mat3) -> Option<Quat> {
    let scale = b.amax();
    if !(scale > 0.0 && b.is_finite()) {
        return None;
    }
    let b = *b * (1.0 / scale);
    let sigma = b.trace();
    let z = [
        b[(1, 2)] - b[(2, 1)],
        b[(2, 0)] - b[(0, 2)],
        b[(0, 1)] - b[(1, 0)],
    ];
    let mut k = Matrix::<4, 4>::zeros();
    for i in 0..3 {
        for j in 0..3 {
            k.data[i][j] = b[(i, j)] + b[(j, i)];
        }
        k.data[i][i] -= sigma;
        k.data[i][3] = z[i];
        k.data[3][i] = z[i];
    }
    k.data[3][3] = sigma;
    let (values, vectors) = symmetric_eigen4(&k);
    let mut top = 0;
    for i in 1..4 {
        if values[i] > values[top] {
            top = i;
        }
    }
    // The eigenvector is `(q̄, q₄)` of the attitude matrix
    // `(q₄² − |q̄|²) I + 2 q̄ q̄ᵀ − 2 q₄ [q̄ ×]`, which is the Hamilton
    // quaternion `(q₄, −q̄)`.
    let v = |i: usize| vectors.data[i][top];
    let q = Quat::new(v(3), -v(0), -v(1), -v(2));
    q.is_finite().then(|| q.normalized())
}

/// Eigenvalues of a symmetric `4 × 4`, and the matching eigenvectors as
/// columns, by cyclic Jacobi rotations.
fn symmetric_eigen4(m: &Matrix<4, 4>) -> ([F; 4], Matrix<4, 4>) {
    let mut a = *m;
    let mut v = Matrix::<4, 4>::identity();
    for _ in 0..JACOBI_SWEEPS {
        let mut off = 0.0;
        let mut diagonal = 0.0;
        for (p, row) in a.data.iter().enumerate() {
            diagonal += row[p] * row[p];
            for x in &row[p + 1..] {
                off += x * x;
            }
        }
        if !(off > 1.0e-30 * diagonal) {
            break;
        }
        for p in 0..3 {
            for q in (p + 1)..4 {
                let apq = a.data[p][q];
                if apq == 0.0 {
                    continue;
                }
                let theta = (a.data[q][q] - a.data[p][p]) / (2.0 * apq);
                let sign = if theta < 0.0 { -1.0 } else { 1.0 };
                let t = sign / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in &mut a.data {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
                for k in 0..4 {
                    let (pk, qk) = (a.data[p][k], a.data[q][k]);
                    a.data[p][k] = c * pk - s * qk;
                    a.data[q][k] = s * pk + c * qk;
                }
                for row in &mut v.data {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
            }
        }
    }
    ([a.data[0][0], a.data[1][1], a.data[2][2], a.data[3][3]], v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_eigen_solver_diagonalizes_a_symmetric_matrix() {
        let mut m = Matrix::<4, 4>::zeros();
        let entries = [
            [4.0, 1.0, -2.0, 0.5],
            [1.0, 3.0, 0.25, -1.0],
            [-2.0, 0.25, -1.0, 2.0],
            [0.5, -1.0, 2.0, 0.0],
        ];
        m.data = entries;
        let (values, v) = symmetric_eigen4(&m);
        for j in 0..4 {
            for i in 0..4 {
                let mv: F = (0..4).map(|k| m.data[i][k] * v.data[k][j]).sum();
                assert!(
                    (mv - values[j] * v.data[i][j]).abs() < 1.0e-12,
                    "column {j}"
                );
            }
        }
        let error = v.transpose().matmul(&v) - Matrix::<4, 4>::identity();
        for row in &error.data {
            assert!(row.iter().all(|x| x.abs() < 1.0e-12));
        }
    }

    #[test]
    fn davenport_recovers_a_rotation_from_exact_pairs() {
        let truth = Quat::from_euler(0.3, -0.2, 2.5);
        let betas = [
            Vec3::new(0.1, -0.3, -9.8),
            Vec3::new(2.0, 0.5, -19.6),
            Vec3::new(-1.0, 3.0, -29.4),
        ];
        let mut b = Mat3::zeros();
        for beta in betas {
            b += outer(truth.rotate(beta), beta);
        }
        let q = davenport(&b).expect("a rotation");
        assert!(q.angle_to(truth) < 1.0e-9, "{}", q.angle_to(truth));
    }

    /// The blocks found with the biases solved out are those of the whole
    /// inverse, the second factor of all twelve unknowns that
    /// [`uncertainty`] saves.
    #[test]
    fn the_uncertainty_is_the_whole_inverse() {
        // Symmetric positive definite, its unknowns at scales apart by orders
        // of magnitude, as the rotation's and the biases' are.
        let mut g = Matrix::<UNKNOWNS, UNKNOWNS>::zeros();
        for (r, row) in g.data.iter_mut().enumerate() {
            for (k, x) in row.iter_mut().enumerate() {
                *x = ((r * 7 + k * 3) % 11) as F / 11.0 - 0.5;
            }
        }
        let mut n = g.transpose().matmul(&g) + Matrix::identity() * 0.5;
        let magnitude = |k: usize| (10.0 as F).powi((k % 4) as i32 * 2 - 3);
        for (r, row) in n.data.iter_mut().enumerate() {
            for (k, x) in row.iter_mut().enumerate() {
                *x *= magnitude(r) * magnitude(k);
            }
        }

        // As a step of the solver has them.
        let mut scale = [0.0; UNKNOWNS];
        for (k, d) in scale.iter_mut().enumerate() {
            *d = 1.0 / n.data[k][k].sqrt();
        }
        let mut biases = n.block::<BIASES, BIASES>(3, 3);
        for (r, row) in biases.data.iter_mut().enumerate() {
            for (k, x) in row.iter_mut().enumerate() {
                *x *= scale[3 + r] * scale[3 + k];
            }
        }
        let factor = Cholesky::factor(biases).expect("positive definite");
        let mut y = Matrix::<BIASES, 7>::zeros();
        for (r, row) in y.data.iter_mut().enumerate() {
            for j in 0..3 {
                row[4 + j] = n.data[3 + r][j] * scale[3 + r];
            }
        }
        factor.solve_in_place(&mut y);
        let mut schur: Mat3 = n.block(0, 0);
        for r in 0..3 {
            for (k, row) in y.data.iter().enumerate() {
                let coupling = n.data[r][3 + k] * scale[3 + k];
                for j in 0..3 {
                    schur.data[r][j] -= coupling * row[4 + j];
                }
            }
        }
        let known = uncertainty(&factor, &y, &schur, &scale).expect("positive definite");

        let whole = Cholesky::new(&n).expect("positive definite").inverse();
        let close = |found: F, r: usize, k: usize| {
            let size = (whole.data[r][r] * whole.data[k][k]).sqrt();
            assert!(
                (found - whole.data[r][k]).abs() <= 1.0e-9 * size,
                "({r}, {k}): {found} against {}",
                whole.data[r][k]
            );
        };
        for r in 0..3 {
            for k in 0..3 {
                close(known.rotation.data[r][k], r, k);
                close(known.rotation_gyro.data[r][k], r, 3 + k);
                close(known.gyro.data[r][k], 3 + r, 3 + k);
            }
            close(known.accel[r], 6 + r, 6 + r);
        }
    }

    #[test]
    fn davenport_refuses_nothing() {
        assert_eq!(davenport(&Mat3::zeros()), None);
        let mut b = Mat3::identity();
        b[(0, 0)] = F::NAN;
        assert_eq!(davenport(&b), None);
    }
}
