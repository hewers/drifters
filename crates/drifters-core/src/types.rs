//! Sensor samples and navigation state shared across the whole stack.
//!
//! These mirror the KF-GINS types (`IMU`, `GNSS`, `PVA`, `ImuError`,
//! `ImuNoise`, `NavState`) so a reader coming from that codebase recognizes
//! them, with the units and frame of every field spelled out.

use crate::F;
use crate::frames::{Lla, Ned};
use crate::math::{Cholesky, Euler, Mat3, Quat, Vec3};
use crate::time::GpsTime;

/// One inertial measurement, in **incremental** form.
///
/// `dtheta` and `dvel` are the integrals of angular rate and specific force
/// over `dt` — what a coning/sculling-corrected IMU reports natively, and the
/// form the two-sample mechanization needs. Use [`ImuSample::from_rates`] if
/// your driver gives instantaneous rates instead.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct ImuSample {
    /// Timestamp at the **end** of the integration interval.
    pub time: GpsTime,
    /// Length of the integration interval, seconds.
    pub dt: F,
    /// Integrated angular increment about the body axes, radians.
    pub dtheta: Vec3,
    /// Integrated velocity increment along the body axes, m/s.
    pub dvel: Vec3,
}

impl ImuSample {
    /// Build from instantaneous rates by rectangular integration over `dt`.
    ///
    /// `gyro` is rad/s, `accel` is m/s² of specific force, both in the body
    /// frame. This discards the coning and sculling content of the interval, so
    /// prefer native increments when the sensor provides them.
    #[inline]
    pub fn from_rates(time: GpsTime, dt: F, gyro: Vec3, accel: Vec3) -> Self {
        Self {
            time,
            dt,
            dtheta: gyro * dt,
            dvel: accel * dt,
        }
    }

    /// Mean angular rate over the interval, rad/s.
    #[inline]
    pub fn gyro(&self) -> Vec3 {
        if self.dt > 0.0 {
            self.dtheta / self.dt
        } else {
            Vec3::ZERO
        }
    }

    /// Mean specific force over the interval, m/s².
    #[inline]
    pub fn accel(&self) -> Vec3 {
        if self.dt > 0.0 {
            self.dvel / self.dt
        } else {
            Vec3::ZERO
        }
    }

    /// Linearly interpolate the increments to `time`, splitting this sample.
    ///
    /// Returns `(before, after)` where `before` covers up to `time` and `after`
    /// covers the remainder. This is how a GNSS epoch that lands between two
    /// IMU samples is handled — the same trick as KF-GINS's `imuInterpolate`.
    /// If `time` lies outside the interval, the sample is returned unsplit.
    pub fn split_at(&self, time: GpsTime) -> (Option<ImuSample>, ImuSample) {
        let elapsed = time.seconds_since(self.time) + self.dt;
        if elapsed <= 0.0 || elapsed >= self.dt || self.dt <= 0.0 {
            return (None, *self);
        }
        let frac = elapsed / self.dt;
        let before = ImuSample {
            time,
            dt: elapsed,
            dtheta: self.dtheta * frac,
            dvel: self.dvel * frac,
        };
        let after = ImuSample {
            time: self.time,
            dt: self.dt - elapsed,
            dtheta: self.dtheta * (1.0 - frac),
            dvel: self.dvel * (1.0 - frac),
        };
        (Some(before), after)
    }

    /// True when every field is finite and `dt` is positive.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.dt > 0.0 && self.dt.is_finite() && self.dtheta.is_finite() && self.dvel.is_finite()
    }
}

/// True when `sigma` can serve as a one-sigma uncertainty: positive, and still
/// a positive finite number once squared into a variance.
///
/// The second half is not pedantry. `1e-170` is positive and squares to zero,
/// an infinitely confident measurement, and `1e155` is finite and squares to
/// infinity.
#[inline]
pub fn usable_sigma(sigma: F) -> bool {
    let variance = sigma * sigma;
    sigma > 0.0 && variance > 0.0 && variance.is_finite()
}

/// [`usable_sigma`] for all three components.
#[inline]
pub fn usable_sigmas(sigma: Vec3) -> bool {
    usable_sigma(sigma.x) && usable_sigma(sigma.y) && usable_sigma(sigma.z)
}

/// True when `v` has a direction: finite, not zero, and with a length that
/// survives being squared, so that it can be normalized.
#[inline]
pub fn has_direction(v: Vec3) -> bool {
    let squared = v.norm_squared();
    squared > 0.0 && squared.is_finite()
}

/// A GNSS position fix, the loosely-coupled measurement.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct GnssFix {
    /// Epoch of the fix.
    pub time: GpsTime,
    /// Antenna phase-center position, geodetic.
    pub position: Lla,
    /// One-sigma position uncertainty in the local NED frame, meters.
    pub position_std: Vec3,
    /// Ground velocity in NED, m/s, when the receiver provides it.
    pub velocity: Option<Ned>,
    /// One-sigma velocity uncertainty in NED, m/s.
    pub velocity_std: Vec3,
}

impl GnssFix {
    /// A position-only fix.
    #[inline]
    pub fn position_only(time: GpsTime, position: Lla, position_std: Vec3) -> Self {
        Self {
            time,
            position,
            position_std,
            velocity: None,
            velocity_std: Vec3::ZERO,
        }
    }

    /// True when the position is physically plausible, every position sigma
    /// is [usable](usable_sigma), and any velocity is finite.
    ///
    /// `velocity_std` is not part of this. A velocity without a usable sigma
    /// is left out of the update and the position is still taken.
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.position.is_valid()
            && usable_sigmas(self.position_std)
            && self.velocity.is_none_or(|v| v.to_vec3().is_finite())
    }
}

/// A position from an aid other than the GNSS receiver: a match against a
/// map or terrain, a lidar or camera localization, a UWB or beacon solution,
/// a surveyed point the vehicle passes.
///
/// Both engines take it through `apply_position`, and generic code through
/// [`Estimator::apply_position`](crate::estimator::Estimator::apply_position).
/// It is applied at the engine's current time, so a fix computed from an
/// earlier moment should be carried forward to now first, by the engine's
/// velocity over the delay, with what that adds to its covariance.
///
/// # What sets it apart from a GNSS fix
///
/// - **A full covariance.** A match along a straight road is tight across
///   the road and loose along it, and a diagonal sigma cannot say so.
/// - **Its own lever arm**, the body-frame point the aid locates, which need
///   not be the GNSS antenna.
/// - **Its own gate.** A wrong match is usually confidently wrong, so the
///   gate is on by default, and a fix turned away by it does not count toward
///   inflating the covariance: a matcher stuck on the wrong road would
///   otherwise widen the covariance until its fixes were let in.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PositionFix {
    /// Where the aid puts the point it locates, geodetic.
    pub position: Lla,
    /// The point the aid locates, in the body frame, from the IMU, meters.
    pub lever_arm: Vec3,
    /// The covariance's upper triangle, row by row: `nn ne nd ee ed dd`.
    ///
    /// Half a matrix, and the gate as a plain number, so that a fix is no
    /// larger than a [`GnssFix`]: the rewind layers hold their events in one
    /// ring, sized by the largest.
    covariance: [F; 6],
    /// Chi-squared threshold, infinite for none.
    gate: F,
}

impl PositionFix {
    /// The default gate, the 99.9th percentile of three degrees of freedom:
    /// a consistent fix is turned away once in a thousand.
    pub const DEFAULT_GATE: F = crate::estimator::chi_squared::P999[3];

    /// A fix of the IMU's own position, with `covariance` in the local NED
    /// frame in square meters, behind [`DEFAULT_GATE`](Self::DEFAULT_GATE).
    /// Only the symmetric part of `covariance` is kept.
    #[inline]
    pub fn new(position: Lla, covariance: Mat3) -> Self {
        let c = (covariance + covariance.transpose()) * 0.5;
        Self {
            position,
            lever_arm: Vec3::ZERO,
            covariance: [
                c[(0, 0)],
                c[(0, 1)],
                c[(0, 2)],
                c[(1, 1)],
                c[(1, 2)],
                c[(2, 2)],
            ],
            gate: Self::DEFAULT_GATE,
        }
    }

    /// A fix with independent one-sigma errors along north, east and down.
    #[inline]
    pub fn from_std(position: Lla, std: Vec3) -> Self {
        Self::new(position, std.squared().to_diag())
    }

    /// The same fix, of the point at `lever_arm` in the body frame.
    #[inline]
    pub fn with_lever_arm(mut self, lever_arm: Vec3) -> Self {
        self.lever_arm = lever_arm;
        self
    }

    /// The same fix behind `gate`, a chi-squared threshold on its normalized
    /// innovation squared, three degrees of freedom; `None` accepts every fix.
    #[inline]
    pub fn with_gate(mut self, gate: Option<F>) -> Self {
        self.gate = gate.unwrap_or(F::INFINITY);
        self
    }

    /// The covariance in the local NED frame, square meters, symmetric.
    #[inline]
    pub fn covariance(&self) -> Mat3 {
        let [nn, ne, nd, ee, ed, dd] = self.covariance;
        Mat3::from_rows([[nn, ne, nd], [ne, ee, ed], [nd, ed, dd]])
    }

    /// The gate, or `None` when every fix is accepted.
    #[inline]
    pub fn gate(&self) -> Option<F> {
        (self.gate != F::INFINITY).then_some(self.gate)
    }

    /// True when an engine can use the fix: a plausible position, a finite
    /// lever arm, a gate that is not NaN, and a finite, positive-definite
    /// covariance.
    ///
    /// An engine answers `Ok(false)` to a fix failing this and changes
    /// nothing. It says nothing about whether the fix will pass its gate.
    pub fn is_valid(&self) -> bool {
        let covariance = self.covariance();
        // What `usable_sigma` asks of a sigma, asked of its square.
        let variances = (0..3).all(|i| covariance[(i, i)] > 0.0 && covariance[(i, i)].is_finite());
        self.position.is_valid()
            && self.lever_arm.is_finite()
            && !self.gate.is_nan()
            && covariance.is_finite()
            && variances
            && Cholesky::new(&covariance).is_some()
    }
}

/// Attitude as a unit quaternion and a matching, read-only cached DCM.
///
/// The quaternion is authoritative; the DCM is cached because the
/// mechanization uses it several times per sample, and the Euler angles are
/// derived on demand for output. Build with [`Attitude::from_quat`] so the
/// three never fall out of sync.
///
/// With the `serde` feature it is written and read as the quaternion alone,
/// `{ "w": …, "x": …, "y": …, "z": … }`, and the DCM is rebuilt on reading. A
/// file that carried both could carry two that disagree. The cached rotation
/// cannot be edited independently:
///
/// ```compile_fail
/// use drifters_core::{types::Attitude, math::Quat};
/// let mut attitude = Attitude::default();
/// attitude.quat = Quat::from_euler(0.0, 0.0, 1.0);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(from = "Quat", into = "Quat"))]
pub struct Attitude {
    quat: Quat,
    dcm: crate::math::Mat3,
}

impl Default for Attitude {
    #[inline]
    fn default() -> Self {
        Self::from_quat(Quat::IDENTITY)
    }
}

impl From<Quat> for Attitude {
    /// [`Attitude::from_quat`]: normalized, with the DCM cached.
    #[inline]
    fn from(quat: Quat) -> Self {
        Self::from_quat(quat)
    }
}

impl From<Attitude> for Quat {
    #[inline]
    fn from(attitude: Attitude) -> Self {
        attitude.quat
    }
}

impl Attitude {
    /// `q_nb`, rotating body vectors into the navigation frame. To change
    /// the rotation, replace the whole attitude with [`Self::from_quat`].
    #[inline]
    pub const fn quat(&self) -> Quat {
        self.quat
    }

    /// `C_nb`, the cached direction cosine matrix for [`Self::quat`].
    #[inline]
    pub const fn dcm(&self) -> crate::math::Mat3 {
        self.dcm
    }

    /// Build from a quaternion, caching the DCM.
    #[inline]
    pub fn from_quat(quat: Quat) -> Self {
        let quat = quat.normalized();
        Self {
            dcm: quat.to_dcm(),
            quat,
        }
    }

    /// Build from roll, pitch, and yaw in radians.
    #[inline]
    pub fn from_euler(roll: F, pitch: F, yaw: F) -> Self {
        Self::from_quat(Quat::from_euler(roll, pitch, yaw))
    }

    /// Roll, pitch, and yaw in radians.
    #[inline]
    pub fn euler(&self) -> Euler {
        self.quat.to_euler()
    }

    /// Rotate the attitude by a small body-frame increment.
    #[inline]
    pub fn rotated_by_body(&self, dtheta: Vec3) -> Self {
        Self::from_quat(self.quat * Quat::from_rotation_vector(dtheta))
    }
}

/// Position, velocity, and attitude — the navigation solution proper.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct Pva {
    /// Geodetic position of the IMU reference point.
    pub position: Lla,
    /// Ground velocity in the NED navigation frame, m/s.
    pub velocity: Ned,
    /// Attitude `q_nb`.
    pub attitude: Attitude,
}

impl Pva {
    /// True when no component has gone non-finite.
    #[inline]
    pub fn is_finite(&self) -> bool {
        self.position.lat.is_finite()
            && self.position.lon.is_finite()
            && self.position.height.is_finite()
            && self.velocity.to_vec3().is_finite()
            && self.attitude.quat.is_finite()
    }
}

/// Estimated IMU deterministic errors.
///
/// The mechanization removes these from every raw sample:
/// `corrected = (raw − bias·dt) ⊘ (1 + scale)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct ImuError {
    /// Gyroscope bias, rad/s.
    pub gyro_bias: Vec3,
    /// Accelerometer bias, m/s².
    pub accel_bias: Vec3,
    /// Gyroscope scale-factor error, dimensionless (1e-6 is 1 ppm).
    pub gyro_scale: Vec3,
    /// Accelerometer scale-factor error, dimensionless.
    pub accel_scale: Vec3,
}

impl ImuError {
    /// All errors zero.
    pub const ZERO: Self = Self {
        gyro_bias: Vec3::ZERO,
        accel_bias: Vec3::ZERO,
        gyro_scale: Vec3::ZERO,
        accel_scale: Vec3::ZERO,
    };

    /// Remove these errors from an incremental sample.
    ///
    /// Scale factors are applied as a reciprocal, matching KF-GINS, so that
    /// `compensate` exactly inverts a forward error model that multiplies by
    /// `(1 + scale)`.
    pub fn compensate(&self, imu: &ImuSample) -> ImuSample {
        let gyro_gain = Vec3::splat(1.0) + self.gyro_scale;
        let accel_gain = Vec3::splat(1.0) + self.accel_scale;
        ImuSample {
            time: imu.time,
            dt: imu.dt,
            dtheta: (imu.dtheta - self.gyro_bias * imu.dt).component_div(gyro_gain),
            dvel: (imu.dvel - self.accel_bias * imu.dt).component_div(accel_gain),
        }
    }

    /// True when no component has gone non-finite.
    #[inline]
    pub fn is_finite(&self) -> bool {
        self.gyro_bias.is_finite()
            && self.accel_bias.is_finite()
            && self.gyro_scale.is_finite()
            && self.accel_scale.is_finite()
    }
}

/// Continuous-time IMU stochastic error parameters.
///
/// Biases and scale factors are modeled as first-order Gauss-Markov processes
/// with correlation time [`ImuNoise::correlation_time`]; the random walks are
/// white noise on rate and specific force.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct ImuNoise {
    /// Angle random walk, rad/√s.
    pub gyro_arw: Vec3,
    /// Velocity random walk, (m/s)/√s.
    pub accel_vrw: Vec3,
    /// Gyro bias process standard deviation, rad/s.
    pub gyro_bias_std: Vec3,
    /// Accelerometer bias process standard deviation, m/s².
    pub accel_bias_std: Vec3,
    /// Gyro scale-factor process standard deviation, dimensionless.
    pub gyro_scale_std: Vec3,
    /// Accelerometer scale-factor process standard deviation, dimensionless.
    pub accel_scale_std: Vec3,
    /// Gauss-Markov correlation time, seconds.
    pub correlation_time: F,
}

impl ImuNoise {
    /// True if each datasheet deviation is non-negative and finite and the
    /// corresponding white and Gauss–Markov driving densities are finite.
    pub fn is_valid(&self) -> bool {
        let gm = 2.0 / self.correlation_time;
        self.correlation_time.is_finite()
            && self.correlation_time > 0.0
            && [
                (self.gyro_arw, 1.0),
                (self.accel_vrw, 1.0),
                (self.gyro_bias_std, gm),
                (self.accel_bias_std, gm),
                (self.gyro_scale_std, gm),
                (self.accel_scale_std, gm),
            ]
            .iter()
            .all(|(s, factor)| {
                s.to_array()
                    .iter()
                    .all(|&v| v >= 0.0 && (v * v * factor).is_finite())
            })
    }
}

impl Default for ImuNoise {
    /// A tactical-grade MEMS default, roughly matching the KF-GINS demo
    /// dataset: 0.003 °/√h ARW, 0.03 m/s/√h VRW, 0.027 °/h bias instability,
    /// 15 mGal accel bias, 300 ppm scale factors, 1 h correlation time.
    fn default() -> Self {
        use crate::math::{DEG_PER_HOUR_TO_RAD_PER_SEC, DEG_TO_RAD, MGAL_TO_M_S2, PPM};
        // ARW is quoted per √hour; convert to per √second.
        let arw = 0.003 * DEG_TO_RAD / 60.0;
        let vrw = 0.03 / 60.0;
        Self {
            gyro_arw: Vec3::splat(arw),
            accel_vrw: Vec3::splat(vrw),
            gyro_bias_std: Vec3::splat(0.027 * DEG_PER_HOUR_TO_RAD_PER_SEC),
            accel_bias_std: Vec3::splat(15.0 * MGAL_TO_M_S2),
            gyro_scale_std: Vec3::splat(300.0 * PPM),
            accel_scale_std: Vec3::splat(300.0 * PPM),
            correlation_time: 3600.0,
        }
    }
}

/// A full navigation state: the PVA plus the estimated IMU errors.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
pub struct NavState {
    /// Epoch this state is valid at.
    pub time: GpsTime,
    /// Position, velocity, attitude.
    pub pva: Pva,
    /// Estimated IMU errors.
    pub imu_error: ImuError,
}

impl NavState {
    /// Shorthand for the geodetic position.
    #[inline]
    pub fn position(&self) -> Lla {
        self.pva.position
    }

    /// Shorthand for the NED velocity.
    #[inline]
    pub fn velocity(&self) -> Ned {
        self.pva.velocity
    }

    /// Shorthand for the Euler attitude in radians.
    #[inline]
    pub fn euler(&self) -> Euler {
        self.pva.attitude.euler()
    }

    /// Ground speed, m/s.
    #[inline]
    pub fn speed(&self) -> F {
        self.pva.velocity.norm()
    }

    /// True when nothing in the state has gone non-finite.
    pub fn is_finite(&self) -> bool {
        self.pva.is_finite() && self.imu_error.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn sample() -> ImuSample {
        ImuSample {
            time: GpsTime::from_tow(100.0),
            dt: 0.01,
            dtheta: Vec3::new(0.001, -0.002, 0.003),
            dvel: Vec3::new(0.05, 0.01, -0.098),
        }
    }

    #[test]
    fn rates_and_increments_are_consistent() {
        let s = sample();
        assert_relative_eq!(s.gyro().x, 0.1, epsilon = 1e-12);
        assert_relative_eq!(s.accel().z, -9.8, epsilon = 1e-12);
        let rebuilt = ImuSample::from_rates(s.time, s.dt, s.gyro(), s.accel());
        assert_relative_eq!(rebuilt.dtheta.x, s.dtheta.x, epsilon = 1e-15);
        assert_relative_eq!(rebuilt.dvel.z, s.dvel.z, epsilon = 1e-15);
    }

    #[test]
    fn zero_dt_does_not_divide_by_zero() {
        let s = ImuSample {
            dt: 0.0,
            ..sample()
        };
        assert_eq!(s.gyro(), Vec3::ZERO);
        assert_eq!(s.accel(), Vec3::ZERO);
        assert!(!s.is_valid());
    }

    #[test]
    fn split_preserves_the_total_increment() {
        let s = sample();
        // Split 40 % of the way through the interval.
        let t = s.time.add_seconds(-0.6 * s.dt);
        let (before, after) = s.split_at(t);
        let before = before.expect("split point is inside the interval");
        assert_relative_eq!(before.dt + after.dt, s.dt, epsilon = 1e-15);
        assert_relative_eq!(
            before.dtheta.x + after.dtheta.x,
            s.dtheta.x,
            epsilon = 1e-15
        );
        assert_relative_eq!(before.dvel.z + after.dvel.z, s.dvel.z, epsilon = 1e-15);
        assert_relative_eq!(before.dt, 0.4 * s.dt, epsilon = 1e-15);
    }

    #[test]
    fn split_outside_the_interval_is_a_no_op() {
        let s = sample();
        for t in [s.time.add_seconds(1.0), s.time.add_seconds(-1.0), s.time] {
            let (before, after) = s.split_at(t);
            assert!(before.is_none());
            assert_eq!(after, s);
        }
    }

    #[test]
    fn compensate_inverts_the_forward_error_model() {
        let truth = sample();
        let err = ImuError {
            gyro_bias: Vec3::new(1e-4, -2e-4, 3e-5),
            accel_bias: Vec3::new(0.01, -0.02, 0.005),
            gyro_scale: Vec3::new(1e-3, 2e-3, -5e-4),
            accel_scale: Vec3::new(-1e-3, 5e-4, 2e-3),
        };
        // Forward model: scale then add bias.
        let corrupted = ImuSample {
            dtheta: truth
                .dtheta
                .component_mul(Vec3::splat(1.0) + err.gyro_scale)
                + err.gyro_bias * truth.dt,
            dvel: truth.dvel.component_mul(Vec3::splat(1.0) + err.accel_scale)
                + err.accel_bias * truth.dt,
            ..truth
        };
        let recovered = err.compensate(&corrupted);
        for i in 0..3 {
            assert_relative_eq!(recovered.dtheta[i], truth.dtheta[i], epsilon = 1e-15);
            assert_relative_eq!(recovered.dvel[i], truth.dvel[i], epsilon = 1e-15);
        }
    }

    #[test]
    fn zero_error_compensation_is_the_identity() {
        let s = sample();
        let out = ImuError::ZERO.compensate(&s);
        assert_eq!(out, s);
    }

    #[test]
    fn attitude_keeps_quaternion_and_dcm_in_sync() {
        let a = Attitude::from_euler(0.1, -0.2, 1.3);
        let from_dcm = Quat::from_dcm(&a.dcm);
        assert!(from_dcm.angle_to(a.quat) < 1e-12);
        assert_relative_eq!(a.euler().yaw, 1.3, epsilon = 1e-12);
    }

    #[test]
    fn attitude_increment_composes_in_the_body_frame() {
        let a = Attitude::from_euler(0.0, 0.0, 0.0);
        let b = a.rotated_by_body(Vec3::new(0.0, 0.0, 0.1));
        assert_relative_eq!(b.euler().yaw, 0.1, epsilon = 1e-12);
    }

    #[test]
    fn default_imu_noise_has_sane_magnitudes() {
        let n = ImuNoise::default();
        // 0.003 °/√h ARW: 0.003 · (π/180) / √3600 = 8.727e-7 rad/√s.
        assert_relative_eq!(n.gyro_arw.x, 8.7266e-7, epsilon = 1e-11);
        // 0.03 m/s/√h is 5e-4 (m/s)/√s.
        assert_relative_eq!(n.accel_vrw.x, 5.0e-4, epsilon = 1e-9);
        assert_relative_eq!(n.correlation_time, 3600.0, epsilon = 1e-12);
    }

    #[test]
    fn gnss_validity_requires_positive_sigmas() {
        let t = GpsTime::from_tow(1.0);
        let p = Lla::from_degrees(30.0, 114.0, 20.0);
        assert!(GnssFix::position_only(t, p, Vec3::splat(2.0)).is_valid());
        assert!(!GnssFix::position_only(t, p, Vec3::new(2.0, 0.0, 2.0)).is_valid());
        assert!(!GnssFix::position_only(t, p, Vec3::splat(F::NAN)).is_valid());
    }

    #[test]
    fn nav_state_detects_divergence() {
        let mut s = NavState::default();
        assert!(s.is_finite());
        s.pva.position.lat = F::NAN;
        assert!(!s.is_finite());
    }

    #[test]
    fn a_sigma_is_usable_only_when_its_variance_is() {
        for good in [1e-100, 0.5, 1e100] {
            assert!(usable_sigma(good), "{good}");
        }
        // The last two are positive and finite, and square to 0 and infinity.
        for bad in [0.0, -1.0, F::NAN, F::INFINITY, 1e-200, 1e200] {
            assert!(!usable_sigma(bad), "{bad}");
        }
        assert!(usable_sigmas(Vec3::new(1.0, 2.0, 3.0)));
        assert!(!usable_sigmas(Vec3::new(1.0, 1e200, 3.0)));
    }

    #[test]
    fn a_fix_with_an_unusable_part_is_invalid() {
        let t = GpsTime::from_tow(1.0);
        let p = Lla::from_degrees(30.0, 114.0, 20.0);
        let fix = GnssFix::position_only(t, p, Vec3::splat(2.0));
        assert!(!GnssFix::position_only(t, p, Vec3::splat(1e200)).is_valid());
        assert!(!GnssFix::position_only(t, p, Vec3::splat(1e-200)).is_valid());
        let moving = GnssFix {
            velocity: Some(Ned::new(1.0, 2.0, 3.0)),
            ..fix
        };
        assert!(moving.is_valid());
        let nonsense = GnssFix {
            velocity: Some(Ned::new(1.0, F::NAN, 3.0)),
            ..fix
        };
        assert!(!nonsense.is_valid());
    }

    #[test]
    fn a_position_fix_needs_a_usable_covariance() {
        let p = Lla::from_degrees(30.0, 114.0, 20.0);
        let fix = PositionFix::from_std(p, Vec3::new(1.0, 4.0, 2.0));
        assert!(fix.is_valid());
        assert_eq!(fix.gate(), Some(PositionFix::DEFAULT_GATE));
        assert_eq!(fix.with_gate(None).gate(), None);
        assert_eq!(fix.lever_arm, Vec3::ZERO);
        assert_eq!(fix.covariance(), Vec3::new(1.0, 16.0, 4.0).to_diag());
        // No larger than a GNSS fix, which sizes the rewind layers' events.
        assert!(size_of::<PositionFix>() <= size_of::<GnssFix>());

        // Tight across a road running north-east, loose along it.
        let (along, across) = (25.0, 0.25);
        let mut road = Mat3::zeros();
        road[(0, 0)] = 0.5 * (along + across);
        road[(1, 1)] = 0.5 * (along + across);
        road[(0, 1)] = 0.5 * (along - across);
        road[(1, 0)] = 0.5 * (along - across);
        road[(2, 2)] = 1.0;
        assert!(PositionFix::new(p, road).is_valid());

        // Only the symmetric part counts: half of an off-diagonal pair on one
        // side is the same fix.
        let mut lopsided = road;
        lopsided[(0, 1)] = along - across;
        lopsided[(1, 0)] = 0.0;
        assert_eq!(PositionFix::new(p, lopsided).covariance(), road);

        // Correlated past positive definite.
        let mut flat = road;
        flat[(0, 1)] = 0.5 * (along + across);
        flat[(1, 0)] = flat[(0, 1)];
        assert!(!PositionFix::new(p, flat).is_valid());

        assert!(!PositionFix::from_std(p, Vec3::new(1.0, 0.0, 1.0)).is_valid());
        assert!(!PositionFix::from_std(p, Vec3::splat(1e200)).is_valid());
        assert!(!PositionFix::from_std(p, Vec3::splat(F::NAN)).is_valid());
        let nowhere = Lla { lat: 2.0, ..p };
        assert!(!PositionFix::from_std(nowhere, Vec3::splat(1.0)).is_valid());
        assert!(
            !fix.with_lever_arm(Vec3::new(0.0, F::INFINITY, 0.0))
                .is_valid()
        );
        assert!(!fix.with_gate(Some(F::NAN)).is_valid());
        assert!(fix.with_gate(None).is_valid());
    }

    #[test]
    fn nav_state_finiteness_covers_the_sensor_errors() {
        let mut s = NavState::default();
        s.imu_error.accel_scale.z = F::INFINITY;
        assert!(!s.is_finite());
    }
}
