//! Filter configuration.

use drifters_core::F;
use drifters_core::align::Alignment;
use drifters_core::correlated::{FixCorrelation, GnssOffset};
use drifters_core::frames::{Lla, Ned};
use drifters_core::math::{Euler, Vec3};
use drifters_core::mounting::VehicleMounting;
use drifters_core::types::{Attitude, ImuError, ImuNoise, Pva, usable_sigmas};

/// Everything the engine needs to start, mirroring KF-GINS's `GINSOptions`.
///
/// The initial standard deviations matter as much as the initial state: they
/// set the diagonal of `P` and therefore how quickly the first GNSS fixes are
/// allowed to pull the solution around. Setting them too small is the most
/// common way to make a correctly implemented filter behave badly.
///
/// `#[non_exhaustive]`, so a new setting is not a breaking change. Outside this
/// crate that rules out a struct literal, even one ending in
/// `..Default::default()`. Start from [`Default`], chain the `with_*` builders
/// for the settings almost every caller changes, and assign the rest:
///
/// ```
/// use drifters_core::frames::{Lla, Ned};
/// use drifters_core::math::{Euler, Vec3};
/// use drifters_eskf::{GinsEngine, GinsOptions};
///
/// let mut options = GinsOptions::default()
///     .with_initial_state(
///         Lla::from_degrees(30.44, 114.47, 20.0),
///         Ned::ZERO,
///         Euler::new(0.0, 0.0, 1.2),
///     )
///     .with_antenna_lever_arm(Vec3::new(0.14, -0.02, -1.10));
/// options.max_consecutive_rejections = 20;
/// let engine = GinsEngine::new(options).expect("valid configuration");
/// # let _ = engine;
/// ```
///
/// With the `serde` feature, a configuration file can give some of the fields
/// and leave the rest at their defaults. See `docs/adr/0010` for why the
/// settings types are non-exhaustive and the value types are not.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, deny_unknown_fields))]
pub struct GinsOptions {
    /// Initial position, velocity, and attitude.
    pub initial_state: Pva,
    /// Initial IMU error estimate. Usually zero unless a prior calibration
    /// is being carried over.
    pub initial_imu_error: ImuError,
    /// One-sigma initial position uncertainty, NED meters.
    pub initial_position_std: Vec3,
    /// One-sigma initial velocity uncertainty, NED m/s.
    pub initial_velocity_std: Vec3,
    /// One-sigma initial attitude uncertainty, radians about north, east, and down.
    pub initial_attitude_std: Vec3,
    /// One-sigma initial gyroscope bias uncertainty, rad/s.
    pub initial_gyro_bias_std: Vec3,
    /// One-sigma initial accelerometer bias uncertainty, m/s².
    pub initial_accel_bias_std: Vec3,
    /// One-sigma initial gyroscope scale-factor uncertainty.
    pub initial_gyro_scale_std: Vec3,
    /// One-sigma initial accelerometer scale-factor uncertainty.
    pub initial_accel_scale_std: Vec3,
    /// IMU stochastic error model.
    pub imu_noise: ImuNoise,
    /// GNSS antenna phase center in the body frame, meters (forward, right,
    /// down from the IMU reference point). This is the lever arm; getting its
    /// sign wrong shows up as a heading-dependent position bias.
    pub antenna_lever_arm: Vec3,
    /// How the IMU sits in the vehicle, for the aids that are about the vehicle
    /// rather than the sensor: non-holonomic constraints and wheel speed.
    ///
    /// Aligned by default. [`MountingEstimator`] finds it from a drive.
    ///
    /// [`MountingEstimator`]: drifters_core::mounting::MountingEstimator
    pub vehicle_mounting: VehicleMounting,
    /// Consecutive gate rejections tolerated before the covariance is inflated.
    ///
    /// A filter that rejects every measurement is not being robust, it is
    /// broken: its covariance has become confident and wrong, so it discards
    /// exactly the information that would fix it. This bounds how long that can
    /// go on. Any accepted measurement restarts the count, unless
    /// [`count_rejections_per_kind`](Self::count_rejections_per_kind) is set.
    /// Zero disables the recovery entirely.
    pub max_consecutive_rejections: u32,
    /// Count rejections separately for each
    /// [`Kind`](crate::measurement::Kind) of measurement.
    ///
    /// By default an accepted measurement of any kind restarts the count, so a
    /// wheel speed the gate accepts hides a non-holonomic constraint it refuses
    /// every time, and a filter whose heading has drifted can stay locked out of
    /// the measurement that would correct it. With this set, each kind has its
    /// own count and the constraint reaches the limit. Zero-rate updates are the
    /// exception, and are not counted at all: see
    /// [`GinsEngine::apply_zero_rate`](crate::GinsEngine::apply_zero_rate).
    ///
    /// It is off because the recovery assumes the refused measurement is right.
    /// If it is wrong, inflating the covariance lets it in. A non-holonomic
    /// constraint under a [`vehicle_mounting`](Self::vehicle_mounting) left
    /// aligned on a sensor that is not is the case that matters: in simulation,
    /// with the sensor about 4 degrees off, the error after a 60 s outage goes
    /// from 4.6 m to 100.9 m. Set it once the mounting is configured or
    /// estimated.
    pub count_rejections_per_kind: bool,
    /// Whether a zero-velocity update may correct attitude.
    ///
    /// Stationary, accelerometer bias, and tilt produce identical velocity
    /// signatures — `d(δv_N)/dt = δb_a,N + g·φ_E` — so a ZUPT observes only
    /// their sum. Letting it correct both makes the pair drift apart along the
    /// unobservable direction until the tilt's gravity mis-projection dominates
    /// the bias it was meant to absorb.
    ///
    /// Holding attitude sends the whole correction to the bias, which is the
    /// state that ZUPT can actually pin down. Defaults to `true`: measured over
    /// 120 s of stationary ZUPT-only aiding, holding keeps the run stable while
    /// the unheld filter diverges. Set `false` to restore the textbook optimal
    /// gain — appropriate when some other measurement is making attitude
    /// observable.
    ///
    /// See "Observability notes" in `docs/state-model.md`.
    pub zupt_holds_attitude: bool,
    /// Covariance scale factor applied when that limit is reached.
    ///
    /// 4.0 doubles every standard deviation, which is aggressive enough to
    /// re-admit measurements within a few cycles without discarding what the
    /// filter has learned about correlations.
    pub rejection_inflation: F,
    /// How the GNSS position error is correlated over time, or `None` to take
    /// each fix's error as independent of the last.
    ///
    /// A receiver's error is mostly a slowly varying offset, and an engine
    /// that takes it as white averages it and reports a position uncertainty
    /// smaller than its error. With this set, each fix is applied as its
    /// difference with the last one used, which takes from it only what is new.
    /// No state is added. See [`drifters_core::correlated`].
    ///
    /// Each fix's [`position_std`](drifters_core::types::GnssFix::position_std)
    /// is then the whole error, slow and white parts together, and the
    /// position uncertainty the engine reports stays near it rather than
    /// falling below it. Velocity fixes are applied as before.
    ///
    /// On comma2k19 this takes the position sigma the engine reports from a
    /// tenth of its error to about its error, and costs some accuracy, which
    /// docs/comma2k19.md measures.
    ///
    /// Off by default, which is how this engine always behaved.
    pub gnss_correlation: Option<FixCorrelation>,

    /// Estimate the GNSS position error as three states: a slowly varying
    /// offset, with each fix's
    /// [`position_std`](drifters_core::types::GnssFix::position_std) the white
    /// part alone. See [`drifters_core::correlated`].
    ///
    /// Needs the `gnss-offset` feature, which adds the states; without it,
    /// setting this is a [`ConfigError::GnssOffsetNotBuilt`]. A model of the
    /// same error, so it cannot be set together with
    /// [`gnss_correlation`](Self::gnss_correlation). Off by default. With the
    /// feature on and this off, the three states are there but nothing reaches
    /// them, and the engine behaves as it does without them.
    pub gnss_offset: Option<GnssOffset>,
}

impl Default for GinsOptions {
    fn default() -> Self {
        use drifters_core::math::{DEG_PER_HOUR_TO_RAD_PER_SEC, DEG_TO_RAD, MGAL_TO_M_S2, PPM};
        Self {
            initial_state: Pva::default(),
            initial_imu_error: ImuError::ZERO,
            initial_position_std: Vec3::splat(5.0),
            initial_velocity_std: Vec3::splat(0.5),
            initial_attitude_std: Vec3::new(0.5 * DEG_TO_RAD, 0.5 * DEG_TO_RAD, 5.0 * DEG_TO_RAD),
            initial_gyro_bias_std: Vec3::splat(50.0 * DEG_PER_HOUR_TO_RAD_PER_SEC),
            initial_accel_bias_std: Vec3::splat(2.5e4 * MGAL_TO_M_S2),
            initial_gyro_scale_std: Vec3::splat(1000.0 * PPM),
            initial_accel_scale_std: Vec3::splat(1000.0 * PPM),
            imu_noise: ImuNoise::default(),
            antenna_lever_arm: Vec3::ZERO,
            vehicle_mounting: VehicleMounting::ALIGNED,
            zupt_holds_attitude: true,
            max_consecutive_rejections: 10,
            count_rejections_per_kind: false,
            rejection_inflation: 4.0,
            gnss_correlation: None,
            gnss_offset: None,
        }
    }
}

impl GinsOptions {
    /// Set the initial position, velocity, and attitude in one call.
    ///
    /// `attitude` is roll, pitch, and yaw in radians.
    pub fn with_initial_state(mut self, position: Lla, velocity: Ned, attitude: Euler) -> Self {
        self.initial_state = Pva {
            position,
            velocity,
            attitude: Attitude::from_euler(attitude.roll, attitude.pitch, attitude.yaw),
        };
        self
    }

    /// Start from an initial alignment: its state, sensor errors, sigmas and
    /// lever arm replace whatever was set here before.
    ///
    /// The IMU noise model is not part of an alignment; set it with
    /// [`with_imu_noise`](Self::with_imu_noise). Give the engine the sample at
    /// [`Alignment::time`] first, so that integration starts from the instant
    /// the state describes.
    pub fn with_alignment(mut self, alignment: &Alignment) -> Self {
        self.initial_state = alignment.pva;
        self.initial_imu_error = alignment.imu_error;
        self.initial_position_std = alignment.position_std;
        self.initial_velocity_std = alignment.velocity_std;
        self.initial_attitude_std = alignment.attitude_std;
        self.initial_gyro_bias_std = alignment.gyro_bias_std;
        self.initial_accel_bias_std = alignment.accel_bias_std;
        self.initial_gyro_scale_std = alignment.gyro_scale_std;
        self.initial_accel_scale_std = alignment.accel_scale_std;
        self.antenna_lever_arm = alignment.antenna_lever_arm;
        self
    }

    /// Set the GNSS antenna lever arm in the body frame, meters.
    pub fn with_antenna_lever_arm(mut self, lever_arm: Vec3) -> Self {
        self.antenna_lever_arm = lever_arm;
        self
    }

    /// Set how the IMU sits in the vehicle.
    pub fn with_vehicle_mounting(mut self, mounting: VehicleMounting) -> Self {
        self.vehicle_mounting = mounting;
        self
    }

    /// Replace the IMU stochastic error model.
    pub fn with_imu_noise(mut self, imu_noise: ImuNoise) -> Self {
        self.imu_noise = imu_noise;
        self
    }

    /// Report the first configuration problem found, or `None` if usable.
    ///
    /// Checked once at construction rather than per sample: a zero correlation
    /// time or a negative sigma would otherwise surface as a `NaN` covariance
    /// thousands of samples later, with nothing left to point at the cause.
    pub fn validate(&self) -> Option<ConfigError> {
        if !self.initial_state.position.is_valid() {
            return Some(ConfigError::InvalidInitialPosition);
        }
        if !self.initial_state.is_finite() || !self.initial_imu_error.is_finite() {
            return Some(ConfigError::NonFiniteInitialState);
        }
        if [
            self.initial_imu_error.gyro_scale,
            self.initial_imu_error.accel_scale,
        ]
        .iter()
        .any(|s| s.to_array().contains(&-1.0))
        {
            return Some(ConfigError::SingularScaleFactor);
        }
        if self.imu_noise.correlation_time <= 0.0 || !self.imu_noise.correlation_time.is_finite() {
            return Some(ConfigError::NonPositiveCorrelationTime);
        }
        let sigmas = [
            self.initial_position_std,
            self.initial_velocity_std,
            self.initial_attitude_std,
            self.initial_gyro_bias_std,
            self.initial_accel_bias_std,
            self.initial_gyro_scale_std,
            self.initial_accel_scale_std,
        ];
        for s in sigmas {
            if !usable_sigmas(s) || s.squared().amax() > drifters_core::estimator::MAX_VARIANCE {
                return Some(ConfigError::NonPositiveInitialStd);
            }
            #[cfg(feature = "f32-covariance")]
            if s.squared().to_array().iter().any(|&v| v as f32 == 0.0) {
                return Some(ConfigError::NonPositiveInitialStd);
            }
        }
        if !self.imu_noise.is_valid() {
            return Some(ConfigError::NegativeProcessNoise);
        }
        if !self.antenna_lever_arm.is_finite() {
            return Some(ConfigError::InvalidLeverArm);
        }
        if !self.vehicle_mounting.is_valid() {
            return Some(ConfigError::InvalidMounting);
        }
        // `is_finite` carries the NaN case, so the comparison can stay direct.
        if !self.rejection_inflation.is_finite() || self.rejection_inflation < 1.0 {
            return Some(ConfigError::InvalidInflation);
        }
        if self.gnss_correlation.is_some_and(|c| !c.is_valid()) {
            return Some(ConfigError::InvalidGnssCorrelation);
        }
        if let Some(offset) = self.gnss_offset {
            if !crate::state::ESTIMATES_GNSS_OFFSET {
                return Some(ConfigError::GnssOffsetNotBuilt);
            }
            // Its sigmas are the offset states' initial ones, so they meet the
            // same limits as the other initial sigmas.
            let variances = offset.std_ned().squared();
            let representable = !cfg!(feature = "f32-covariance")
                || variances.to_array().iter().all(|&v| v as f32 != 0.0);
            if !offset.is_valid()
                || variances.amax() > drifters_core::estimator::MAX_VARIANCE
                || !representable
            {
                return Some(ConfigError::InvalidGnssOffset);
            }
            if self.gnss_correlation.is_some() {
                return Some(ConfigError::GnssOffsetWithCorrelation);
            }
        }
        None
    }
}

/// Why a [`GinsOptions`] cannot be used.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// The initial geodetic position is out of range or not finite.
    InvalidInitialPosition,
    /// The initial velocity, attitude, or IMU calibration is not finite.
    NonFiniteInitialState,
    /// Calibration would divide by `1 + scale = 0`.
    SingularScaleFactor,
    /// A Gauss-Markov correlation time must be strictly positive.
    NonPositiveCorrelationTime,
    /// Initial standard deviations must be strictly positive: a zero makes the
    /// covariance singular and the first update undefined.
    NonPositiveInitialStd,
    /// Process noise densities must be non-negative.
    NegativeProcessNoise,
    /// The lever arm contains a non-finite component.
    InvalidLeverArm,
    /// Covariance inflation must be finite and at least 1.0 — a factor below
    /// one would shrink the covariance, making the deadlock it exists to break
    /// permanent.
    InvalidInflation,
    /// The vehicle mounting is not a unit rotation with a usable uncertainty.
    InvalidMounting,
    /// A GNSS error correlation needs a positive, finite time and a white share
    /// in `[0, 1)`.
    InvalidGnssCorrelation,
    /// A GNSS offset needs positive, finite sigmas and correlation times.
    InvalidGnssOffset,
    /// A GNSS offset was set on an engine built without the `gnss-offset`
    /// feature, which has no states for it.
    GnssOffsetNotBuilt,
    /// A GNSS offset and a GNSS error correlation are two models of the same
    /// error; set one.
    GnssOffsetWithCorrelation,
}

impl ConfigError {
    /// A short human-readable description.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::InvalidInitialPosition => "initial position is out of range or not finite",
            Self::NonFiniteInitialState => "initial state or IMU calibration is not finite",
            Self::SingularScaleFactor => "an IMU scale factor gives zero gain",
            Self::NonPositiveCorrelationTime => "Gauss-Markov correlation time must be > 0",
            Self::NonPositiveInitialStd => {
                "initial sigmas must yield positive, representable variances within the filter limit"
            }
            Self::NegativeProcessNoise => "process noise densities must be >= 0",
            Self::InvalidLeverArm => "antenna lever arm is not finite",
            Self::InvalidInflation => "rejection inflation must be finite and >= 1.0",
            Self::InvalidMounting => "vehicle mounting must be a unit rotation with sigma >= 0",
            Self::InvalidGnssCorrelation => {
                "GNSS correlation time must be > 0 and its white share in [0, 1)"
            }
            Self::InvalidGnssOffset => "GNSS offset sigmas and correlation times must be > 0",
            Self::GnssOffsetNotBuilt => "a GNSS offset needs the gnss-offset feature",
            Self::GnssOffsetWithCorrelation => {
                "a GNSS offset and a GNSS correlation model the same error: set one"
            }
        }
    }
}

impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl core::error::Error for ConfigError {}

/// Initial one-sigma values as a flat array in state order.
pub(crate) fn initial_std_vector(options: &GinsOptions) -> [F; crate::state::N_STATE] {
    let mut out = [0.0; crate::state::N_STATE];
    let blocks = [
        options.initial_position_std,
        options.initial_velocity_std,
        options.initial_attitude_std,
        options.initial_gyro_bias_std,
        options.initial_accel_bias_std,
        options.initial_gyro_scale_std,
        options.initial_accel_scale_std,
    ];
    // `take` rather than an index guard: the state vector is exactly
    // `N_STATE / 3` three-element blocks, and the scale factors are last, so
    // the reduced configuration simply stops before them.
    let imu_blocks = if crate::state::ESTIMATES_SCALE_FACTORS {
        7
    } else {
        5
    };
    for (b, block) in blocks.iter().take(imu_blocks).enumerate() {
        out[b * 3] = block.x;
        out[b * 3 + 1] = block.y;
        out[b * 3 + 2] = block.z;
    }
    // Unset, the offset states are reached by nothing and keep a unit sigma.
    #[cfg(feature = "gnss-offset")]
    {
        let std = options
            .gnss_offset
            .map_or(Vec3::splat(1.0), |o| o.std_ned());
        out[crate::state::GO_ID] = std.x;
        out[crate::state::GO_ID + 1] = std.y;
        out[crate::state::GO_ID + 2] = std.z;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_configuration_is_valid() {
        assert_eq!(GinsOptions::default().validate(), None);
    }

    #[test]
    fn zero_initial_sigma_is_rejected() {
        let o = GinsOptions {
            initial_position_std: Vec3::new(5.0, 0.0, 5.0),
            ..GinsOptions::default()
        };
        assert_eq!(o.validate(), Some(ConfigError::NonPositiveInitialStd));
    }

    #[test]
    fn zero_correlation_time_is_rejected() {
        let o = GinsOptions {
            imu_noise: ImuNoise {
                correlation_time: 0.0,
                ..ImuNoise::default()
            },
            ..GinsOptions::default()
        };
        assert_eq!(o.validate(), Some(ConfigError::NonPositiveCorrelationTime));
    }

    #[test]
    fn negative_process_noise_is_rejected() {
        let o = GinsOptions {
            imu_noise: ImuNoise {
                gyro_arw: Vec3::new(1e-6, -1.0, 1e-6),
                ..ImuNoise::default()
            },
            ..GinsOptions::default()
        };
        assert_eq!(o.validate(), Some(ConfigError::NegativeProcessNoise));
    }

    #[test]
    fn an_out_of_range_initial_position_is_rejected() {
        let o = GinsOptions::default().with_initial_state(
            Lla::from_degrees(120.0, 0.0, 0.0),
            Ned::ZERO,
            Euler::default(),
        );
        assert_eq!(o.validate(), Some(ConfigError::InvalidInitialPosition));
    }

    #[test]
    fn initial_std_vector_is_laid_out_in_state_order() {
        use crate::state::{BA_ID, BG_ID, P_ID, PHI_ID, V_ID};
        #[cfg(not(feature = "reduced-state"))]
        use crate::state::{SA_ID, SG_ID};
        // Each block gets a distinct sentinel so a transposed or off-by-three
        // layout shows up as a specific wrong number, not just a failure.
        let o = GinsOptions {
            initial_position_std: Vec3::new(1.0, 2.0, 3.0),
            initial_velocity_std: Vec3::splat(4.0),
            initial_attitude_std: Vec3::splat(5.0),
            initial_gyro_bias_std: Vec3::splat(6.0),
            initial_accel_bias_std: Vec3::splat(7.0),
            initial_gyro_scale_std: Vec3::splat(8.0),
            initial_accel_scale_std: Vec3::splat(9.0),
            ..GinsOptions::default()
        };
        let v = initial_std_vector(&o);
        assert_eq!(v[P_ID], 1.0);
        assert_eq!(v[P_ID + 2], 3.0);
        assert_eq!(v[V_ID], 4.0);
        assert_eq!(v[PHI_ID], 5.0);
        assert_eq!(v[BG_ID], 6.0);
        assert_eq!(v[BA_ID], 7.0);
        #[cfg(not(feature = "reduced-state"))]
        {
            assert_eq!(v[SG_ID], 8.0);
            assert_eq!(v[SA_ID], 9.0);
        }
    }

    #[test]
    fn builders_compose() {
        let o = GinsOptions::default()
            .with_initial_state(
                Lla::from_degrees(30.0, 114.0, 20.0),
                Ned::new(1.0, 0.0, 0.0),
                Euler::new(0.0, 0.0, 1.0),
            )
            .with_antenna_lever_arm(Vec3::new(0.1, -0.2, -1.0));
        assert_eq!(o.validate(), None);
        assert_eq!(o.antenna_lever_arm.z, -1.0);
        assert_eq!(o.initial_state.velocity.n, 1.0);
    }
}
