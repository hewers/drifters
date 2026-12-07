//! IMU noise from a part's datasheet, with presets for common parts.
//!
//! An engine wants [`ImuNoise`]: random walks, and the sigmas of biases and
//! scale factors that wander while it runs. A datasheet prints something
//! else: noise densities, the offset at turn-on, and how far offset and
//! sensitivity move with temperature. [`ImuDatasheet`] holds the second in
//! the units datasheets use, and [`ImuDatasheet::imu_noise`] turns it into
//! the first.
//!
//! ```
//! use drifters_core::align::AlignConfig;
//! use drifters_core::datasheet::ImuDatasheet;
//!
//! let part = ImuDatasheet::BMI088;
//! let noise = part.imu_noise(); // for the engine's options
//! let config: AlignConfig = part.align_config(); // for the aligner
//! assert_eq!(config.imu_noise, noise);
//! ```
//!
//! # Why the figures are inflated
//!
//! A datasheet is measured on a bench: a part at rest, at constant
//! temperature, with nothing shaking it. In a vehicle none of that holds, and
//! a filter given the bench figures believes itself more than it should.
//!
//! - **White noise** is multiplied by [`VIBRATION_FACTOR`]. Engine and road
//!   vibration, and the part's response to it, add noise the bench never saw.
//! - **Bias and scale-factor wander** come from temperature, not from the bias
//!   instability a datasheet may quote. That figure is the floor of the Allan
//!   deviation at constant temperature, an order of magnitude or more below
//!   what a few kelvin of warm-up does. The sigmas are each temperature
//!   coefficient times [`TEMPERATURE_SWING`].
//!
//! Both are allowances, not fits, and a start for a part in a car rather than
//! a calibration: a part with its own temperature control, or a vehicle that
//! shakes less or more, wants them changed, through
//! [`ImuDatasheet::imu_noise_with`]. What the repository's data can say about
//! them is narrow. comma2k19 was recorded by an LSM6DS3, and its 64 in-motion
//! alignments come out the same for any vibration factor from one to three,
//! because the aligner uses its own measured scatter where that is worse than
//! the figures. What the allowances do to an engine over a long drive is not
//! measured on these parts.
//!
//! The turn-on offsets go to the aligner, as its bias priors, by
//! [`ImuDatasheet::align_config`]. For the consumer parts they are large
//! enough that neither gyrocompassing nor a start in motion is possible, and
//! the aligner waits for a rest, measures the biases there, and takes heading
//! from the motion after it. That is what such a part needs: on comma2k19's raw
//! gyro, four degrees a second off, a start in motion is out of reach, and
//! the four drives that begin at rest align with honest sigmas.
//! `docs/testing.md` has the figures.
//!
//! # Where the presets come from
//!
//! Each is the typical column of the part's datasheet, at the revision named
//! on it, and the worse axis where the axes differ. Typical is not
//! guaranteed: a part on a given board can be worse.

use crate::F;
use crate::align::AlignConfig;
use crate::math::{DEG_TO_RAD, Vec3};
use crate::types::ImuNoise;

/// Standard gravity, m/s², the `g` of every datasheet.
const STANDARD_GRAVITY: F = 9.806_65;

/// How much a vehicle multiplies the datasheet's white noise.
pub const VIBRATION_FACTOR: F = 2.0;

/// The temperature change, kelvin, the bias and scale-factor sigmas allow.
pub const TEMPERATURE_SWING: F = 10.0;

/// What an IMU's datasheet says about its errors, in the units datasheets use.
///
/// `#[non_exhaustive]`: start from the preset nearest your part and assign
/// what differs.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
#[non_exhaustive]
pub struct ImuDatasheet {
    /// Gyro rate noise density, °/s/√Hz.
    pub gyro_noise_density: F,
    /// Accelerometer noise density, µg/√Hz.
    pub accel_noise_density: F,
    /// Gyro zero-rate offset at turn-on, °/s.
    pub gyro_offset: F,
    /// Accelerometer zero-g offset at turn-on, mg.
    pub accel_offset: F,
    /// Gyro zero-rate offset change with temperature, °/s per kelvin.
    pub gyro_offset_drift: F,
    /// Accelerometer zero-g offset change with temperature, mg per kelvin.
    pub accel_offset_drift: F,
    /// Gyro sensitivity change with temperature, % per kelvin.
    pub gyro_sensitivity_drift: F,
    /// Accelerometer sensitivity change with temperature, % per kelvin.
    pub accel_sensitivity_drift: F,
}

impl ImuDatasheet {
    /// STMicroelectronics LSM6DS3, DocID026899 Rev 10, table 3, in
    /// high-performance mode at ±4 g. The sensitivity changes are printed as
    /// ±1.5 % and ±1 % from 25 °C to the ends of −40 to +85 °C, taken here over
    /// the 60 K to the far end. The part in comma2k19's recordings.
    pub const LSM6DS3: Self = Self {
        gyro_noise_density: 0.007,
        accel_noise_density: 90.0,
        gyro_offset: 10.0,
        accel_offset: 40.0,
        gyro_offset_drift: 0.05,
        accel_offset_drift: 0.5,
        gyro_sensitivity_drift: 1.5 / 60.0,
        accel_sensitivity_drift: 1.0 / 60.0,
    };

    /// Bosch Sensortec BMI088, BST-BMI088-DS000-19 (revision 1.9), tables 4
    /// and 5, the accelerometer at ±3 g. Common on flight controllers.
    pub const BMI088: Self = Self {
        gyro_noise_density: 0.014,
        accel_noise_density: 190.0,
        gyro_offset: 1.0,
        accel_offset: 20.0,
        gyro_offset_drift: 0.015,
        accel_offset_drift: 0.2,
        gyro_sensitivity_drift: 0.03,
        accel_sensitivity_drift: 0.002,
    };

    /// TDK InvenSense ICM-42688-P, DS-000347 revision 1.2, tables 1 and 2.
    /// Common on flight controllers.
    pub const ICM_42688_P: Self = Self {
        gyro_noise_density: 0.0028,
        accel_noise_density: 70.0,
        gyro_offset: 0.5,
        accel_offset: 20.0,
        gyro_offset_drift: 0.005,
        accel_offset_drift: 0.15,
        gyro_sensitivity_drift: 0.005,
        accel_sensitivity_drift: 0.005,
    };

    /// Analog Devices ADIS16470, data sheet Rev. A, table 1. A calibrated,
    /// temperature-compensated module, so the datasheet gives what is left
    /// over −10 to +75 °C rather than coefficients: a 1σ bias error of
    /// 0.2 °/s and ±4 mg, and sensitivity errors of ±0.25 % and ±0.1 %. Each
    /// stands as the turn-on offset, and spread over the 85 K as the drift.
    /// The noise densities are the 10 to 40 Hz figures.
    pub const ADIS16470: Self = Self {
        gyro_noise_density: 0.008,
        accel_noise_density: 100.0,
        gyro_offset: 0.2,
        accel_offset: 4.0,
        gyro_offset_drift: 0.2 / 85.0,
        accel_offset_drift: 4.0 / 85.0,
        gyro_sensitivity_drift: 0.25 / 85.0,
        accel_sensitivity_drift: 0.1 / 85.0,
    };

    /// The engine's noise model for this part in a vehicle: white noise times
    /// [`VIBRATION_FACTOR`], drift over [`TEMPERATURE_SWING`].
    pub fn imu_noise(&self) -> ImuNoise {
        self.imu_noise_with(VIBRATION_FACTOR, TEMPERATURE_SWING)
    }

    /// The noise model with allowances of your own: `vibration` multiplies the
    /// noise densities, and the bias and scale-factor sigmas are what
    /// `temperature_swing` kelvin moves them by.
    pub fn imu_noise_with(&self, vibration: F, temperature_swing: F) -> ImuNoise {
        let g = 1.0e-3 * STANDARD_GRAVITY;
        // A density in unit/√Hz is a random walk in unit·√s.
        ImuNoise {
            gyro_arw: Vec3::splat(vibration * self.gyro_noise_density * DEG_TO_RAD),
            accel_vrw: Vec3::splat(vibration * self.accel_noise_density * 1.0e-3 * g),
            gyro_bias_std: Vec3::splat(temperature_swing * self.gyro_offset_drift * DEG_TO_RAD),
            accel_bias_std: Vec3::splat(temperature_swing * self.accel_offset_drift * g),
            gyro_scale_std: Vec3::splat(temperature_swing * self.gyro_sensitivity_drift * 0.01),
            accel_scale_std: Vec3::splat(temperature_swing * self.accel_sensitivity_drift * 0.01),
            correlation_time: 3600.0,
        }
    }

    /// An aligner configuration for this part: [`imu_noise`](Self::imu_noise),
    /// and the turn-on offsets as the bias priors.
    pub fn align_config(&self) -> AlignConfig {
        let mut config = AlignConfig::new(self.imu_noise());
        config.gyro_bias_prior = Vec3::splat(self.gyro_offset * DEG_TO_RAD);
        config.accel_bias_prior = Vec3::splat(self.accel_offset * 1.0e-3 * STANDARD_GRAVITY);
        config
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{DEG_PER_HOUR_TO_RAD_PER_SEC, PPM};

    const PRESETS: [ImuDatasheet; 4] = [
        ImuDatasheet::LSM6DS3,
        ImuDatasheet::BMI088,
        ImuDatasheet::ICM_42688_P,
        ImuDatasheet::ADIS16470,
    ];

    #[test]
    fn every_preset_gives_a_valid_noise_model_and_aligner() {
        for part in PRESETS {
            assert!(part.imu_noise().is_valid(), "{part:?}");
            assert_eq!(part.align_config().validate(), None, "{part:?}");
        }
    }

    #[test]
    fn the_units_convert_as_printed() {
        // 0.014 °/s/√Hz is 0.84 °/√h, and 190 µg/√Hz is 0.112 m/s/√h.
        let noise = ImuDatasheet::BMI088.imu_noise_with(1.0, 10.0);
        let per_root_hour = |x: F| x * 60.0;
        assert!((per_root_hour(noise.gyro_arw.x) / DEG_TO_RAD - 0.84).abs() < 1e-12);
        assert!((per_root_hour(noise.accel_vrw.x) - 0.111_8).abs() < 1e-4);
        // 0.015 °/s/K over 10 K is 540 °/h; 0.2 mg/K over 10 K is 2 mg.
        assert!((noise.gyro_bias_std.x / DEG_PER_HOUR_TO_RAD_PER_SEC - 540.0).abs() < 1e-9);
        assert!((noise.accel_bias_std.x - 2.0e-3 * STANDARD_GRAVITY).abs() < 1e-15);
        // 0.03 %/K over 10 K is 3,000 ppm.
        assert!((noise.gyro_scale_std.x / PPM - 3000.0).abs() < 1e-9);
    }

    #[test]
    fn the_allowances_scale_what_they_name_and_nothing_else() {
        let part = ImuDatasheet::ICM_42688_P;
        let base = part.imu_noise_with(1.0, 1.0);
        let shaken = part.imu_noise_with(3.0, 1.0);
        let warmed = part.imu_noise_with(1.0, 5.0);
        let ratio = |a: Vec3, b: Vec3| a.x / b.x;
        let close = |x: F, y: F| (x - y).abs() < 1e-12;
        assert!(close(ratio(shaken.gyro_arw, base.gyro_arw), 3.0));
        assert!(close(ratio(shaken.accel_vrw, base.accel_vrw), 3.0));
        assert_eq!(shaken.gyro_bias_std, base.gyro_bias_std);
        assert_eq!(shaken.accel_scale_std, base.accel_scale_std);
        assert!(close(ratio(warmed.gyro_bias_std, base.gyro_bias_std), 5.0));
        assert!(close(
            ratio(warmed.accel_scale_std, base.accel_scale_std),
            5.0
        ));
        assert_eq!(warmed.gyro_arw, base.gyro_arw);
        assert_eq!(warmed.accel_vrw, base.accel_vrw);
    }

    #[test]
    fn the_turn_on_offsets_become_the_aligner_priors() {
        let config = ImuDatasheet::LSM6DS3.align_config();
        assert!((config.gyro_bias_prior.x - 10.0 * DEG_TO_RAD).abs() < 1e-15);
        assert!((config.accel_bias_prior.z - 0.040 * STANDARD_GRAVITY).abs() < 1e-15);
        assert_eq!(config.imu_noise, ImuDatasheet::LSM6DS3.imu_noise());
    }
}
