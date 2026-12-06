//! An ICM-42688-P on SPI, read with the [`icm426xx`] driver, feeding drifters.
//!
//! Three steps, each a type here, from the driver's readings to a navigation
//! state:
//!
//! - [`Feed`] turns each driver [`Sample`], a rate and a specific force with
//!   the sensor's own timestamp, into an [`ImuSample`]: increments over the
//!   interval since the previous sample, in drifters' body axes, on a clock
//!   that counts the sensor's ticks exactly.
//! - [`Pipeline`] aligns from those samples and GNSS fixes, describing the
//!   part by its datasheet through [`ImuDatasheet::ICM_42688_P`], then hands
//!   over to the engine.
//! - [`Navigator`] owns the driver and drains its FIFO into the pipeline.
//!
//! Nothing here depends on a particular microcontroller: the SPI device and
//! the delay are embedded-hal 1.0 traits, which every HAL implements.

#![no_std]
#![forbid(unsafe_code)]

use drifters_core::align::{AlignPhase, Aligner};
use drifters_core::datasheet::ImuDatasheet;
use drifters_core::estimator::FilterError;
use drifters_core::math::Vec3;
use drifters_core::time::GpsTime;
use drifters_core::types::{GnssFix, ImuSample, NavState};
use drifters_eskf::{ConfigError, GinsEngine, GinsOptions};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::SpiDevice;
use icm426xx::{Config, ICM42688, OutputDataRate, Ready, Sample, Timestamp};

/// The part, as its datasheet describes it.
pub const PART: ImuDatasheet = ImuDatasheet::ICM_42688_P;

/// One tick of the sensor's timestamp, in nanoseconds: the driver sets its
/// resolution to 16 µs.
const TICK_NANOS: i64 = 16_000;

/// A vector from the chip's axes to drifters' body axes.
///
/// The chip's axes are right-handed with z out of the top of the package.
/// drifters' body frame is forward, right, down. With the board face up and
/// the chip's x forward, the chip's y points left and its z up, so the body
/// frame is a half turn about x. A board mounted otherwise needs its own
/// rotation here, or the aligner's attitude is the board's, not the vehicle's.
pub fn to_body((x, y, z): (f32, f32, f32)) -> Vec3 {
    Vec3::new(f64::from(x), -f64::from(y), -f64::from(z))
}

/// Turns the driver's samples into drifters' increments.
///
/// The sensor's timestamp counts 16 µs ticks and wraps every 1.05 s. Each
/// sample's interval is the wrapped difference from the one before, so a
/// sample lost at the bus leaves a longer interval rather than a wrong time.
/// The clock is the sensor's own oscillator, anchored at [`Feed::new`]; on a
/// device, discipline it to GNSS time, from the receiver's pulse per second,
/// before trusting a fix's epoch against it.
#[derive(Clone, Copy, Debug)]
pub struct Feed {
    time: GpsTime,
    tick: Option<u16>,
}

impl Feed {
    /// A feed whose first sample is at `start`.
    pub fn new(start: GpsTime) -> Self {
        Self {
            time: start,
            tick: None,
        }
    }

    /// The increment since the previous sample. `None` for the first sample,
    /// which only starts the clock, and for a packet missing its rate, its
    /// specific force or its timestamp, which the driver can hand back.
    pub fn sample(&mut self, sample: &Sample) -> Option<ImuSample> {
        let Timestamp::OdrTimestamp(tick) = sample.timestamp else {
            return None;
        };
        let (Some(rate), Some(force)) = (sample.gyro, sample.accel) else {
            return None;
        };
        let previous = self.tick.replace(tick)?;
        let nanos = i64::from(tick.wrapping_sub(previous)) * TICK_NANOS;
        self.time = self.time.add_nanos(nanos);
        // The sensor filters to its output rate, so a sample stands for the
        // interval it ends.
        let dt = nanos as f64 * 1.0e-9;
        Some(ImuSample {
            time: self.time,
            dt,
            dtheta: to_body(rate) * dt,
            dvel: to_body(force) * dt,
        })
    }
}

/// What can go wrong after the sensor is up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// The engine refused the options the alignment gave it.
    Config(ConfigError),
    /// The engine refused a sample.
    Filter(FilterError),
}

/// From IMU samples and GNSS fixes to a navigation state: the aligner until
/// it has one, then the engine.
pub struct Pipeline {
    feed: Feed,
    aligner: Aligner,
    engine: Option<GinsEngine>,
}

impl Pipeline {
    /// A pipeline whose first sample is at `start`.
    pub fn new(start: GpsTime) -> Self {
        // The preset's configuration is valid; the crate's tests check it.
        let aligner = match Aligner::new(PART.align_config()) {
            Ok(aligner) => aligner,
            Err(_) => unreachable!("the preset's configuration is valid"),
        };
        Self {
            feed: Feed::new(start),
            aligner,
            engine: None,
        }
    }

    /// One driver sample.
    pub fn imu(&mut self, sample: &Sample) -> Result<(), Error> {
        let Some(sample) = self.feed.sample(sample) else {
            return Ok(());
        };
        if let Some(engine) = &mut self.engine {
            return engine.add_imu(sample).map(|_| ()).map_err(Error::Filter);
        }
        if self.aligner.add_imu(&sample) == AlignPhase::Aligned
            && let Some(alignment) = self.aligner.alignment()
        {
            let options = GinsOptions::default()
                .with_alignment(alignment)
                .with_imu_noise(PART.imu_noise());
            let mut engine = GinsEngine::new(options).map_err(Error::Config)?;
            // The sample the alignment's state is valid at starts the
            // engine's clock.
            engine.add_imu(sample).map_err(Error::Filter)?;
            self.engine = Some(engine);
        }
        Ok(())
    }

    /// One GNSS fix, queued before the sample whose interval holds its epoch.
    pub fn gnss(&mut self, fix: &GnssFix) {
        match &mut self.engine {
            Some(engine) => {
                // A fix the engine turns away is counted in its statistics.
                let _ = engine.add_gnss(*fix);
            }
            None => self.aligner.add_gnss(fix),
        }
    }

    /// The navigation state, once aligned.
    pub fn nav_state(&self) -> Option<NavState> {
        self.engine.as_ref().map(GinsEngine::nav_state)
    }

    /// The aligner's phase: `Aligned` once the engine runs.
    pub fn phase(&self) -> AlignPhase {
        self.aligner.phase()
    }
}

/// The driver and the pipeline it feeds.
pub struct Navigator<SPI> {
    imu: ICM42688<SPI, Ready>,
    pipeline: Pipeline,
}

/// What can go wrong with the sensor, or after it.
#[derive(Debug)]
pub enum NavigatorError<Bus> {
    /// From the driver: the bus, a wrong `WHO_AM_I`, or a FIFO overflow.
    Imu(icm426xx::Error<Bus>),
    /// From the pipeline.
    Pipeline(Error),
}

impl<SPI: SpiDevice> Navigator<SPI> {
    /// Bring the sensor up at 200 Hz, with timestamps that count rather than
    /// reset, and start the clock at `start`.
    pub fn new(
        spi: SPI,
        delay: impl DelayNs,
        start: GpsTime,
    ) -> Result<Self, NavigatorError<SPI::Error>> {
        let config = Config {
            rate: OutputDataRate::Hz200,
            timestamps_are_absolute: true,
            ..Config::default()
        };
        let imu = ICM42688::new(spi)
            .initialize(delay, config)
            .map_err(NavigatorError::Imu)?;
        Ok(Self {
            imu,
            pipeline: Pipeline::new(start),
        })
    }

    /// Drain the FIFO into the pipeline. Call it from the data-ready
    /// interrupt, or often enough that the FIFO cannot fill: at 200 Hz its
    /// 2 KiB of 20-byte packets last half a second.
    pub fn poll(&mut self) -> Result<(), NavigatorError<SPI::Error>> {
        while let Some((sample, more)) = self.imu.read_sample().map_err(NavigatorError::Imu)? {
            self.pipeline
                .imu(&sample)
                .map_err(NavigatorError::Pipeline)?;
            if !more {
                break;
            }
        }
        Ok(())
    }

    /// The pipeline, for GNSS fixes and the state.
    pub fn pipeline(&mut self) -> &mut Pipeline {
        &mut self.pipeline
    }
}
