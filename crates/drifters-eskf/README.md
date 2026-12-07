# drifters-eskf

[![crates.io](https://img.shields.io/crates/v/drifters-eskf.svg)](https://crates.io/crates/drifters-eskf)
[![docs.rs](https://docs.rs/drifters-eskf/badge.svg)](https://docs.rs/drifters-eskf)

An error-state Kalman filter for aided inertial navigation.

Part of [**drifters**](https://github.com/hewers/drifters), a `no_std` aided
inertial navigation library.

Strapdown mechanization with two-sample coning and sculling compensation, a
21-state error-state EKF over a `U D Uᵀ`-factored covariance, loosely- and
tightly-coupled GNSS, RTS smoothing, and auxiliary sensors: ZUPT, non-holonomic
constraints, odometer, barometric height, and magnetometer heading.

Sans-IO: push samples in, pull state out. It never allocates, blocks, reads a
clock or touches a file, so the same code runs inside an interrupt handler and
inside a replay harness. `GinsEngine` implements `drifters_core`'s `Estimator`
trait, the interface it shares with the equivariant filter's engine.

A GNSS fix reaches a device after the epoch it describes, by which time the IMU
stream has passed it. `RewindEngine` applies it anyway: it restores a snapshot
from before the epoch and replays the samples since, in a fixed-size ring, with
a result bit-identical to on-time delivery. The machinery is
`drifters_core::rewind`, which the equivariant filter's engine uses too.

```rust
use drifters_core::math::Euler;
use drifters_core::prelude::*;
use drifters_eskf::{GinsEngine, GinsOptions};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Start where the vehicle is: at rest, level, facing north.
    let here = Lla::from_degrees(30.53, 114.36, 25.0);
    let options = GinsOptions::default().with_initial_state(here, Ned::ZERO, Euler::default());
    let mut engine = GinsEngine::new(options)?;

    // What its IMU senses there: the Earth's turn and the reaction to gravity.
    let dt = 0.005;
    let at_rest = |t: f64| ImuSample {
        time: GpsTime::from_tow(t),
        dt,
        dtheta: Wgs84::omega_ie_n(here.lat) * dt,
        dvel: -Wgs84::gravity_n(here.lat, here.height) * dt,
    };

    // Push samples in, pull state out: no allocation, no threads, no clock.
    // The first sample starts the clock. A fix is queued before the sample
    // whose interval holds its epoch, and applied at that epoch.
    engine.add_imu(at_rest(0.0))?;
    for i in 1..=1000 {
        let t = f64::from(i) * dt;
        if i % 200 == 0 {
            let fix = GnssFix::position_only(GpsTime::from_tow(t - 0.002), here, Vec3::splat(0.5));
            assert_eq!(engine.add_gnss(fix), GnssQueued::Queued);
        }
        engine.add_imu(at_rest(t))?;
    }

    let speed = engine.nav_state().speed();
    let sigma = engine.pva_std().position;
    println!("{speed:.4} m/s, position σ {:.2} m north", sigma.x);
    Ok(())
}
```

Measured: 1.3 cm horizontal RMS over 57 minutes of real driving; 8.3 KiB peak
stack on Cortex-M4 in the 15-state configuration; the data path links no panic
machinery.

Features:

- `reduced-state` — drops the scale factors for a 15-state filter.
- `f32-covariance` — carries the covariance factors in single precision, which
  on a Cortex-M4F is the difference between the FPU and soft-float: 350
  thousand QEMU instructions per IMU sample against 1.60 million (21 states). On that core the
  default build is a poor fit for a 200 Hz IMU, and this one is the
  configuration to use. A Cortex-M7 built with `-C target-cpu=cortex-m7` runs
  `f64` on its double-precision FPU, and there this saves under 3 % of the
  instructions.
- `smoothing` — records what an RTS backward pass needs from the forward one.
- `gnss-offset` — three more states for the GNSS receiver's slowly varying
  position error, which `GinsOptions::gnss_offset` turns on. Each fix's sigma
  is then its white part alone. Unset, the states are inert.
- `defmt` — `defmt::Format` on every public type that implements `Debug`, for
  logging on target.
- `serde` — `Serialize` and `Deserialize` on `GinsOptions` and
  `StationarityConfig`, for configuration loaded on a host. A partial file
  takes the defaults for the rest; an unknown setting is an error.

The first two are not additive. Each changes what the filter computes, so
enabling one through feature unification changes results. The rest are
additive: `gnss-offset` changes nothing until its option is set, and the last
two change no arithmetic on target.

## Credit

The design follows [KF-GINS](https://github.com/i2Nav-WHU/KF-GINS) by the i2Nav
Group, Wuhan University: its architecture, its mechanization's structure, its
error-state order and index names, and the shape of its types and options.
KF-GINS is GPL-3.0; this crate is a separate implementation and contains none of
its source code. Cite X. Niu et al., "KF-GINS: an open-sourced software for
GNSS/INS integrated navigation," *GPS Solutions* 29(4), art. 202, 2025,
[doi:10.1007/s10291-025-01967-w](https://doi.org/10.1007/s10291-025-01967-w).

## License

Zero-Clause BSD (`0BSD`, see `LICENSE`): use it for any purpose, with no
attribution required.
