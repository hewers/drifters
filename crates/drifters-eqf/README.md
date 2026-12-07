# drifters-eqf

[![crates.io](https://img.shields.io/crates/v/drifters-eqf.svg)](https://crates.io/crates/drifters-eqf)
[![docs.rs](https://docs.rs/drifters-eqf/badge.svg)](https://docs.rs/drifters-eqf)

An equivariant filter for aided inertial navigation.

Part of [**drifters**](https://github.com/hewers/drifters), a `no_std` aided
inertial navigation library.

After Fornasier et al., *An Equivariant Approach to Robust State Estimation for
the ArduPilot Autopilot System* (ICRA 2024), on the theory of van Goor, Hamel
and Mahony (arXiv:2010.14666).

The filter linearizes at a fixed origin rather than at the moving estimate, so
its Jacobians do not depend on the current estimate being close. Six of its 21
states are spent on self-calibration: it recovers the GNSS antenna lever arm and
the magnetometer reference from a zero start.

Measured on 57 minutes of driving, it reaches 1.6 cm horizontal RMS with Earth
rotation compensated at the input, against the ESKF's 1.3 cm, and recovers a
lever arm of `[+0.162, −0.305]` m horizontally from a start that holds none —
2.6 cm longer than the configured `[+0.136, −0.301]`, which the ESKF's own
residuals in turns show is short by that much. Without that compensation it is
fifty-eight times worse: the published filter assumes a flat, non-rotating Earth, which a
tactical-grade IMU resolves. `FlatEarthVerdict::compensates_input` says which a
given gyroscope needs. [`docs/eqf.md`](https://github.com/hewers/drifters/blob/main/docs/eqf.md)
covers that and the six places the published derivation could not be followed
as printed.

`EqfEngine` is what an application drives: sans-IO, with a validated
configuration in physical units, GNSS fixes applied at their own epoch inside
the IMU interval, and gated updates. It implements `drifters_core`'s
`Estimator` trait, as the ESKF's engine does.

The covariance is dense `f64` by default. For a microcontroller whose FPU is
single precision, `EqfEngine::<Ud<f32>>::with_covariance(options)` holds it
factored as `U D Uᵀ` in `f32` instead: equal to the dense form to the third
decimal on every dataset in this repository, and 0.89 million instructions per
IMU sample on a Cortex-M4 against 4.51 million. A Cortex-M7 built with
`-C target-cpu=cortex-m7` has `f64` in hardware, and there the dense form takes
fewer instructions, 277 thousand against 334 thousand.

```rust
use drifters_core::math::Euler;
use drifters_core::prelude::*;
use drifters_eqf::{EqfEngine, EqfOptions};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Start where the vehicle is: at rest, level, facing north. A gyro that
    // can see the Earth turn wants it compensated at the input.
    let here = Lla::from_degrees(30.53, 114.36, 25.0);
    let options = EqfOptions::default()
        .with_initial_state(here, Ned::ZERO, Euler::default())
        .with_earth_compensation(true);
    let mut engine = EqfEngine::new(options)?;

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

    // At rest the antenna lever arm and the position cannot be told apart, so
    // the position σ keeps the lever arm's 1 m prior until the vehicle turns.
    let speed = engine.nav_state().speed();
    let sigma = engine.pva_std().position;
    let lever_arm = engine.lever_arm(); // estimated, not configured
    println!("{speed:.4} m/s, position σ {:.2} m north, lever arm {lever_arm:?}", sigma.x);
    Ok(())
}
```

Measured on Cortex-M4: 15.3 KiB peak stack, no panic machinery linked, and
4.5 million instructions per IMU sample. The last is the constraint. The
covariance is dense `f64` and that core's FPU is single precision, so on a
Cortex-M4F this engine cannot keep pace with an IMU at any usual rate; it
wants a host or a part with a double-precision FPU.

`EqfRewindEngine` applies a fix that arrives after its epoch — which on a
device is every fix — by restoring a snapshot from before the epoch and
replaying the samples and magnetometer readings since. The result is
bit-identical to on-time delivery. It is the same machinery the ESKF's
`RewindEngine` uses, from `drifters_core::rewind`.

`--features gnss-offset` adds three states for the GNSS receiver's slowly
varying position error, which `EqfOptions::gnss_offset` turns on: each fix's
sigma is then its white part alone, and position fixes go without GCU. It is
the ESKF's feature of the same name, and unset the states are inert.

`#![no_std]`, allocation-free, `forbid(unsafe_code)`.

## License

Zero-Clause BSD (`0BSD`, see `LICENSE`): use it for any purpose, with no
attribution required.
