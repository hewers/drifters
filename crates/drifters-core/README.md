# drifters-core

[![crates.io](https://img.shields.io/crates/v/drifters-core.svg)](https://crates.io/crates/drifters-core)
[![docs.rs](https://docs.rs/drifters-core/badge.svg)](https://docs.rs/drifters-core)

Core types for aided inertial navigation.

Part of [**drifters**](https://github.com/hewers/drifters), a `no_std` aided
inertial navigation library.

Fixed-size stack-allocated matrices with Cholesky, Hamilton quaternions, the
WGS-84 earth model, geodetic/ECEF/NED, and local Cartesian frames, GPS time as an
integer nanosecond count, and the sensor and state types the rest of the stack
shares. Also the `Estimator` trait the two engines implement, and that any other
engine can, with the pieces of driving a GNSS/INS filter that are common to
both: where a fix falls inside an IMU interval, what happened to it at ingest,
and the gate
thresholds. And `rewind`, which applies a GNSS fix after its epoch has passed
for any engine that can be snapshotted: both estimators' rewind layers are it.

```rust
use drifters_core::align::{AlignConfig, AlignPhase, Aligner, HeadingSource};
use drifters_core::prelude::*;

// A level IMU at rest in Wuhan, its forward axis 30° east of north. It senses
// the Earth's turn and the reaction to gravity, both in its own axes.
let here = Lla::from_degrees(30.53, 114.36, 25.0);
let facing = Quat::from_euler(0.0, 0.0, 30_f64.to_radians());
let dt = 0.005;
let at_rest = |t: f64| ImuSample {
    time: GpsTime::from_tow(t),
    dt,
    dtheta: facing.rotate_inverse(Wgs84::omega_ie_n(here.lat)) * dt,
    dvel: facing.rotate_inverse(-Wgs84::gravity_n(here.lat, here.height)) * dt,
};

// Describe the sensor, not the start: a tactical-grade IMU finds north
// without moving. One surveyed fix gives the position.
let mut aligner = Aligner::new(AlignConfig::new(ImuNoise::default())).unwrap();
aligner.add_gnss(&GnssFix::position_only(GpsTime::from_tow(0.0), here, Vec3::splat(0.02)));
let mut t = 0.0;
while aligner.add_imu(&at_rest(t)) != AlignPhase::Aligned {
    t += dt;
}

let alignment = aligner.alignment().unwrap();
let heading = alignment.pva.attitude.quat().to_euler().yaw.to_degrees();
let sigma = alignment.attitude_std.z.to_degrees();
assert_eq!(alignment.heading_source, HeadingSource::Gyrocompass);
assert!((heading - 30.0).abs() < 3.0 * sigma);
println!("heading {heading:.2}° ± {sigma:.2}° after {t:.0} s at rest");
```

The `Alignment` goes into either engine's options as its initial state and
sigmas, with `with_alignment`.

`#![no_std]`, allocation-free, `forbid(unsafe_code)`. One dependency, `libm`,
which keeps scalar math identical between a host test run and a Cortex-M
target.

## License

Zero-Clause BSD (`0BSD`, see `LICENSE`): use it for any purpose, with no
attribution required.
