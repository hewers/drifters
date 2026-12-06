# A real IMU driver → drifters

An ICM-42688-P on SPI, read with [`icm426xx`](https://crates.io/crates/icm426xx),
an embedded-hal 1.0 driver from crates.io, and fed to the ESKF. The other two
firmware examples simulate their sensors; this one shows what sits between a
real driver and the engine, and nothing else.

```text
icm426xx::Sample   rad/s and m/s² in the chip's axes, a 16 µs tick count
      │  Feed      increments over each interval, in forward-right-down axes,
      ▼            on a clock that counts the sensor's ticks exactly
ImuSample
      │  Pipeline  the aligner, told the part by ImuDatasheet::ICM_42688_P,
      ▼            then the engine, with the preset's noise
NavState
```

`Navigator` owns the driver and drains its FIFO into the pipeline. It is
generic over embedded-hal's `SpiDevice` and `DelayNs`, so any HAL's SPI and
delay drive it; the board, its pins and its interrupts are not here.

## Running it

```bash
cd examples/icm42688-imu && cargo test --release -- --nocapture
```

The tests run on the host, from the driver's `Sample` onward: everything but
the SPI bus. One converts the chip's axes, another counts the clock across the
timestamp's wrap, and the third simulates fifteen seconds at rest and a
pull-away north, with a gyro bias inside the part's typical offset and an
accelerometer offset, through the aligner into the engine:

```text
handed over at 19.0 s; at 35.0 s: position 0.07 m, velocity 0.006 m/s, heading -0.01 deg
```

For the microcontroller it is built, not run:

```bash
cargo build --release --target thumbv7em-none-eabihf
```

CI does both on every push.

## What to change for a board

- **The mounting.** `to_body` assumes the board face up with the chip's x
  forward. Mounted otherwise, the rotation goes there, or the aligner reports
  the board's attitude rather than the vehicle's.
- **The clock.** `Feed` counts the sensor's own oscillator from the time it is
  given at the start. A fix's epoch is GNSS time, so on a device discipline the
  sensor clock to it, from the receiver's pulse per second, as
  [`rtic-imu`](../rtic-imu/README.md) discusses.
- **Late fixes.** Fixes reach a device after their epoch. Wrap the engine in
  `drifters_eskf::RewindEngine`, as the RTIC and Embassy examples do.
- **Where it runs.** `Pipeline` holds an aligner and an engine, 10.6 KiB
  together with `f32-covariance`; give it a `static` rather than a stack
  frame, and run `poll` from the data-ready interrupt or a task it wakes.

## Why the part matters

`ImuDatasheet::ICM_42688_P` gives both the engine's noise model and the
aligner's turn-on priors. The gyro's turn-on offset, half a degree a second,
is too much for an alignment that starts in motion, so this part waits for a
rest, where the bias is measured outright, and then takes heading from the
pull-away. [docs/testing.md](../../docs/testing.md#against-a-simulated-vehicle)
has how that fares over a hundred simulated starts.
