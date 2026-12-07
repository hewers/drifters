# comma2k19: a phone-class IMU on the highway

[comma2k19](https://github.com/commaai/comma2k19) is comma.ai's record of
commuting on California's I-280: a phone-class IMU and camera on the windshield,
a u-blox receiver, CAN from the car, and for every video frame a pose from comma's
post-processed INS/GNSS/vision optimizer. It is the first dataset here with wheel
speed.

Everything below uses the 64 one-minute segments of the Hugging Face demo split.
[datasets.md](datasets.md#comma2k19) has the commands that fetch them and split
them into July (fit, 19 segments) and August (holdout, 45 segments). The mount and
the sigmas were chosen on the July drives and applied unchanged to the August ones.

```bash
cargo run --release -p drifters-cli -- comma --dir datasets/comma2k19-holdout --mount 3.33,0.68 --wheel 0.3 --nhc 0.1,0.5 --zaru 0.002 --wheel-scale --per-kind-rejections --outage 20,30
```

**The reference is an estimate.** comma's poses are far better than the u-blox
fixes, but they are not survey truth, so a few decimeters of difference between
this filter and the reference cannot be attributed to either. Sixty-four minutes
of one car is also a small sample. What the reader had to do to the data, such as
the 80 ms fix latency and the Fortran-ordered arrays, is in the documentation of
[`comma.rs`](../crates/drifters-cli/src/comma.rs).

## Results on the holdout

Horizontal and vertical error in meters against the reference, on the fix epochs
from ten seconds after the filter starts, over 45 segments:

| | horizontal RMS | p50 | p95 | vertical RMS | heading RMS |
|---|---|---|---|---|---|
| u-blox fixes | 1.404 | 1.174 | 2.456 | 2.339 | |
| ESKF, GNSS only | 1.397 | 1.161 | 2.504 | 2.315 | 5.22° |
| with wheel speed and non-holonomic constraints | 1.397 | 1.136 | 2.490 | 2.338 | 1.29° |
| and zero-rate updates at standstill | 1.396 | 1.136 | 2.490 | 2.338 | 1.15° |
| and the wheel-speed scale estimated | 1.394 | 1.162 | 2.575 | 2.373 | 1.14° |
| and rejections counted per kind | 1.395 | 1.162 | 2.575 | 2.372 | 1.14° |

Horizontal error through a GNSS outage starting twenty seconds after the filter
starts, in meters. The median and p95 are at the end of the outage, and the last
figure is the largest error at any point during it, over all segments. The 30 s
window fits in 44 of the 45 segments.

| outage | set | IMU alone | wheel speed, NHC, zero rate | and the scale estimated | and rejections per kind |
|---|---|---|---|---|---|
| 10 s | holdout | 6.61 / 18.68 / 38.48 | 3.48 / 6.59 / 8.04 | 2.10 / 5.63 / 7.66 | 2.10 / 5.63 / 7.66 |
| 30 s | holdout | 70.73 / 313.05 / 473.03 | 11.06 / 33.75 / 44.91 | 6.94 / 34.26 / 46.07 | 6.94 / 34.26 / 46.07 |
| 10 s | fit | 7.08 / 19.53 / 27.63 | 3.67 / 11.71 / 24.52 | 2.39 / 11.48 / 24.41 | 2.39 / 3.68 / 7.38 |
| 30 s | fit | 80.12 / 211.03 / 247.26 | 8.40 / 86.84 / 140.15 | 5.96 / 87.49 / 141.86 | 5.96 / 22.71 / 25.56 |

## What the numbers say

**Absolute accuracy here is the receiver's.** The filter lands on the fixes, within
a centimeter of their RMS on the holdout, and the aids do not change that. The
median segment's mean fix NIS is 0.80 against an expected 3, which is what a fix
error dominated by a slowly varying offset looks like: an IMU cannot see it.

**What the IMU and the aids buy is time without GNSS.** A thirty-second outage ends
at a median of 71 m on the IMU alone and 11 m with wheel speed and non-holonomic
constraints.

**Non-holonomic constraints make the heading.** On a highway GNSS rarely observes
yaw, and the heading is 5.22° RMS without them and 1.29° with them. The mount
matters too: with `--mount 0,0`, wheel speed, the constraints, zero-rate updates and
the scale give a heading of 1.38° on the holdout and 1.39° on the fit drives, against
1.14° and 1.04° with it, and a vertical RMS of 2.59 m and 3.16 m against 2.37 m and
2.75 m.

**An accepted aid can hide a lockout.** At 28 m/s a degree of heading error is
0.5 m/s of lateral velocity, five sigma at the 0.1 m/s used here. Once the heading has
drifted that far, the constraint that could correct it fails its gate. The recovery
that widens the covariance after repeated rejections does not run, because each
accepted wheel speed restarts the count. `--per-kind-rejections` gives each aid its
own count. On the fit drives it takes the heading RMS from 1.04° to 0.52°, the 30 s
outage p95 from 87.49 m to 22.71 m and its worst error from 141.86 m to 25.56 m. The
holdout's outage figures do not change. It is off by default because the recovery
lets in whatever is being refused, which [design.md](design.md) shows going badly in
simulation when the mounting is wrong. On these drives a wrong mount did not make it
harmful overall: with `--mount 0,0` the fit drives' 30 s p95 still falls from 56.59 m
to 22.40 m, though their median rises from 5.24 m to 7.92 m.

**Zero-rate updates hold the heading through stops.** At a stop the non-holonomic
constraint is off, so a yaw bias walks the heading. The zero-rate update takes the
holdout's heading RMS from 1.29° to 1.15° with fixes throughout, from 1.23° to 0.97°
through a 10 s outage and from 1.89° to 1.51° through a 30 s one. Only four or five of
the 45 segments change. The aggregate outage position does not, but single segments
move both ways: through 30 s, `2018-08-01--21-13-49/6` goes from 1.81 m to 3.42 m and
`2018-08-17--14-55-39/2` from 4.49 m to 5.45 m, while `2018-08-17--12-07-08/40` goes
from 3.27 m to 2.77 m. With no other aid, the 30 s outage p95 falls from 313.05 m to
209.01 m. Under `--per-kind-rejections` a refused zero-rate update is not counted:
counted alone, a run of them inflates the covariance while other aids are being
accepted, and the 10 s heading RMS goes from 0.82° to 1.68°.

**The wheel speed reads about 1 % low, and estimating that shortens the outage
drift.** Starting every segment from a scale of one,
[`WheelSpeedScale`](../crates/drifters-eskf/src/measurement.rs) ends at a median
of 0.9901 on the holdout segments (0.9850 to 0.9985) and 0.9913 on the fit segments
(0.9861 to 0.9956). The median outage falls by about 40 % at 10 s and 37 % at 30 s
on the holdout. The 30 s tail does not improve, and the error while fixes are
arriving gets slightly worse at the median and p95 on the holdout, 1.136 m to
1.162 m and 2.490 m to 2.575 m. On comma's example segment, a 30 s outage goes from
3.97 m to 0.49 m.

## A fix error correlated over time

The u-blox error is mostly an offset that stays with a segment: on the July
drives 1.2 m RMS north and 0.6 m east, against a change of 0.16 m and 0.08 m
between fixes a tenth of a second apart, and 0.02 m vertically. Taken as
independent, ten fixes a second average that offset as though it were noise,
and the filter reports a position uncertainty of a decimeter while it is more
than a meter off. `--fix-correlation` applies each fix as its difference with the
last one instead, Bryson and Henrikson's method in
[`correlated`](../crates/drifters-core/src/correlated.rs), which adds no state.
The [`comma_fix_error`](../crates/drifters-cli/examples/comma_fix_error.rs)
example prints these statistics for a directory of segments.

The table scores the uncertainty the filter reports as normalized estimation
error squared against the reference, mean / median: 2 / 1.39 horizontally and
1 / 0.45 vertically when it is honest. The sigmas and correlation times were
chosen on the July drives, as the most accurate settings whose NEES came near
those, and applied unchanged to August. With wheel speed, the constraints,
zero-rate updates, the scale and rejections per kind throughout:

```bash
cargo run --release -p drifters-cli -- comma --dir datasets/comma2k19-holdout --mount 3.33,0.68 --wheel 0.3 --nhc 0.1,0.5 --zaru 0.002 --wheel-scale --per-kind-rejections --sigma-h 1.2 --sigma-v 3 --fix-correlation 20,3000
```

| set | fixes | horizontal RMS | p50 | p95 | vertical RMS | heading RMS | NEES horizontal | NEES vertical |
|---|---|---|---|---|---|---|---|---|
| holdout | independent, sigmas 0.5 m and 2 m | 1.395 | 1.162 | 2.575 | 2.372 | 1.14° | 214.4 / 157.4 | 44.2 / 17.0 |
| holdout | independent, sigmas 1.2 m and 3 m | 1.418 | 1.189 | 2.622 | 2.427 | 1.38° | 82.1 / 59.8 | 25.3 / 10.3 |
| holdout | differenced, and correlated over 20 s and 3 000 s | 1.499 | 1.241 | 2.758 | 2.353 | 1.69° | **3.93 / 2.81** | **1.19 / 0.44** |
| fit | independent, sigmas 0.5 m and 2 m | 1.371 | 0.890 | 1.914 | 2.712 | 0.52° | 168.0 / 75.6 | 59.3 / 36.4 |
| fit | independent, sigmas 1.2 m and 3 m | 1.393 | 0.926 | 2.090 | 2.693 | 0.55° | 65.8 / 27.9 | 32.2 / 18.3 |
| fit | differenced, and correlated over 20 s and 3 000 s | 1.282 | 1.021 | 2.201 | 2.994 | 0.58° | 2.39 / 1.35 | 1.50 / 0.84 |

And through an outage twenty seconds in, as above:

| outage | set | independent, 0.5 m and 2 m | independent, 1.2 m and 3 m | differenced |
|---|---|---|---|---|
| 10 s | holdout | 2.10 / 5.63 / 7.66 | 2.41 / 6.63 / 9.35 | 2.43 / 6.21 / 9.26 |
| 30 s | holdout | 6.94 / 34.26 / 46.07 | 7.92 / 37.88 / 49.44 | 8.93 / 38.71 / 50.49 |
| 10 s | fit | 2.39 / 3.68 / 7.38 | 2.42 / 4.32 / 7.11 | 2.38 / 4.33 / 6.87 |
| 30 s | fit | 5.96 / 22.71 / 25.56 | 4.79 / 22.08 / 22.48 | 5.36 / 23.46 / 28.09 |

**Differencing makes the reported uncertainty honest, and larger sigmas do not.**
On August the horizontal NEES falls from 214 to 3.9 and the vertical from 44 to
1.2. Sigmas wide enough to cover the error still leave 82 and 25, because what
makes the filter overconfident is averaging ten fixes a second that share one
error, not the sigma of any one of them.

**On August it costs accuracy.** The horizontal RMS rises 7.5 %, the heading from
1.14° to 1.69°, and a 30 s outage ends 2 m further off at the median. On July the
RMS falls 6.5 % and the median rises 15 %. A differenced fix says less about the
trajectory's shape than an independent one claims to, and with an error this
smooth much of what the independent fixes claim is true. An AR(1) error with one
correlation time per axis cannot be a meter-sized offset that holds for a minute
and also drift by a decimeter over a second; the model that can is a state for
the offset, [below](#the-offset-as-a-state). It is off by default.

**The vertical needs its own time.** Its error changes four to eight times more
slowly than the horizontal's. With one 20 s time for both, the vertical RMS on August
was 3.39 m against 2.37 m; with 3 000 s vertically it is 2.35 m.

**A white share did not help.** Every share of white error tried on the July
drives, from 0.1 % to 5 % of the variance, cost accuracy against none: at ten
fixes a second the white term shared by consecutive differences outweighs the
slow part, which the differencing ignores.

**The replay now starts where the vehicle is.** The engine's clock starts at
the first IMU sample after the start fix, and some July segments log the IMU at
10 Hz, so at highway speed the fix's own position started the filter up to three
meters behind. Independent fixes hid that within a second. Differenced ones never
recover it, because each later fix adds only what changed. The replay now carries
the start fix forward at its own velocity. That moves the aided figures above
this section by a few centimeters at most, and the IMU-alone outages by up to
9 m, in the tail on July.

## The offset as a state

`--gnss-offset` takes the other way. It estimates the slow part of the fix error
as three states, a first-order Gauss-Markov offset on each axis, and takes each
fix's sigma as the white part alone. The fixes then say all they have to say
about the trajectory's shape, and what they share goes into the offset rather
than into the position. It needs the engines' `gnss-offset` feature:

```bash
cargo run --release -p drifters-cli --features gnss-offset -- comma --dir datasets/comma2k19-holdout --mount 3.33,0.68 --wheel 0.3 --nhc 0.1,0.5 --zaru 0.002 --wheel-scale --per-kind-rejections --sigma-h 0.5 --sigma-v 2 --gnss-offset 1,3,3000,3000
```

The white sigmas are the independent fixes', 0.5 m and 2 m. The offset is 1 m
on each horizontal axis and 3 m vertically, both with a correlation time of
3 000 s: on a one-minute segment, a constant. As before, these were chosen on
the July drives, as the most accurate setting whose NEES came nearest honest,
and applied unchanged to August:

| set | fixes | horizontal RMS | p50 | p95 | vertical RMS | heading RMS | NEES horizontal | NEES vertical |
|---|---|---|---|---|---|---|---|---|
| holdout | independent, sigmas 0.5 m and 2 m | 1.395 | 1.162 | 2.575 | 2.372 | 1.14° | 214.4 / 157.4 | 44.2 / 17.0 |
| holdout | differenced, as above | 1.499 | 1.241 | 2.758 | 2.353 | 1.69° | 3.93 / 2.81 | 1.19 / 0.44 |
| holdout | an offset of 1 m and 3 m | 1.408 | 1.154 | 2.654 | 2.418 | 1.24° | **3.40 / 2.32** | **1.04 / 0.34** |
| fit | independent, sigmas 0.5 m and 2 m | 1.371 | 0.890 | 1.914 | 2.712 | 0.52° | 168.0 / 75.6 | 59.3 / 36.4 |
| fit | differenced, as above | 1.282 | 1.021 | 2.201 | 2.994 | 0.58° | 2.39 / 1.35 | 1.50 / 0.84 |
| fit | an offset of 1 m and 3 m | 1.281 | 0.880 | 1.838 | 2.665 | 0.53° | 1.80 / 1.08 | 1.15 / 0.58 |

And through an outage twenty seconds in:

| outage | set | independent, 0.5 m and 2 m | differenced | an offset |
|---|---|---|---|---|
| 10 s | holdout | 2.10 / 5.63 / 7.66 | 2.43 / 6.21 / 9.26 | 2.01 / 5.50 / 7.81 |
| 30 s | holdout | 6.94 / 34.26 / 46.07 | 8.93 / 38.71 / 50.49 | 6.96 / 34.56 / 46.63 |
| 10 s | fit | 2.39 / 3.68 / 7.38 | 2.38 / 4.33 / 6.87 | 2.34 / 3.65 / 7.17 |
| 30 s | fit | 5.96 / 22.71 / 25.56 | 5.36 / 23.46 / 28.09 | 5.74 / 22.73 / 25.08 |

**The offset keeps the independent fixes' accuracy and is nearly honest.** On
August the horizontal RMS is 1.408 m against 1.395 m, 0.9 % more where
differencing cost 7.5 %, and the median is lower. The horizontal NEES falls from
214 to 3.4 and the vertical from 44 to 1.04, against differencing's 3.9 and
1.2. On July it matches differencing's RMS, 1.281 m against 1.282 m, beats it at
the median and p95, 0.880 m and 1.838 m against 1.021 m and 2.201 m, and is the
nearest of the three to honest.

**Through an outage it is the independent fixes' equal.** A 10 s outage on
August ends 2.01 m off at the median, against 2.10 m and differencing's 2.43 m,
and a 30 s one 6.96 m, against 6.94 m and 8.93 m. The heading carried into it is
1.24° RMS, against 1.14° and 1.69°.

**August is still a little overconfident horizontally**, at 3.4 against an
honest 2. The size of the offset trades that and almost nothing else: at 1.2 m
August reads 2.45, and at 1.5 m 1.62, for an RMS of 1.410 m and 1.414 m. On July
the same two read 1.30 and 0.88, below honest, which is why 1 m was chosen.

**The white part has to hold the fixes' own scatter.** With white sigmas of
0.1 to 0.3 m and a long correlation time, one July segment,
`2018-07-30--13-03-07/22`, ran 5 to 11 m off, where its fixes are 3.4 m off;
at 0.5 m it is 2.7 m off. Told the fixes are better than they are, the filter
follows one through its scatter, and the offset cannot absorb what changes from
one fix to the next.

**The correlation time matters less, within limits.** With a 1.2 m offset,
600 s let it wander and took the July RMS from 1.274 m to 1.530 m, and 10⁶ s,
a constant, to 1.355 m, with that same segment 3.3 m off.

The replay runs the ESKF. The equivariant filter takes the same option,
`EqfOptions::gnss_offset`, but the wheel speed, the constraints and the
zero-rate updates this replay leans on are the ESKF's alone, so it is not
measured here.

## Aligning in motion

The [aligner](../crates/drifters-core/src/align.rs) can start from a vehicle
already moving, and 60 of these 64 segments begin at highway speed with no rest
to level from. Aligned with the default configuration and the GSDC phone noise,
62 finish, on average 24.3 s in. Against comma's pose, the heading handed over
has a median error of 1.84°, an RMS of 3.73° and a worst of 11.43°. Its sigma
is a quarter too small: the error divided by it has an RMS of 1.27, and 3 of
the 62 errors are beyond three sigma. All of the shortfall is in the August
drives. [testing.md](testing.md#against-comma2k19) has the test and what is
known of the cause.

The segments are recorded by an LSM6DS3, and they also carry its gyro before
Android's bias correction, about 4 °/s off. On that gyro, a start in motion is
out of reach, and the aligner, told the part's typical offset by
`ImuDatasheet::LSM6DS3`, aligns only the four segments that begin with a rest.

## Limits

Each segment is replayed from a cold start, so the scale is relearned every minute,
and an outage at twenty seconds runs on what twenty seconds of fixes taught it. Only
highway driving by one car is covered.
