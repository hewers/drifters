# GSDC 2023: where the filter stops helping

A run against a Google Smartphone Decimeter Challenge 2023 phone-trace —
`train/2023-05-19-20-10-us-ca-mtv-ie2/sm-s908b`, a Samsung Galaxy S22 in a car
around Mountain View, 1,228 s at 100 Hz.

This dataset has **survey-grade ground truth**, so unlike the KF-GINS regression
it reports *true position error* rather than a prediction residual against the
fixes themselves.

## Result

| | horizontal RMS | vertical RMS | horizontal max |
|---|---|---|---|
| phone GNSS (WLS) alone | 6.209 m | 17.980 m | 47.96 m |
| **drifters, with Doppler velocity** | **4.237 m** | **11.270 m** | **18.46 m** |
| drifters, position-only aiding | 6.100 m | 16.249 m | 49.11 m |
| drifters, position-only, un-tuned | 11.383 m | 14.804 m | 28.03 m |

**−31.8 % horizontal, −37 % vertical, and the worst-case error falls by 2.6×**
— 47.96 m to 18.46 m, which matters more than the RMS for anything that has to
trust the solution.

Doppler velocity is what does it. With **position-only** aiding the filter gains
1.7 %, and with datasheet-class phone noise and no tuning it is nearly **twice as
bad** as GNSS alone. The next section shows why, and the fix comes directly out of
it.

## Why — the diagnosis

Each check here uses position-only aiding and rules one cause out.

**The GNSS and fusion paths are correct.** Weighting the IMU out entirely
(process noise ×10⁴) reproduces the GNSS solution to within 3 mm — 6.206 m
against 6.209 m. Whatever is wrong is on the inertial side.

**Monotonic in one direction.** Sweeping IMU process noise, the error falls all
the way from 11.4 m to ≈6.1 m as the IMU is trusted *less*. There is no interior
optimum worth the name. The IMU is contributing error, not information.

**The gyro sign and scale are right.** Negating the gyro (64.2 m) or zeroing it
(66.2 m) are both far worse than using it (11.4 m), so rotation *is* being
tracked usefully — it is just not enough.

**Initial alignment is correct**, and is tested rather than assumed:
`the_aligned_attitude_cancels_gravity` checks that the attitude produced by
coarse leveling maps the measured specific force to `(0, 0, −g)`. The
alignment window is genuinely static (|f| = 9.824 m/s², σ = 0.085).

**It is not timestamp misalignment.** Sweeping a GNSS lag over ±1 s changes the
residual by under 15 % with no minimum — a real time offset would show a sharp
V.

**The filter starts well and decays.** The first eight epochs have residuals
below 1.5 m; by epoch 100 they are ~10 m. That is the signature of a state that
is drifting, not of a broken measurement path.

### What is actually going on

Two things, and neither is fixable by tuning.

**The GNSS error is mostly bias, and no filter can remove it.** Against truth
the WLS fixes carry a **+2.87 m mean north** and **+13.30 m mean up** offset,
against standard deviations of 4.89 m and 12.11 m. A filter smooths the random
part and keeps the systematic part, so the reachable floor here is roughly the
bias itself — around 2.9 m horizontally. The measured 6.1 m is above that floor
but the headroom is much smaller than the raw 6.2 m suggests.

**Heading is weakly observable with position-only aiding.** GNSS position
constrains heading only through the correlation between where the vehicle points
and where it goes, which is weak at 3.3 m/s median speed with frequent stops. A
phone gyro drifts; as heading drifts, body-frame accelerations rotate into the
wrong direction in the navigation frame and inject error faster than the fixes
remove it.

## The fix: GNSS velocity from Doppler

The dataset carries `PseudorangeRateMetersPerSecond`, per-satellite ECEF
positions and velocities, and satellite clock drift, so a velocity solution is
computable from what is already on disk. For each satellite,

```text
ρ̇ = (v_sv − v_rx)·e + c·δṫ_rx − c·δṫ_sv
```

which rearranges to a linear problem in four unknowns — three velocity
components and the receiver clock drift — solved per epoch by weighted least
squares over every satellite in view.

The sign convention is the whole risk: reverse it and the solver returns the
negated velocity, which looks entirely plausible. So it is tested closed-loop
against synthetic epochs with a known velocity and a known clock drift, and
separately that the clock drift does not leak into the velocity estimate.

The sigma that goes with it matters as much. The phone reports each pseudorange
rate's uncertainty, and reports it too small, so the solver's per-axis sigma is
the solution's formal covariance, `σ₀² (AᵀWA)⁻¹`, with `σ₀²` the weighted
residuals' scatter over their `n − 4` degrees of freedom. The scatter corrects
the phone's scale, and the geometry spreads it onto the axes the satellites
constrain worst. Against truth on the four traces, the median of the
three-axis `(error/σ)²` is 2.7 to 4.6, where a consistent sigma gives 2.37; the
scatter alone, without the geometry, gives 11 to 25, and a filter fed that
refuses fixes at its gate on about half the epochs. The tail is still heavy: 9
to 16 % of epochs land beyond the 99.9 % point, which is what the ESKF's gate
and the EqF's GCU are for.

**This is what the diagnosis predicts.** Heading is the missing constraint, a
velocity observation is what makes heading observable, and adding one moves the
gain from 1.7 % to 31.8 %.

### A tension between the two tunings

On this trace the most *accurate* setting sits close to the statistically
*consistent* one. The ESKF's mean NIS reaches 3 at `--imu-scale 17`, for
4.38 m, and its lowest error, 4.15 m at ×5, is next to where its median NIS
reaches the chi-squared median. The result above runs at ×300 instead, where
the NIS ratio is 0.10, which the harness flags as far too conservative, for
4.24 m: here the error hardly moves between ×4 and ×300, 4.15 to 4.58 m, and
×300 is the tuning that holds on the
[held-out traces](#held-out-the-fitted-tuning-does-not-transfer).

That a far-too-conservative tuning works at all is informative. NIS assumes the
measurement error is zero-mean white noise, and here it is not: the WLS fixes
carry a **+2.87 m north and +13.30 m up bias**. Against a biased measurement,
the statistically consistent tuning over-trusts the bias. Reporting the tuned
number while showing the NIS is the honest way to present that — neither figure
alone tells the truth.

### Open

**Non-holonomic constraints** would help further — but the phone's
sensor axes are not the vehicle's, and the mounting rotation is unknown, so NHC
cannot be applied without estimating it first. `MountingEstimator` does that from
a GNSS-aided drive, but this pipeline does not use it, and it needs a phone
that stays put in its holder. The EqF's symmetry group estimates exactly that kind
of extrinsic, which makes this a natural place to compare the two estimators.

## Reading it correctly

This is not evidence that the filter is broken; the KF-GINS regression puts it
at 1.3 cm on tactical-grade data with RTK. It is evidence about **what
inertial fusion is worth**, which depends entirely on the grade of the inputs.
With a 6 m GNSS bias and a phone gyro, there is very little for an IMU to add
over one-second fix intervals. The place a phone IMU earns its keep is bridging
GNSS *outages*, which this trace does not contain.

## Posterior tuning of the IMU process noise

`--imu-scale` multiplies the datasheet IMU noise densities. `drifters tune` sets
it by measurement: mean NIS equals the measurement dimension, 3, when the assumed
noise explains the observed innovations. Below that the filter is overconfident;
above it, it discounts its own propagation.

```bash
cargo run --release -p drifters-cli -- tune --dir datasets/gsdc2023
```

| scale | ESKF NIS | ESKF RMS | EqF NIS | EqF RMS |
|---|---|---|---|---|
| 1 | 4.49 | 4.875 m | 4.59 | 4.994 m |
| 4 | 3.91 | 4.210 m | 3.78 | 4.122 m |
| 5 | 3.65 | 4.150 m | 3.52 | 4.033 m |
| **9** | 3.43 | 4.227 m | **2.97** | **4.155 m** |
| 10 | 3.47 | 4.580 m | 2.90 | 4.148 m |
| 14 | 3.20 | 4.468 m | 2.60 | 4.192 m |
| **17** | **3.02** | **4.377 m** | 2.38 | 4.175 m |
| 36 | 2.25 | 4.262 m | 1.56 | 4.200 m |
| 57 | 1.72 | 4.231 m | 1.10 | 4.253 m |
| 60 | 1.64 | 4.235 m | 1.05 | 4.268 m |
| 95 | 1.09 | 4.244 m | 0.70 | 4.426 m |
| 130 | 0.78 | 4.237 m | 0.53 | 4.563 m |
| 300 | 0.29 | 4.237 m | 0.28 | 4.955 m |
| 3000 | 0.19 | 5.496 m | 0.05 | 5.494 m |

The consistency crossing is ×17 for the ESKF and ×9 for the EqF. The scales
are `--scales 1,4,5,9,10,14,17,36,57,60,95,130,300,3000`; a crossing is
interpolated between the two scales either side of it, so where the sweep puts
its points moves it by a few, and each crossing here is a point of the sweep for
that reason.

The EqF's GCU counts its inflation as measurement noise, which leaves the
covariance larger and the NIS lower at every scale above ×1; see
[eqf.md](eqf.md#gcu-measured-on-four-traces). How its replay gates velocity is in
[eqf.md](eqf.md#the-velocity-gate). Both filters are flat across most of the
sweep: the ESKF's error stays between 4.15 and 4.58 m from ×4 to ×300, the EqF's
between 4.03 and 4.56 m from ×4 to ×130, and both are lowest at ×5.

### Held out: the fitted tuning does not transfer

Fitting and reporting on one trace is fitting to the test set, so the tuning
above is carried unchanged onto three held-out traces from the same phone
(routes and conditions vary, hardware does not). Horizontal RMS in meters, the
best of each column in bold:

| | A *(fitted)* | B | C | D |
|---|---|---|---|---|
| phone GNSS (WLS) alone | 6.21 | 3.78 | 2.82 | 4.03 |
| ESKF ×17 | 4.38 | 4.88 | 3.16 | 3.37 |
| EqF ×9 | **4.16** | 3.71 | 2.10 | **3.03** |
| ESKF ×300 | 4.24 | 3.58 | 1.87 | 3.28 |
| EqF ×300 | 4.96 | **3.05** | **1.84** | 3.19 |

**Trace A is unrepresentative.** Its GNSS is the worst of the four by a wide
margin, which leaves the most room for an IMU to help, so anything fitted there
overstates what fusion buys. At the A-fitted tuning, fusion is *worse than raw
GNSS* on traces B and C for the ESKF. The EqF beats the phone on all four, at
either tuning.

**For the ESKF, the hand-picked ×300 generalizes better than the consistent
tuning**, beating raw GNSS on all four traces against two, despite a mean NIS of
0.29: consistency and accuracy disagree, in the same direction on every trace.
For the EqF they do not in any consistent way — ×300 is better on B and C and
worse on A and D — so its consistent tuning is as good a choice as any.

**The EqF's lead over the ESKF generalizes** at the A-fitted tuning — ahead on
all four traces, by 5 %, 24 %, 34 % and 10 %. At ×300, the ESKF's own tuning,
the EqF is ahead on the three held-out traces, by 15 %, 2 % and 3 %, and
behind on A by 17 %.

### The heavy-tail hypothesis: it explains trace A and does not travel

Two explanations fit consistency and accuracy disagreeing: unmodeled error that
extra process noise absorbs, or multipath giving heavy-tailed innovations that
drag a *mean* NIS around. `drifters tune` reports a median crossing alongside the
mean one, which separates them.

A consistent filter on a 3-D measurement has mean NIS 3 and **median NIS
2.366** — the two differ because the chi-squared distribution is right-skewed,
and quoting 3 for a median would build in a bias before any data arrived.

| trace | ESKF mean → 3 | median → 2.366 | lowest error | EqF mean → 3 | median → 2.366 | lowest error |
|---|---|---|---|---|---|---|
| A | ×17 | ×4 | ×5 | ×9 | ×4 | ×5 |
| B | ×34 | ×13 | ×3000 | ×14 | ×4 | ×300 |
| C | ×50 | ×29 | ×300 | ×19 | ×13 | ×300 |
| D | ×23 | ×9 | ×60 | ×11 | ×5 | ×14 |

**On trace A the tail explains the gap.** The innovations are heavier-tailed
than a chi-squared: the mean-to-median ratio runs 1.3 to 2.3 across the sweep
for the ESKF and 1.3 to 2.9 for the EqF, against the 1.27 a chi-squared
distribution gives. For both filters the median crossing, ×4, sits next to the
lowest error, ×5, which is what the hypothesis predicts; the mean crossing sits
above both, as a heavy tail drags a mean.

**On the held-out traces it does not.** Their lowest error sits well above
either crossing, for both filters. On C the ESKF's error falls steadily from
4.39 m at ×5 to 1.87 m at ×300, and on B it is still falling at ×3000. That
leaves unmodeled error as the explanation there, and the phone's mount flexing
and its uncalibrated scale factors are the obvious candidates; neither is in
the model.

**Below ×36 the ESKF is erratic on trace B**: 13.8 m at ×4 and ×5, and from
4.3 to 7.2 m between ×9 and ×17, as it refuses fixes at its gate and inflates
its covariance. ×300 is where it holds on all four traces, and that is the
tuning the phone alignment test uses. The EqF's error changes smoothly with the
scale on every trace.

The tails being real has a separate consequence.
Heavy tails are what innovation *rejection* exists for; the ESKF has a χ² gate,
and the EqF's GCU never rejects but discounts. Measured on all four traces, the
discounting is what the EqF's lead is built on: with GCU off it loses up to
23 % on seven of the eight trace and tuning combinations. The eighth is trace A
at ×300, where off beats α = 0 and α = 0.5 beats both. See
[eqf.md](eqf.md#gcu-measured-on-four-traces).

The sweep uses one scalar over all four IMU noise densities rather than fitting
them separately. With one 20-minute trace and one measurement type there is not
enough information to separate four parameters, and fitting them anyway would be
curve-fitting rather than calibration.

## Reproducing

The dataset is ~3.7 GB, lives on Kaggle behind a competition-rules acceptance,
and is **not committed** — see [datasets.md](datasets.md#gsdc-2023-phone-trace)
for the fetch and the one-line `unzip` that pulls out a single trace. With
`datasets/gsdc2023/` holding `device_imu.csv`, `device_gnss.csv` and
`ground_truth.csv`:

```bash
cargo run --release -p drifters-cli -- gsdc --dir datasets/gsdc2023 --raw-ranges --carrier --sigma-n 3.79 --sigma-e 1.99 --sigma-v 7.96 --imu-scale 400
```

Add `--no-doppler` to reproduce the position-only result.

The sigmas are measured from this trace rather than assumed — the dataset
carries no covariance for the WLS solution, so they are an input, and the
diagnostic flags `--imu-scale`, `--gyro-scale` and `--gnss-lag` are the ones
used for the sweeps above. The replay prints the measured per-axis GNSS error
next to the table; that is what the sigmas should be, and printing it is how
staleness gets noticed.
The reader takes the Android sensor frame as the body frame, so the phone's unknown
mounting is absorbed into the initial attitude and Euler angles from a run describe
that mounting. It integrates the IMU on the nanosecond boot clock, because the
millisecond UTC column is 10 % of a 100 Hz interval, and maps the other files onto
that clock with a constant offset.

`--raw-ranges` solves each epoch's position from the pseudoranges instead of
taking the file's `WlsPosition*` columns, and is worth −22 % on the competition
score by itself. **The result and the tuning sweeps above do not use it.** They
run against the file's solution, with `--sigma-n 5.7 --sigma-e 2.5 --sigma-v 18`
and `--imu-scale 300` where no other scale is named. The smoothing and
tight-coupling sections below do use it, with the sigmas of the command above.
The refit the better GNSS calls for, and the four-trace holdout under it, are in
[gsdc-observables.md](gsdc-observables.md#in-the-rust-replay-and-what-it-does-to-the-filters).

## RTS smoothing, and why it loses here

The published configuration on trace A, `--raw-ranges --carrier` at ×400:

| | horiz RMS | p50 | p95 | score |
|---|---|---|---|---|
| drifters ESKF | 3.129 | 1.696 | 4.663 | **3.180** |
| drifters ESKF + RTS | 3.177 | 1.734 | 5.708 | 3.721 |

The smoother costs 17 % on the competition metric, and almost all of it is tail:
the median is 2 % worse and the 95th percentile 22 % worse. The worst case
actually improves, 18.7 m to 16.0 m.

Sweeping the IMU noise scale shows the smoother tracking the forward filter's
consistency rather than its accuracy:

| `--imu-scale` | NIS (expect 3.0) | ESKF | + RTS | RTS |
|---|---|---|---|---|
| 5 | 2.727 | 3.261 | 3.074 | −5.7 % |
| 10 | 2.246 | 2.947 | 3.229 | +9.6 % |
| 15 | 1.848 | 2.938 | 3.096 | +5.4 % |
| 25 | 1.387 | 3.033 | 3.000 | −1.1 % |
| 36 | 1.086 | **2.923** | 3.032 | +3.7 % |
| 50 | 0.841 | 3.081 | 3.124 | +1.4 % |
| 100 | 0.451 | 3.142 | 3.236 | +3.0 % |
| 200 | 0.238 | 3.302 | 3.457 | +4.7 % |
| 400 | 0.157 | 3.180 | 3.721 | +17.0 % |
| 800 | 0.186 | 3.385 | 3.868 | +14.3 % |

Smoothing gains clearly only where the filter is nearest consistent, 5.7 % at
×5; from ×10 to ×200 it is within 10 % either way and mostly a loss, and at the
inflated tunings it loses 14 to 17 %. The forward filter scores best at ×36,
where the smoother loses 3.7 %. The published configuration sits at ×400
because the scale is refit on the Doppler runs, where ×400 is best (see
[gsdc-observables.md](gsdc-observables.md#in-the-rust-replay-and-what-it-does-to-the-filters)),
and there the smoother loses the most.

Inflation is not the mechanism, though. [testing.md](testing.md) isolates it
against generated truth: at 50× the smoother still gains 47.5 %. What removes
the gain is **correlation between consecutive fix errors**, which RTS assumes
away and multipath supplies. So the two rows above share a cause — an inflated
tuning is what a filter needs when its measurement errors are correlated, and
correlated errors are what the smoother cannot handle.

For this dataset, at the tuning that scores best, the answer is not to smooth.

## Tight coupling, and why this dataset cannot judge it

[`range`](../crates/drifters-eskf/src/range.rs) feeds the filter per-satellite
pseudoranges instead of a position fix. It differences them within each
constellation rather than estimating receiver-clock states, which keeps the
21-state filter and its footprint unchanged; see
[adr/0009](adr/0009-local-first-architecture.md) for that trade.

**On the four traces as delivered it is worse**: the held-out traces' mean
score goes from 2.955 to 4.312, 46 % worse. That result is real and is not the
whole story.

Every epoch of all four traces has **twenty-five or more satellites** — 5,293
epochs, no exceptions. These are open-sky Bay Area drives. The case tight
coupling exists for, where a snapshot solver has too little to work with, never
occurs, so the aggregate measures the case it was not built for.

Thinning the sky to the `n` highest satellites, with both paths given the same
restricted observations, scored with `--raw-ranges` and Doppler velocity at ×400,
the better of each pair in bold:

| satellites | A loose | A tight | C loose | C tight |
|---|---|---|---|---|
| 6 | 86.67 | **77.27** | 72.52 | **29.42** |
| 8 | 2192.4 | **14.08** | 24.54 | **12.92** |
| 10 | 79.30 | **7.92** | **8.08** | 9.22 |
| 12 | 9.10 | **5.08** | 7.12 | **5.93** |
| 16 | 5.49 | **3.79** | 6.11 | **4.34** |
| 20 | 4.09 | **3.39** | **3.54** | 3.62 |
| full | **3.12** | 3.29 | **2.27** | 3.62 |

At eight satellites on trace A the solver fails outright, the loose filter goes
unaided for long stretches and **diverges, to a score of 2,192 m**; the tight
filter holds 14 m. The crossover is around twenty satellites, and the ordering
holds on the held-out trace with one exception, at ten.

Two things have to be right for any of that to work, and neither is about tight
coupling as such.

**The batch solver's weights are the wrong weights for a filter.** A
least-squares fit is scale-invariant, so `wls` only needs the *relative*
sizes right; `σ = 0.3 + 16/sin(el)` is fine there and tells a filter that a
zenith pseudorange is good to 16 m. Used directly it reads NIS 1.4 while barely
correcting anything. Refitting the absolute scale on trace A gives
`0.06 + 3.2/sin(el)`, against the 2.55 m measured above 60°.

**A chi-squared gate is the wrong robustness for a per-satellite measurement.**
It is all-or-nothing: one bad row discards the epoch and every good row with
it. That is right for a three-component position fix, whose components fail
together, and wrong here — a non-line-of-sight return should cost its satellite.
[`Eskf::robustify`] down-weights each row against its own predicted innovation
variance. On the full sky at ×400 it takes trace A from 3.84 to 3.29, C from
3.84 to 3.62 and D from 26.4, where the filter loses the track, to 3.70; on B
it costs 8 %, 5.19 to 5.61.

**Below seven satellites the single-difference formulation degrades too**, and
that is a limitation of this design rather than of tight coupling. Differencing
needs two satellites in one constellation, so four satellites spread across
four constellations produce no measurement at all, where clock states would
still have extracted something from each.
