//! Arbitrary forward passes through the RTS smoother, and what must survive.
//!
//! One set of properties, used twice: by the `smoother` target in `fuzz/` and
//! by `tests/smoother_robustness.rs`, which replays seeded inputs on stable.
//!
//! The forward pass is the engine harness's: the same decoder and the same
//! [`drive`], so the ESKF is held to every engine property while it records,
//! with one more: an input it refused as invalid sealed no checkpoint. Every
//! checkpoint it seals is taken, and the backward pass runs over all of them
//! and over the second half alone, as a fixed-lag window would hold them. Then:
//!
//! - nothing has panicked;
//! - an output slice one short is refused as too short;
//! - the pass either completes or names an epoch whose prior covariance is
//!   singular to working precision, which is the only reason it gives for
//!   stopping: the prior has no Cholesky factor, or the step that solves
//!   against it leaves a variance below zero by more than rounding;
//! - when it completes, every smoothed state, correction and covariance is
//!   finite, the attitude is a unit quaternion, each covariance is symmetric,
//!   no variance is below zero by more than rounding, and the last epoch is
//!   the filter's own;
//! - no smoothed variance exceeds the filter's, at an epoch after which every
//!   update shrank the covariance before what it added: there the smoother
//!   only adds information.
//!
//! The last is a theorem. RTS gives `Pₖˢ ≤ Pₖ⁺` by induction from the end, and
//! each step needs the update at the next epoch to have left the covariance
//! no larger than its prior. An update that holds states, as a zero-velocity
//! update holds attitude by default, is a Schmidt "consider" update, which can
//! leave the posterior not below the prior. The backward pass steps back
//! across what such an update added before it steps back across the update,
//! and the full update it steps across does shrink the covariance; the
//! [`drifters_eskf::smoother`] documentation has the argument. It is
//! conditional only because rounding can seem to grow a covariance by a
//! little in a direction its prior does not resolve, which [`shrank`]
//! describes.

use drifters_core::estimator::FilterError;
use drifters_core::frames::Ned;
use drifters_core::math::{Cholesky, Euler};
use drifters_core::types::{GnssFix, ImuSample, NavState};
use drifters_eskf::smoother::{Checkpoint, Smoothed, SmootherError, smooth};
use drifters_eskf::state::{N_STATE, StateMatrix, StateVector};
use drifters_eskf::{GinsEngine, GinsOptions};

use crate::robustness::{Aiding, Fingerprint, FixReport, Subject, decode, drive, origin};

/// How far a smoothed variance may exceed the filter's before it is more than
/// rounding, relative to that variance, when the priors are well conditioned.
/// Also how far below zero one may be, which the smoother itself refuses past
/// with the same figure.
/// Rounding in the backward pass grows with the conditioning of the priors it
/// solves against, so the slack at an epoch also grows with the widest spread
/// of variances in any later prior, which bounds that conditioning from below.
/// A forward pass that drove one variance to 1e28 and left another at 1e-6
/// cannot be held to six figures, and the `smoother` target found one.
const RELATIVE: f64 = if SINGLE { 1e-4 } else { 1e-6 };

/// Whether the ESKF holds its covariance factors in `f32`, which rounds every
/// variance at about one part in 1e7 and needs every tolerance here wider.
const SINGLE: bool = cfg!(feature = "f32-covariance");

/// The precision the covariance is held to.
const EPSILON: f64 = if SINGLE {
    f32::EPSILON as f64
} else {
    f64::EPSILON
};

/// How far the posterior, less what its epoch added, may exceed the prior,
/// relative to the prior itself in every direction, before the update counts
/// as having added uncertainty: the update shrank if
/// `(1 + ORDER_SLACK) P⁻ − (P⁺ − A)` is positive semi-definite. An
/// update that grows by this much lets the smoothed covariance before it
/// exceed the filter's by about as much, which is well inside [`RELATIVE`].
const ORDER_SLACK: f64 = if SINGLE { 1e-5 } else { 1e-9 };

/// The ESKF, recording, with every checkpoint it seals taken as soon as it is.
struct Recording {
    engine: GinsEngine,
    checkpoints: Vec<Checkpoint>,
}

impl Recording {
    fn new(zupt_holds_attitude: bool) -> Self {
        let mut options =
            GinsOptions::default().with_initial_state(origin(), Ned::ZERO, Euler::default());
        options.zupt_holds_attitude = zupt_holds_attitude;
        let mut engine = GinsEngine::new(options).expect("valid options");
        engine.record(true);
        Self {
            engine,
            checkpoints: Vec::new(),
        }
    }

    fn take(&mut self) {
        if let Some(checkpoint) = self.engine.take_checkpoint() {
            self.checkpoints.push(checkpoint);
        }
    }
}

impl Subject for Recording {
    type Engine = GinsEngine;
    const NAME: &'static str = "ESKF, recording for the smoother";

    fn engine(&self) -> &GinsEngine {
        &self.engine
    }

    fn imu(&mut self, sample: ImuSample) -> Result<(), FilterError> {
        let result = Subject::imu(&mut self.engine, sample);
        self.take();
        result
    }

    fn invalid_imu_count(&self) -> u32 {
        Subject::invalid_imu_count(&self.engine)
    }

    fn fix(&mut self, fix: GnssFix) -> FixReport {
        let report = Subject::fix(&mut self.engine, fix);
        self.take();
        report
    }

    fn aid(&mut self, op: &Aiding) -> Option<Result<bool, FilterError>> {
        let result = Subject::aid(&mut self.engine, op);
        self.take();
        result
    }

    /// An invalid input that sealed a checkpoint changed what the smoother
    /// will be told, which the engine properties would not otherwise see.
    fn wrapper_state(&self, print: &mut Fingerprint) {
        print.word(self.checkpoints.len() as u64);
    }
}

/// Run one input. Panics if a property fails.
///
/// Twice: as configured by default, where a zero-velocity update holds
/// attitude, and with it a full update, so that both ways through the
/// backward pass are held to the bound.
pub fn exercise(bytes: &[u8]) {
    let script = decode(bytes);
    for holds in [true, false] {
        let mut recording = Recording::new(holds);
        drive(&mut recording, &script);
        let checkpoints = &recording.checkpoints;
        check(checkpoints);
        check(&checkpoints[checkpoints.len() / 2..]);
    }
}

/// How many checkpoints one input's forward passes seal, and at how many of
/// them the bound applies, for the test that checks the seeded inputs reach
/// the backward pass and the bound at all.
#[allow(dead_code)]
pub fn coverage(bytes: &[u8]) -> (usize, usize) {
    let script = decode(bytes);
    let (mut sealed, mut bounded) = (0, 0);
    for holds in [true, false] {
        let mut recording = Recording::new(holds);
        drive(&mut recording, &script);
        sealed += recording.checkpoints.len();
        bounded += bounds(&recording.checkpoints).iter().flatten().count();
    }
    (sealed, bounded)
}

fn blank() -> Smoothed {
    Smoothed {
        state: NavState::default(),
        correction: StateVector::zeros(),
        covariance: StateMatrix::zeros(),
    }
}

fn check(checkpoints: &[Checkpoint]) {
    let n = checkpoints.len();
    let mut out = vec![blank(); n];
    if n > 0 {
        assert_eq!(
            smooth(checkpoints, &mut out[..n - 1]),
            Err(SmootherError::OutputTooShort),
            "an output slice one short was not refused"
        );
    }
    match smooth(checkpoints, &mut out) {
        Ok(()) => check_smoothed(checkpoints, &out),
        Err(SmootherError::Singular(k)) => {
            assert!(k >= 1 && k < n, "singular at epoch {k} of {n}");
            let refused_posterior = added_anything(&checkpoints[k])
                && Cholesky::new(&checkpoints[k].posterior).is_none();
            if Cholesky::new(&checkpoints[k].prior).is_some() && !refused_posterior {
                assert!(
                    leaves_negative(checkpoints, &out[k], k - 1),
                    "called epoch {k} singular, and solving against its prior left every \
                     variance at the epoch before it no further below zero than rounding"
                );
            }
        }
        Err(other) => panic!("the backward pass stopped for another reason: {other:?}"),
    }
}

/// Whether an epoch added covariance after its updates.
fn added_anything(checkpoint: &Checkpoint) -> bool {
    checkpoint
        .added
        .data
        .iter()
        .flatten()
        .any(|&value| value != 0.0)
}

/// Whether the backward step to epoch `k`, from the smoothed epoch after it,
/// leaves a variance below zero by more than rounding. The step as the
/// smoother takes it, operation for operation, so that the answer is the one
/// the smoother had when it stopped.
fn leaves_negative(checkpoints: &[Checkpoint], after: &Smoothed, k: usize) -> bool {
    let (here, next) = (&checkpoints[k], &checkpoints[k + 1]);
    // First back across what the epoch after added, if it added anything.
    let mut smoothed = after.covariance;
    if added_anything(next) {
        let mut full = next.posterior;
        full -= &next.added;
        let gain = Cholesky::new(&next.posterior)
            .expect("a posterior with a Cholesky factor")
            .solve(&full)
            .transpose();
        let mut difference = after.covariance;
        difference -= &next.posterior;
        let mut scratch = StateMatrix::zeros();
        gain.matmul_into(&difference, &mut scratch);
        let mut term = StateMatrix::zeros();
        scratch.mul_transpose_into(&gain, &mut term);
        full += &term;
        full.symmetrize();
        smoothed = full;
    }
    let factor = Cholesky::new(&next.prior).expect("a prior with a Cholesky factor");
    let mut rhs = StateMatrix::zeros();
    next.transition.matmul_into(&here.posterior, &mut rhs);
    let gain = factor.solve(&rhs).transpose();
    let mut difference = smoothed;
    difference -= &next.prior;
    let mut scratch = StateMatrix::zeros();
    gain.matmul_into(&difference, &mut scratch);
    let mut term = StateMatrix::zeros();
    scratch.mul_transpose_into(&gain, &mut term);
    let mut covariance = here.posterior;
    covariance += &term;
    covariance.symmetrize();
    let usable =
        (0..N_STATE).all(|i| covariance.data[i][i] >= -RELATIVE * here.posterior.data[i][i]);
    !usable
}

/// Whether the updates at this checkpoint, before what it added after them,
/// left the covariance no larger than its prior, `P⁺ − A ≤ P⁻` in the positive
/// semi-definite sense, to within [`ORDER_SLACK`] of the prior. Exactly, every
/// update does: what a held update or an inflation added is in `A`.
///
/// The slack is relative to the prior in every direction, not to its
/// variances, because the backward pass divides by the prior in every
/// direction. The `smoother` target found a prior whose variances, scaled to
/// one, still had an eigenvalue of 1.2e-10, after a sample whose specific
/// force tied velocity to attitude. An update there that seemed to grow by
/// 2e-10 in those units, passed by a slack of 1e-9 in them, was unresolved in
/// that direction rather than shrinking, and the smoothed variance before it
/// came out 10 % above the filter's. Scaled to unit prior variances first
/// only so that the factorization sees numbers near one.
fn shrank(checkpoint: &Checkpoint) -> bool {
    let prior = &checkpoint.prior;
    let mut posterior = checkpoint.posterior;
    posterior -= &checkpoint.added;
    let unit: Vec<f64> = (0..N_STATE)
        .map(|i| 1.0 / prior.data[i][i].max(f64::MIN_POSITIVE).sqrt())
        .collect();
    let mut scaled = StateMatrix::zeros();
    for i in 0..N_STATE {
        for j in 0..N_STATE {
            let margin = (1.0 + ORDER_SLACK) * prior.data[i][j] - posterior.data[i][j];
            scaled.data[i][j] = margin * unit[i] * unit[j];
        }
        // A state with no variance at all has none to lose.
        scaled.data[i][i] += EPSILON;
    }
    Cholesky::new(&scaled).is_some()
}

/// For each epoch, if every update after it shrank the covariance before what
/// it added, so that the smoothed covariance there is no larger than the
/// filter's, the relative slack rounding is allowed.
fn bounds(checkpoints: &[Checkpoint]) -> Vec<Option<f64>> {
    let mut bounded = vec![Some(RELATIVE); checkpoints.len()];
    let mut spread = 1.0_f64;
    for k in (0..checkpoints.len().saturating_sub(1)).rev() {
        let next = &checkpoints[k + 1];
        let diagonal = (0..N_STATE).map(|i| next.prior.data[i][i]);
        let (low, high) = diagonal.fold((f64::INFINITY, 0.0_f64), |(l, h), v| (l.min(v), h.max(v)));
        spread = spread.max(high / low);
        bounded[k] = bounded[k + 1]
            .filter(|_| shrank(next))
            .map(|_| RELATIVE + EPSILON * spread);
    }
    bounded
}

fn check_smoothed(checkpoints: &[Checkpoint], out: &[Smoothed]) {
    let Some(last) = checkpoints.len().checked_sub(1) else {
        return;
    };
    let bounded = bounds(checkpoints);
    assert_eq!(
        out[last].state, checkpoints[last].state,
        "the last epoch is not the filter's"
    );
    assert_eq!(
        format!("{:?}", out[last].covariance),
        format!("{:?}", checkpoints[last].posterior),
        "the last covariance is not the filter's"
    );
    for (k, (smoothed, filtered)) in out.iter().zip(checkpoints).enumerate() {
        let fail = |what: String| -> ! { panic!("epoch {k} of {}: {what}", checkpoints.len()) };
        let state = &smoothed.state;
        if !(state.pva.is_finite()
            && state.imu_error.gyro_bias.is_finite()
            && state.imu_error.accel_bias.is_finite()
            && state.imu_error.gyro_scale.is_finite()
            && state.imu_error.accel_scale.is_finite())
        {
            fail(format!("a smoothed state is not finite: {state:?}"));
        }
        let norm = state.pva.attitude.quat().norm();
        if (norm - 1.0).abs() > 1e-6 {
            fail(format!("the smoothed attitude quaternion has norm {norm}"));
        }
        if !smoothed.correction.is_finite() {
            fail(format!(
                "the correction is not finite: {:?}",
                smoothed.correction
            ));
        }
        let p = &smoothed.covariance;
        let f = &filtered.posterior;
        if !p.is_finite() {
            fail("the smoothed covariance is not finite".into());
        }
        for i in 0..N_STATE {
            for j in 0..i {
                if p.data[i][j] != p.data[j][i] {
                    fail(format!(
                        "the smoothed covariance is not symmetric at ({i}, {j})"
                    ));
                }
            }
            let (smoothed, filtered) = (p.data[i][i], f.data[i][i]);
            if smoothed < -RELATIVE * filtered {
                fail(format!("smoothed variance {i} is {smoothed:e}"));
            }
            if let Some(slack) = bounded[k]
                && smoothed > filtered * (1.0 + slack)
            {
                fail(format!(
                    "smoothed variance {i} is {smoothed:e}, more than the filter's {filtered:e}, \
                     and every later update shrank the covariance before what it added"
                ));
            }
        }
    }
}
