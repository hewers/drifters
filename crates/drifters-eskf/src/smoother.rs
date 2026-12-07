//! Rauch–Tung–Striebel smoothing for the error-state filter.
//!
//! A filter at time `t` knows only what happened up to `t`. A smoother knows
//! the whole run, and every estimate improves — most where the filter had
//! least information, which is immediately after initialization and either
//! side of a measurement outage.
//!
//! # Why the textbook recursion returns zeros here
//!
//! The standard backward pass is
//!
//! ```text
//! Cₖ  = Pₖ⁺ Φᵀ (Pₖ₊₁⁻)⁻¹
//! x̂ₖ|N = x̂ₖ|ₖ + Cₖ (x̂ₖ₊₁|N − x̂ₖ₊₁|ₖ)
//! ```
//!
//! and applying it to a feedback error-state filter gives **exactly zero at
//! every epoch**. The reason is not subtle once seen: this filter feeds each
//! correction into the navigation state and resets the error to zero, so
//! `x̂ₖ|ₖ = 0` for every `k`, and a zero propagates to a zero prediction. The
//! recursion collapses to `x̂ₖ|N = Cₖ x̂ₖ₊₁|N` with a zero terminal condition.
//!
//! The information has not vanished; it has moved. Writing `eₖ` for the error
//! remaining in the recorded nominal trajectory and `δₖ` for the correction
//! the forward pass applied at epoch `k`:
//!
//! ```text
//! eₖ₊₁ = Φ eₖ + w − δₖ₊₁
//! ```
//!
//! The corrections are a **known input** to the error dynamics — known because
//! the smoother runs offline against a recorded trajectory. That makes the
//! one-step prediction `êₖ₊₁|ₖ = −δₖ₊₁` rather than zero, and the recursion
//! becomes
//!
//! ```text
//! êₖ|N = Cₖ (êₖ₊₁|N + δₖ₊₁)
//! ```
//!
//! which is what this module implements. The covariance recursion is
//! unchanged, because it never depended on the estimates.
//!
//! # Measured
//!
//! Against a generated trajectory where the truth is exact — the only honest
//! test, since on real data the measurements *are* the reference and a
//! smoother fits them better whether or not it is correct — the backward pass
//! roughly halves the horizontal position error:
//!
//! | seed | filtered | smoothed |
//! |---|---|---|
//! | 1 | 0.354 m | 0.175 m |
//! | 7 | 0.352 m | 0.182 m |
//! | 42 | 0.473 m | 0.239 m |
//! | 1234 | 0.386 m | 0.172 m |
//!
//! Both passes are about as consistent as each other: normalized estimation
//! error squared over the nine exactly-known states reads 8.2 filtered against
//! 8.5 smoothed, expected 9.
//!
//! # It is not always a gain
//!
//! RTS is the optimal linear smoother for **white** measurement noise, and that
//! is the assumption most likely to fail. GNSS multipath persists over seconds,
//! so consecutive fixes share an error the recursion cannot model and the
//! backward pass fits it as though it were trajectory.
//!
//! Carrying the fix error as an AR(1) process at constant marginal variance,
//! which varies correlation without varying magnitude:
//!
//! | correlation ρ | filtered | smoothed | gain | NEES filtered / smoothed |
//! |---|---|---|---|---|
//! | 0 | 0.391 m | 0.192 m | −50.9 % | 8.2 / 8.5 |
//! | 0.8 | 0.711 m | 0.473 m | −33.5 % | 26.0 / 34.4 |
//! | 0.95 | 0.725 m | 0.621 m | −14.4 % | 40.9 / 66.8 |
//! | 0.99 | 0.613 m | 0.581 m | −5.2 % | 59.1 / 105.8 |
//!
//! An inflated process noise is **not** what does this: at 50× the gain is
//! still −47.5 %. The two compound — 50× with ρ = 0.95 leaves −4.0 % — but
//! correlation is the term that matters.
//!
//! The gain is not the only casualty. Both covariances claim a precision the
//! estimates do not have, and the smoothed one more so, because the backward
//! pass doubles down on the same shared error. Telling the filter the
//! correlation, as `GinsOptions::gnss_correlation`, differences successive
//! fixes and puts both back near 9 — 8.0 / 8.5 at ρ = 0.95 — without costing
//! accuracy: 0.684 m filtered and 0.599 m smoothed there. The smoother then
//! still gains what correlated fixes leave it, 12.4 % at ρ = 0.95, and what
//! it reports about that gain is true.
//!
//! On the GSDC phone traces the smoother costs 17 % on the competition metric,
//! 3.18 m to 3.72 m, at the tuning `docs/gsdc.md` reports. It gains only where
//! the forward filter is nearest consistent, 5.7 % on the same data. Almost all
//! of the loss is in the tail: the median moves 1.696 m to 1.734 m while the
//! 95th percentile moves 4.663 m to 5.708 m.
//!
//! So: smooth when the measurement errors are close to independent between
//! epochs, and score the result against the filter's own output rather than
//! assuming it improved.
//!
//! # After an update that holds states
//!
//! The recursion's covariance is no larger than the filter's by induction from
//! the last epoch, and each step of that needs the update at the next epoch to
//! have left the covariance no larger than its prior. A Kalman update always
//! does. An update that holds states need not: a zero-velocity update holds
//! attitude by default (`GinsOptions::zupt_holds_attitude`), and a
//! [`Measurement`](crate::Measurement) can hold states too. That is a Schmidt
//! "consider" update, which keeps the held states' variances and changes their
//! cross-covariances, and the difference it leaves need not be positive
//! semi-definite. Taken through the recursion above unchanged, one leaves
//! smoothed variances above the filter's at the epochs before it, by 30 % in a
//! velocity variance on the `smoother` fuzz target's first seeds.
//!
//! For any gain `K`, the Joseph covariance is the optimal gain's plus
//! `(K − K*) S (K − K*)ᵀ`, and holding states zeroes their rows of `K*`. So a
//! held update is the full Kalman update followed by two things: the
//! correction it made to the held states is taken back out, and the variance
//! it removed from them, `Aₖ = K*₍ₕ₎ S K*₍ₕ₎ᵀ` with `K*₍ₕ₎` the held rows of the
//! full gain, is put back. The filter after it is then exactly the Kalman
//! filter for a model in which the error in the held states takes a step of
//! covariance `Aₖ` just after the update, a step no measurement predicts. The recursion for that model is the optimal smoother for it, and
//! bounds the smoothed covariance by the filter's as any such recursion does.
//! Each [`Checkpoint`] records its `added` covariance `Aₖ` and the correction it
//! `withheld`, `wₖ`, and the backward pass steps back across the step before it
//! steps back across the update:
//!
//! ```text
//! Gₖ    = (Pₖ⁺ − Aₖ) (Pₖ⁺)⁻¹
//! P̄ₖ    = Pₖ⁺ − Aₖ + Gₖ (Pₖˢ − Pₖ⁺) Gₖᵀ
//! ēₖ    = Gₖ êₖ|N
//! ```
//!
//! and continues to epoch `k − 1` from `P̄ₖ` and `ēₖ + δₖ + wₖ`, where an epoch
//! that added nothing continues from `Pₖˢ` and `êₖ|N + δₖ`: `δₖ + wₖ` is the
//! correction the full update made. An inflation of the covariance after a
//! run of rejections, applied after an update in the same epoch, is recorded
//! in `added` too, and stepped back across in the same way.
//!
//! The step is a choice about the model, the same one the forward filter
//! made by holding: what the measurement said about the held states is
//! forgotten from its epoch on. At the epochs before it the smoother still
//! has all of that measurement, through the full update the step follows, so
//! a held state is held at the epoch of the update and after it, not before.
//!
//! # Allocation-free
//!
//! [`smooth`] takes the checkpoints and writes into a caller-provided slice,
//! so where the storage lives is the caller's decision: a `Vec` on a desktop,
//! a fixed array on a target. A bounded window is a fixed-lag smoother and
//! runs on hardware; the same function does both.
//!
//! Which is why this module is always compiled, with no feature gating it.
//! Nothing in this crate touches a heap. The `smoothing` feature controls only
//! whether [`crate::GinsEngine`] carries the recorder that produces
//! [`Checkpoint`]s, and what that costs is space — four 21×21 matrices to a
//! checkpoint, and seven in the recorder, six times the rest of the engine —
//! not allocation.

use crate::state::{N_STATE, StateMatrix, StateVector};
use drifters_core::F;
use drifters_core::math::Cholesky;
use drifters_core::types::NavState;

/// How far below zero, relative to the filter's variance at the same epoch, a
/// smoothed variance may come out before the backward pass counts the prior it
/// solved against as singular. Exactly, none is below zero, and with this
/// margin at zero no pass over the GSDC traces, the NEES simulations or the
/// seeded robustness inputs was refused, in either precision. The margin is
/// for rounding, wider when the covariance is held in `f32`, which rounds
/// each variance at about one part in 1e7.
const ROUNDING: F = if cfg!(feature = "f32-covariance") {
    1e-4
} else {
    1e-6
};

/// One recorded epoch of the forward pass.
///
/// Take these with `GinsEngine::take_checkpoint` (the `smoothing` feature)
/// rather than assembling
/// them by hand; the covariances have to be the ones either side of the same
/// update, the transition the one spanning the same interval, and `added` and
/// `withheld` what that update held back.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Checkpoint {
    /// Navigation state after this epoch's update and feedback.
    pub state: NavState,
    /// Covariance **before** this epoch's update, propagated from the previous
    /// checkpoint.
    pub prior: StateMatrix,
    /// Covariance **after** this epoch's update.
    pub posterior: StateMatrix,
    /// Error-state correction this epoch's update fed back into `state`.
    pub correction: StateVector,
    /// Transition matrix from the previous checkpoint to this one, the product
    /// of the per-sample matrices across the interval.
    pub transition: StateMatrix,
    /// Covariance this epoch added after its updates: the variance held states
    /// kept that a full update would have removed, and any inflation after
    /// them. `posterior − added` is what full updates would have left. Zero at
    /// an epoch of full updates; see [the module
    /// documentation](self#after-an-update-that-holds-states).
    pub added: StateMatrix,
    /// The correction a full update would have made to the held states, which
    /// this epoch did not feed back. `correction + withheld` is the full
    /// update's. Zero where nothing was held.
    pub withheld: StateVector,
}

/// One smoothed epoch.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Smoothed {
    /// Navigation state with the backward correction applied.
    pub state: NavState,
    /// The backward correction itself, in error-state coordinates.
    ///
    /// This is what the recursion actually computes; `state` is it applied to
    /// the recorded nominal through [`crate::engine::apply_correction`], which
    /// is not linear. Exposed because the linear quantity is the one that can
    /// be checked exactly — the equivalence test in this module rests on it —
    /// and because a caller propagating the correction into something other
    /// than a `NavState` needs it. Zero at the final epoch by definition.
    pub correction: StateVector,
    /// Smoothed covariance. No larger than the filter's, in the sense that
    /// `Pᶠ − Pˢ` is positive semi-definite: the smoother only adds
    /// information. That holds across an update that held states because the
    /// backward pass knows what it held; see [the module
    /// documentation](self#after-an-update-that-holds-states).
    ///
    /// No variance is below zero by more than rounding: a pass that would
    /// leave one further below stops with [`SmootherError::Singular`] instead.
    pub covariance: StateMatrix,
}

/// Why a backward pass could not complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SmootherError {
    /// `out` is shorter than `checkpoints`.
    OutputTooShort,
    /// A prior covariance was singular to working precision, so the smoother
    /// gain at that epoch is undefined or meaningless: it had no Cholesky
    /// factor, or solving against it left a smoothed variance below zero by
    /// more than rounding (a millionth of the filter's variance, a ten
    /// thousandth under `f32-covariance`). Also when the epoch added
    /// covariance after its updates and its posterior had no Cholesky
    /// factor. Almost always a forward pass that had already diverged.
    ///
    /// Carries the epoch index, because which one it was is the first thing
    /// worth knowing.
    Singular(usize),
}

impl core::fmt::Display for SmootherError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::OutputTooShort => f.write_str("output slice shorter than the checkpoints"),
            Self::Singular(i) => {
                write!(
                    f,
                    "prior covariance at epoch {i} is singular to working precision"
                )
            }
        }
    }
}

impl core::error::Error for SmootherError {}

/// Run the backward pass.
///
/// `checkpoints` must be in forward time order, one per epoch the forward
/// filter updated at. Writes one [`Smoothed`] per checkpoint into `out`.
///
/// The last epoch is returned unchanged, which is correct rather than a
/// shortcut: at the end of the run the smoother has seen exactly what the
/// filter saw.
pub fn smooth(checkpoints: &[Checkpoint], out: &mut [Smoothed]) -> Result<(), SmootherError> {
    if out.len() < checkpoints.len() {
        return Err(SmootherError::OutputTooShort);
    }
    let Some(last) = checkpoints.len().checked_sub(1) else {
        return Ok(());
    };

    out[last] = Smoothed {
        state: checkpoints[last].state,
        correction: StateVector::zeros(),
        covariance: checkpoints[last].posterior,
    };
    // The smoothed error at the final epoch is zero by definition, so the
    // recursion starts from the filter's own answer.
    let mut error = StateVector::zeros();

    for k in (0..last).rev() {
        let next = &checkpoints[k + 1];

        // What epoch k + 1 looked like just after its full update, before
        // what it added: the smoothed covariance and error there.
        let (after, mut future) = if added_anything(next) {
            before_added(next, &out[k + 1].covariance, &error)
                .ok_or(SmootherError::Singular(k + 1))?
        } else {
            (out[k + 1].covariance, error)
        };

        // Cₖ = Pₖ⁺ Φᵀ (Pₖ₊₁⁻)⁻¹, obtained by solving rather than inverting:
        // Pₖ₊₁⁻ Cᵀ = Φ Pₖ⁺, using the symmetry of both covariances.
        let factor = Cholesky::new(&next.prior).ok_or(SmootherError::Singular(k + 1))?;
        let mut rhs = StateMatrix::zeros();
        next.transition
            .matmul_into(&checkpoints[k].posterior, &mut rhs);
        let gain_transposed = factor.solve(&rhs);
        let gain = gain_transposed.transpose();

        // êₖ = Cₖ (êₖ₊₁ + δₖ₊₁). The correction is *added*, which is the whole
        // difference from the textbook form — see the module docs. It is the
        // full update's, held rows included.
        future += &next.correction;
        future += &next.withheld;
        error = gain.matmul(&future);

        // Pₖˢ = Pₖ⁺ + Cₖ (Pₖ₊₁ˢ − Pₖ₊₁⁻) Cₖᵀ.
        let mut difference = after;
        difference -= &next.prior;
        let mut scratch = StateMatrix::zeros();
        gain.matmul_into(&difference, &mut scratch);
        let mut covariance = checkpoints[k].posterior;
        let mut term = StateMatrix::zeros();
        scratch.mul_transpose_into(&gain, &mut term);
        covariance += &term;
        covariance.symmetrize();

        // A prior can have a Cholesky factor and still be singular to working
        // precision: one whose variances span thirty orders of magnitude, from
        // a forward pass that had all but diverged, leaves the gain as rounding
        // noise. Exactly, the update above takes away no more than `Pₖ⁺` holds,
        // so a variance that comes out below zero by more than rounding is the
        // proof, and the caller is better served by an error than by a variance
        // whose square root is NaN. The `smoother` fuzz target found one.
        let filtered = &checkpoints[k].posterior;
        let usable = (0..N_STATE).all(|i| covariance.data[i][i] >= -ROUNDING * filtered.data[i][i]);
        if !usable {
            return Err(SmootherError::Singular(k + 1));
        }

        let mut state = checkpoints[k].state;
        crate::engine::apply_correction(&mut state, &error);
        out[k] = Smoothed {
            state,
            correction: error,
            covariance,
        };
    }
    Ok(())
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

/// Step the smoothed covariance and error at an epoch back across what it
/// added, to just after its full update: `Gₖ = (Pₖ⁺ − Aₖ)(Pₖ⁺)⁻¹`, then
/// `Pₖ⁺ − Aₖ + Gₖ (Pₖˢ − Pₖ⁺) Gₖᵀ` and `Gₖ êₖ|N`. `None` if the posterior has
/// no Cholesky factor.
fn before_added(
    checkpoint: &Checkpoint,
    smoothed: &StateMatrix,
    error: &StateVector,
) -> Option<(StateMatrix, StateVector)> {
    let mut full = checkpoint.posterior;
    full -= &checkpoint.added;
    // Pₖ⁺ Gᵀ = Pₖ⁺ − Aₖ, both sides symmetric.
    let gain = Cholesky::new(&checkpoint.posterior)?
        .solve(&full)
        .transpose();
    let mut difference = *smoothed;
    difference -= &checkpoint.posterior;
    let mut scratch = StateMatrix::zeros();
    gain.matmul_into(&difference, &mut scratch);
    let mut term = StateMatrix::zeros();
    scratch.mul_transpose_into(&gain, &mut term);
    full += &term;
    full.symmetrize();
    Some((full, gain.matmul(error)))
}

/// How many states the smoother works over, so a caller can size its storage
/// without depending on the feature that sets it.
pub const fn states() -> usize {
    crate::state::N_STATE
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::N_STATE;
    use drifters_core::math::Matrix;

    /// A checkpoint whose covariances and transition are plausible: a prior
    /// larger than the posterior, as an update makes it, and a transition that
    /// is the identity plus a little coupling.
    fn blank() -> Smoothed {
        Smoothed {
            state: NavState::default(),
            correction: StateVector::zeros(),
            covariance: StateMatrix::zeros(),
        }
    }

    fn checkpoint(posterior: f64, prior: f64, correction: f64) -> Checkpoint {
        let mut transition = StateMatrix::identity();
        for i in 0..N_STATE.min(6) {
            transition.data[i][(i + 3) % N_STATE] = 0.1;
        }
        let mut c = StateVector::zeros();
        c[(0, 0)] = correction;
        Checkpoint {
            state: NavState::default(),
            prior: StateMatrix::identity() * prior,
            posterior: StateMatrix::identity() * posterior,
            correction: c,
            transition,
            added: StateMatrix::zeros(),
            withheld: StateVector::zeros(),
        }
    }

    /// A deterministic generator, so a failure is reproducible.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        /// Box–Muller, one value per call.
        fn normal(&mut self) -> f64 {
            let (u, v) = (self.next().max(1e-12), self.next());
            (-2.0 * u.ln()).sqrt() * (core::f64::consts::TAU * v).cos()
        }
    }

    /// How many states the measurement touches.
    const M: usize = 4;
    const EPOCHS: usize = 12;
    const Q_SCALE: f64 = 0.02;
    const R_SCALE: f64 = 0.5;
    const P0_SCALE: f64 = 1.0;

    /// A well-scaled linear system: `Φ = I + 0.05 B`, all states order one.
    ///
    /// Deliberately not the navigation model. The batch equivalence below is
    /// exact only for a linear-Gaussian system, and the navigation
    /// covariances span twelve orders of magnitude between position and
    /// scale-factor states, which would put the check's conditioning in
    /// question rather than the recursion's correctness.
    fn transition() -> StateMatrix {
        let mut phi = StateMatrix::identity();
        for i in 0..N_STATE {
            phi.data[i][(i + 1) % N_STATE] += 0.05;
            phi.data[i][(i + 7) % N_STATE] -= 0.03;
        }
        phi
    }

    /// Run a feedback Kalman filter over the linear system, recording exactly
    /// what [`crate::GinsEngine`] records: the covariance either side of each
    /// update, the correction fed back, and the transition between epochs.
    ///
    /// Returns the checkpoints and, for the objective, each epoch's
    /// innovation.
    fn linear_run() -> ([Checkpoint; EPOCHS], [[f64; M]; EPOCHS]) {
        linear_run_holding(|_| false)
    }

    /// States held by the updates at the epochs [`linear_run_holding`] is told
    /// to hold at. None is measured, so all they learn from an update comes
    /// through their cross-covariances with those that are.
    const HELD: core::ops::Range<usize> = 4..7;

    /// The epochs the runs that hold anything hold at.
    const HOLDING: [usize; 3] = [3, 6, 9];

    fn holding(k: usize) -> bool {
        HOLDING.contains(&k)
    }

    /// [`linear_run`], with the update at each epoch `holds` picks holding
    /// [`HELD`]: a Schmidt update, which zeroes their rows of the gain and
    /// leaves the Joseph covariance for that gain. Records what it held back,
    /// as the engine does.
    fn linear_run_holding(
        holds: impl Fn(usize) -> bool,
    ) -> ([Checkpoint; EPOCHS], [[f64; M]; EPOCHS]) {
        let phi = transition();
        let mut rng = Rng(0x2545_F491_4F6C_DD1D);

        let mut truth = [0.0f64; N_STATE];
        let mut nominal = [0.0f64; N_STATE];
        for t in truth.iter_mut() {
            *t = rng.normal() * P0_SCALE.sqrt();
        }
        let mut p = StateMatrix::identity() * P0_SCALE;

        let mut checkpoints = [Checkpoint {
            state: NavState::default(),
            prior: StateMatrix::zeros(),
            posterior: StateMatrix::zeros(),
            correction: StateVector::zeros(),
            transition: StateMatrix::identity(),
            added: StateMatrix::zeros(),
            withheld: StateVector::zeros(),
        }; EPOCHS];
        let mut innovations = [[0.0; M]; EPOCHS];

        for k in 0..EPOCHS {
            if k > 0 {
                // Truth and nominal both propagate; only truth gets the noise.
                let mut next_truth = [0.0; N_STATE];
                let mut next_nominal = [0.0; N_STATE];
                for i in 0..N_STATE {
                    for j in 0..N_STATE {
                        next_truth[i] += phi.data[i][j] * truth[j];
                        next_nominal[i] += phi.data[i][j] * nominal[j];
                    }
                    next_truth[i] += rng.normal() * Q_SCALE.sqrt();
                }
                truth = next_truth;
                nominal = next_nominal;
                let mut scratch = StateMatrix::zeros();
                phi.matmul_into(&p, &mut scratch);
                scratch.mul_transpose_into(&phi, &mut p);
                for (i, row) in p.data.iter_mut().enumerate() {
                    row[i] += Q_SCALE;
                }
                p.symmetrize();
            }
            let prior = p;

            // Innovation: measured minus predicted, on the first M states.
            let mut nu = [0.0; M];
            for (i, n) in nu.iter_mut().enumerate() {
                *n = truth[i] + rng.normal() * R_SCALE.sqrt() - nominal[i];
            }

            // S = H P Hᵀ + R, the leading M×M block plus R.
            let mut s = Matrix::<M, M>::zeros();
            for i in 0..M {
                for j in 0..M {
                    s[(i, j)] = p.data[i][j];
                }
                s[(i, i)] += R_SCALE;
            }
            // Kᵀ = S⁻¹ H P, so K = P Hᵀ S⁻¹ without forming an inverse.
            let mut hp = Matrix::<M, N_STATE>::zeros();
            for i in 0..M {
                for j in 0..N_STATE {
                    hp[(i, j)] = p.data[i][j];
                }
            }
            let gain_t = Cholesky::new(&s).expect("innovation covariance").solve(&hp);

            let held = |i: usize| holds(k) && HELD.contains(&i);

            // The correction is what the nominal is *too large* by, matching
            // `apply_correction`, which subtracts it. A held state's is kept
            // back.
            let mut correction = StateVector::zeros();
            let mut withheld = StateVector::zeros();
            for i in 0..N_STATE {
                let mut acc = 0.0;
                for m in 0..M {
                    acc += gain_t[(m, i)] * nu[m];
                }
                if held(i) {
                    withheld[(i, 0)] = -acc;
                } else {
                    correction[(i, 0)] = -acc;
                    nominal[i] -= correction[(i, 0)];
                }
            }

            // P⁺ = (I − K H) P, less what that takes from the held states:
            // `K* S K*ᵀ = P Hᵀ S⁻¹ H P` on their block, which the Joseph form
            // for the held gain puts back.
            let mut posterior = p;
            let mut added = StateMatrix::zeros();
            for i in 0..N_STATE {
                for j in 0..N_STATE {
                    let mut acc = 0.0;
                    for m in 0..M {
                        acc += gain_t[(m, i)] * p.data[m][j];
                    }
                    posterior.data[i][j] -= acc;
                    if held(i) && held(j) {
                        added.data[i][j] = acc;
                    }
                }
            }
            added.symmetrize();
            posterior += &added;
            posterior.symmetrize();
            p = posterior;

            checkpoints[k] = Checkpoint {
                state: NavState::default(),
                prior,
                posterior,
                correction,
                transition: if k == 0 { StateMatrix::identity() } else { phi },
                added,
                withheld,
            };
            innovations[k] = nu;
        }
        (checkpoints, innovations)
    }

    /// The smoothed trajectory must be the batch maximum-a-posteriori estimate.
    ///
    /// For a linear-Gaussian system the fixed-interval smoother and the
    /// least-squares fit over the whole run are the *same estimator*, so the
    /// gradient of the batch objective must vanish at the smoother's answer.
    /// Checking the gradient rather than solving the batch problem keeps the
    /// reference independent of the thing being tested and needs no matrix
    /// inversion: with `Q = qI` and `P₀ = p₀I` every weight is a reciprocal.
    ///
    /// This is the strongest statement available about the recursion, and it
    /// is stronger than "the smoother beats the filter": that only bounds the
    /// answer, while this pins it. Nothing published offers a smoothed
    /// reference trajectory for a navigation dataset, and a residual against
    /// the measurements being fitted would pass for a smoother that was
    /// entirely wrong.
    #[test]
    fn the_smoothed_trajectory_is_the_batch_least_squares_solution() {
        let (checkpoints, innovations) = linear_run();
        let mut out = [blank(); EPOCHS];
        smooth(&checkpoints, &mut out).unwrap();
        let phi = transition();

        // e⁻ₖ = eₖ + δₖ, the error before epoch k's update.
        let before = |k: usize| -> StateVector {
            let mut v = out[k].correction;
            v += &checkpoints[k].correction;
            v
        };
        // rₖ = e⁻ₖ₊₁ − Φ eₖ, the dynamics residual across the interval.
        let residual = |k: usize| -> StateVector {
            let mut r = before(k + 1);
            r -= &phi.matmul(&out[k].correction);
            r
        };

        let mut worst: f64 = 0.0;
        let mut scale: f64 = 0.0;
        for (k, innovation) in innovations.iter().enumerate() {
            let e_before = before(k);
            let mut g = StateVector::zeros();

            // Measurement: HᵀR⁻¹(H e⁻ₖ + νₖ), which touches the first M states.
            for (m, nu) in innovation.iter().enumerate() {
                g[(m, 0)] += (e_before[(m, 0)] + nu) / R_SCALE;
            }
            // Prior, at the first epoch only.
            if k == 0 {
                for i in 0..N_STATE {
                    g[(i, 0)] += e_before[(i, 0)] / P0_SCALE;
                }
            }
            // Dynamics, from the interval before and the interval after.
            if k > 0 {
                let r = residual(k - 1);
                for i in 0..N_STATE {
                    g[(i, 0)] += r[(i, 0)] / Q_SCALE;
                }
            }
            if k + 1 < EPOCHS {
                let r = residual(k);
                let pull = phi.transpose().matmul(&r);
                for i in 0..N_STATE {
                    g[(i, 0)] -= pull[(i, 0)] / Q_SCALE;
                    scale = scale.max((pull[(i, 0)] / Q_SCALE).abs());
                }
            }
            for i in 0..N_STATE {
                worst = worst.max(g[(i, 0)].abs());
            }
        }
        assert!(
            scale > 1.0,
            "the objective's terms should be substantial, got {scale:.3e}"
        );
        assert!(
            worst < 1.0e-8 * scale,
            "the smoothed trajectory is not the least-squares optimum: \
             worst gradient {worst:.3e} against a term scale of {scale:.3e}"
        );
    }

    /// Whether the smoothed covariance exceeds the filter's in any direction,
    /// beyond rounding: `Pᶠ − Pˢ` has no Cholesky factor with a millionth of a
    /// millionth added to its diagonal. Every variance here is of order one.
    fn exceeds(filtered: &StateMatrix, smoothed: &StateMatrix) -> bool {
        let mut margin = *filtered;
        margin -= smoothed;
        for (i, row) in margin.data.iter_mut().enumerate() {
            row[i] += 1e-12;
        }
        Cholesky::new(&margin).is_none()
    }

    /// A held update's posterior is not below its prior, and run as though
    /// it were a full update, the recursion leaves the smoothed covariance
    /// above the filter's at the epochs before it. Stepped back across what
    /// the update kept, it does not, at any epoch.
    #[test]
    fn a_held_update_leaves_the_smoothed_covariance_below_the_filters() {
        let (checkpoints, _) = linear_run_holding(holding);
        for &k in &HOLDING {
            assert!(
                exceeds(&checkpoints[k].prior, &checkpoints[k].posterior),
                "the held update at epoch {k} should not shrink the covariance in every direction"
            );
        }

        let mut out = [blank(); EPOCHS];
        smooth(&checkpoints, &mut out).unwrap();
        for (k, (smoothed, filtered)) in out.iter().zip(&checkpoints).enumerate() {
            assert!(
                !exceeds(&filtered.posterior, &smoothed.covariance),
                "epoch {k}: the smoothed covariance exceeds the filter's"
            );
        }

        // Without what each update held back, the bound fails.
        let mut unaware = checkpoints;
        for checkpoint in unaware.iter_mut() {
            checkpoint.added = StateMatrix::zeros();
            checkpoint.withheld = StateVector::zeros();
        }
        smooth(&unaware, &mut out).unwrap();
        let exceeded = out
            .iter()
            .zip(&unaware)
            .filter(|(smoothed, filtered)| exceeds(&filtered.posterior, &smoothed.covariance))
            .count();
        assert!(
            exceeded > 0,
            "a pass that does not know what was held should break the bound here"
        );
    }

    /// The backward pass across a held update is the recursion for a model
    /// in which the full update is followed by a step of covariance `added`
    /// in the held states. That model can be written as checkpoints too: the
    /// held epoch as its full update, then an epoch at the same time with no
    /// update, whose prior is the posterior grown by `added`. The ordinary
    /// recursion over those must give the same answer at every real epoch.
    #[test]
    fn a_held_update_smooths_as_its_full_update_then_a_step_in_the_held_states() {
        let (checkpoints, _) = linear_run_holding(holding);
        let mut out = [blank(); EPOCHS];
        smooth(&checkpoints, &mut out).unwrap();

        const EXPANDED: usize = EPOCHS + HOLDING.len();
        let mut expanded = [checkpoints[0]; EXPANDED];
        // Where each real epoch lands in the expanded run.
        let mut at = [0; EPOCHS];
        let mut n = 0;
        for (k, checkpoint) in checkpoints.iter().enumerate() {
            if holding(k) {
                let mut full = *checkpoint;
                full.posterior -= &checkpoint.added;
                full.correction += &checkpoint.withheld;
                full.added = StateMatrix::zeros();
                full.withheld = StateVector::zeros();
                expanded[n] = full;
                n += 1;
                expanded[n] = Checkpoint {
                    state: checkpoint.state,
                    prior: checkpoint.posterior,
                    posterior: checkpoint.posterior,
                    correction: StateVector::zeros(),
                    transition: StateMatrix::identity(),
                    added: StateMatrix::zeros(),
                    withheld: StateVector::zeros(),
                };
            } else {
                expanded[n] = *checkpoint;
            }
            at[k] = n;
            n += 1;
        }
        assert_eq!(n, EXPANDED);
        let mut reference = [blank(); EXPANDED];
        smooth(&expanded, &mut reference).unwrap();

        let mut worst: f64 = 0.0;
        for (k, smoothed) in out.iter().enumerate() {
            let expected = &reference[at[k]];
            for i in 0..N_STATE {
                worst =
                    worst.max((smoothed.correction[(i, 0)] - expected.correction[(i, 0)]).abs());
                for j in 0..N_STATE {
                    worst = worst.max(
                        (smoothed.covariance.data[i][j] - expected.covariance.data[i][j]).abs(),
                    );
                }
            }
        }
        assert!(
            worst < 1e-12,
            "the two forms differ by as much as {worst:e}"
        );
    }

    #[test]
    fn the_last_epoch_is_the_filters_own_answer() {
        // At the end of the run the smoother has seen exactly what the filter
        // saw, so it must not move.
        let points = [checkpoint(1.0, 2.0, 0.5), checkpoint(1.0, 2.0, 0.5)];
        let mut out = [blank(); 2];
        smooth(&points, &mut out).unwrap();
        assert_eq!(out[1].covariance.data[0][0], points[1].posterior.data[0][0]);
    }

    #[test]
    fn a_correction_the_filter_made_late_moves_the_epoch_before_it() {
        // The whole point. The filter learned something at epoch 1 and the
        // smoother has to carry it back to epoch 0, where the filter could not
        // know it. A recursion that misses the known-input term returns zero
        // here, which is the failure this test exists to catch.
        let points = [checkpoint(1.0, 2.0, 0.0), checkpoint(1.0, 2.0, 3.0)];
        let mut out = [blank(); 2];
        smooth(&points, &mut out).unwrap();
        let moved =
            out[0].state.pva.velocity.to_vec3().norm() + out[0].state.pva.position.height.abs();
        assert!(
            moved > 1.0e-9,
            "the backward correction should have moved epoch 0"
        );
    }

    #[test]
    fn a_run_the_filter_never_corrected_is_left_alone() {
        // No corrections means no information arrived after epoch 0, so there
        // is nothing to carry back and the states must not move.
        let points = [checkpoint(1.0, 2.0, 0.0), checkpoint(1.0, 2.0, 0.0)];
        let mut out = [blank(); 2];
        smooth(&points, &mut out).unwrap();
        assert_eq!(out[0].state.pva.position.height, 0.0);
        assert_eq!(out[0].state.pva.velocity.to_vec3().norm(), 0.0);
    }

    /// A backward pass that improves the states and leaves the covariance
    /// alone passes every other test here: the trajectory is better, the
    /// covariance has not grown, it is still symmetric and positive definite,
    /// and a NEES band wide enough for an ordinarily imperfect filter accepts
    /// the result. Only requiring the covariance to *shrink* catches it.
    ///
    /// It must shrink, because the smoother has strictly more information than
    /// the filter at every epoch but the last.
    #[test]
    fn smoothing_strictly_reduces_the_covariance_where_information_was_added() {
        let mut points = [checkpoint(1.0, 2.5, 0.0); 8];
        for (i, p) in points.iter_mut().enumerate() {
            p.correction[(0, 0)] = 0.1 * i as f64;
        }
        let mut out = [blank(); 8];
        smooth(&points, &mut out).unwrap();
        // Every epoch but the last has future measurements behind it.
        for k in 0..points.len() - 1 {
            let filtered: f64 = (0..N_STATE).map(|i| points[k].posterior.data[i][i]).sum();
            let smoothed: f64 = (0..N_STATE).map(|i| out[k].covariance.data[i][i]).sum();
            assert!(
                smoothed < 0.999 * filtered,
                "epoch {k}: the covariance did not shrink, {filtered:.6} to {smoothed:.6}"
            );
        }
    }

    #[test]
    fn smoothing_never_increases_the_covariance() {
        // `Pᶠ − Pˢ` positive semi-definite is the defining property: a
        // smoother adds information and cannot remove it. Checked on the
        // diagonal, where a violation would show first.
        let mut points = [checkpoint(1.0, 2.5, 0.0); 8];
        for (i, p) in points.iter_mut().enumerate() {
            p.correction[(0, 0)] = 0.1 * i as f64;
        }
        let mut out = [blank(); 8];
        smooth(&points, &mut out).unwrap();
        for (k, s) in out.iter().enumerate() {
            for i in 0..N_STATE {
                let filtered = points[k].posterior.data[i][i];
                assert!(
                    s.covariance.data[i][i] <= filtered + 1.0e-9,
                    "epoch {k} state {i}: smoothed {} exceeds filtered {filtered}",
                    s.covariance.data[i][i]
                );
            }
        }
    }

    #[test]
    fn the_smoothed_covariance_stays_symmetric_and_positive_definite() {
        let mut points = [checkpoint(1.0, 3.0, 0.0); 10];
        for (i, p) in points.iter_mut().enumerate() {
            p.correction[(0, 0)] = 0.2 * i as f64;
        }
        let mut out = [blank(); 10];
        smooth(&points, &mut out).unwrap();
        for (k, s) in out.iter().enumerate() {
            for i in 0..N_STATE {
                for j in 0..N_STATE {
                    let d = (s.covariance.data[i][j] - s.covariance.data[j][i]).abs();
                    assert!(
                        d < 1.0e-12,
                        "epoch {k} is not symmetric at ({i},{j}): {d:e}"
                    );
                }
            }
            assert!(
                Cholesky::new(&s.covariance).is_some(),
                "epoch {k} is not positive definite"
            );
        }
    }

    #[test]
    fn degenerate_input_is_refused_rather_than_producing_a_trajectory() {
        let points = [checkpoint(1.0, 2.0, 0.0), checkpoint(1.0, 2.0, 0.0)];
        let mut one = [blank(); 1];
        assert_eq!(
            smooth(&points, &mut one),
            Err(SmootherError::OutputTooShort)
        );

        // A singular prior means the forward pass had already failed; the
        // smoother says which epoch rather than dividing by zero.
        let mut bad = points;
        bad[1].prior = StateMatrix::zeros();
        let mut out = [blank(); 2];
        assert_eq!(smooth(&bad, &mut out), Err(SmootherError::Singular(1)));

        // An empty run is not an error; there is simply nothing to smooth.
        assert!(smooth(&[], &mut out).is_ok());
    }

    #[test]
    fn a_prior_singular_to_working_precision_is_refused_too() {
        // A prior with a Cholesky factor, but far smaller than the transition
        // carries the posterior before it into, so the gain is large and the
        // step takes away more variance than the epoch holds. A forward pass
        // that had all but diverged does this by rounding; here it is by
        // construction. Either way the answer would be a negative variance.
        let mut points = [checkpoint(1.0, 2.0, 0.0), checkpoint(0.1, 2.0, 0.0)];
        points[1].prior = StateMatrix::identity() * 0.25;
        assert!(Cholesky::new(&points[1].prior).is_some());
        let mut out = [blank(); 2];
        assert_eq!(smooth(&points, &mut out), Err(SmootherError::Singular(1)));
    }
}
