//! Linearized error dynamics `A_t⁰` (10) and output matrices `C*` (11)–(13).
//!
//! # Everything here is checked against a numerical Jacobian
//!
//! The matrices in the source are printed as block arrays, which do not survive
//! extraction from a PDF: `0₃ₓ₆` and `0₆ₓ₆` differ by one glyph, and a misplaced
//! block yields a filter that runs, converges on easy data and is wrong on hard
//! data. None of these were transcribed.
//!
//! Each was derived from its definition and then checked entry by entry against
//! a central-difference Jacobian of the map it linearizes. The two routes are
//! independent, one algebraic, and one arithmetic over the actual
//! [`crate::group`] actions, and the tests fail if they disagree.
//!
//! Agreements with the printed equation are noted below, as are the
//! disagreements, each with the argument that settles it.
//!
//! # Coordinates
//!
//! The `21` columns are [`crate::group::Algebra`]'s, which is the paper's order:
//!
//! ```text
//!  0.. 3   attitude          9..12   gyro bias
//!  3.. 6   velocity         12..15   accel bias
//!  6.. 9   position         15..18   GNSS lever arm
//!                           18..21   magnetometer calibration
//! ```
//!
//! # What `A_t⁰` is
//!
//! With the origin `ξ°` at the identity of the state space and normal
//! coordinates `ε`, the equivariant error `e = φ(X̂⁻¹, ξ)` obeys
//!
//! ```text
//! ε̇ = A_t⁰ ε + O(|ε|²),   A_t⁰ = Ad_X̂ · ∂/∂ε [ Λ(φ(X̂, ψ(ε)), u) ]|₀
//! ```
//!
//! where `ψ(ε)` is the state at normal coordinates `ε`. This is the form
//! `the_state_matrix_matches_a_numerical_jacobian` differentiates, and it shows
//! why `A_t⁰` depends on `X̂`: see the note on the lift not being equivariant in
//! [`crate::lift`].

use drifters_core::F;
use drifters_core::math::{Mat3, Matrix, Vec3};

use crate::group::{
    Algebra, State, Symmetry, act_direction, act_position, act_state, act_velocity,
};
use crate::lie::Se23Tangent;
use crate::lift::{GlobalFrame, Input};

/// Whether the GNSS position error is a state.
pub const ESTIMATES_GNSS_OFFSET: bool = cfg!(feature = "gnss-offset");

/// Dimension of the state, and the side of [`StateMatrix`]: 21, or 24 with
/// the `gnss-offset` feature.
pub const DIM: usize = if ESTIMATES_GNSS_OFFSET { 24 } else { 21 };

/// Where the GNSS offset's block starts, after the magnetometer calibration's.
#[cfg(feature = "gnss-offset")]
pub const OFFSET: usize = 21;

/// The linearized error-state matrix, `DIM × DIM`.
pub type StateMatrix = Matrix<DIM, DIM>;

/// A linearized output matrix, `3 × DIM`.
pub type OutputMatrix = Matrix<3, DIM>;

/// The linearized error-state matrix `A_t⁰`, equation (10).
///
/// Depends on the observer state `X̂` and the raw input, never on the estimated
/// state separately — `ξ̂ = φ(X̂, ξ°)` is determined by `X̂`.
///
/// # Agreement with the printed equation
///
/// Two of the three named blocks come out exactly as printed:
///
/// ```text
/// ₁A = [[0, 0, 0], [g^, 0, 0], [0, I₃, 0]]
/// ₃A = (Â ᴵω + γ̂_ω)^
/// ```
///
/// `₃A` is the one that pins the sign conventions hardest: the derivation
/// produces `Â(ᴵω − b̂_ω)`, and `b̂_ω = −Âᵀ γ̂_ω` turns that into the paper's
/// `Âω + γ̂_ω` with no freedom left. The block `b̂^` in the (position,
/// gyro-bias) slot is likewise confirmed as the skew of `Ĉ`'s **position**
/// column — the estimated position `p̂`, not the bias, which is
/// six-dimensional and could not fit a `3 × 3` slot.
///
/// # `₂A` needs the bias correction the printed equation omits
///
/// (10) gives `₂A = ad^∨_{(Π(Ad_Ĉ[W] + G))^∨}`, built from the **raw** input
/// `W = (ω, a, 0)`. The derivation gives
///
/// ```text
/// ₂A = ad_{γ̂ + Π(Ad_Ĉ[W] + G)} = ad_{Ad_B̂[Π(Λ̂₁)]}
/// ```
///
/// and the second form is what it means: the `se(3)` part of the lift at the
/// estimate, carried into the global frame. The two differ by `γ̂` alone, so
/// they agree exactly when the observer's bias component is zero — which it is
/// at initialization and never again.
///
/// The paper's own `₃A` is the argument that settles it. `₃A = Âω + γ̂_ω` is
/// the *bias-corrected* rate; a `₂A` built from the raw input applies no such
/// correction, and one filter cannot hold both conventions at once. The
/// numerical Jacobian agrees with the corrected form and disagrees with the
/// printed one by exactly `ad_γ̂`.
///
/// # In a rotating frame
///
/// `G = (−ω, g, 0)` puts `ω` in three places. `ad_G` adds `−ω^` to each pose
/// block of `₁A`, `₂A` takes the new `G` as it stands, and `₃A` becomes the
/// body's rate relative to the frame, `Â ᴵω + γ̂_ω − ω`. The attitude column
/// of the magnetometer row keeps the rate without `ω`.
///
/// # With a gravity gradient
///
/// `g` becomes `g(p̂) = g₀ + Γp̂` wherever it appears, and the gradient adds
/// `Γ δp` to the velocity row of the lift, with `δp = ε₁,ρ − p̂^ ε₁,ω`. Carried
/// through `Ad_X̂`, that reaches the velocity row and, because the bias rides on
/// `Λ₁`, the bias rows too.
pub fn state_matrix(x: &Symmetry, u: &Input, frame: impl Into<GlobalFrame>) -> StateMatrix {
    let mut m = StateMatrix::zeros();
    state_matrix_entries(x, u, frame.into(), |i, j, value| m.data[i][j] = value);
    m
}

/// [`state_matrix`]'s non-zero blocks, entry by entry, for a caller that
/// wants them somewhere other than a dense `f64` matrix — the factored
/// covariance narrows them straight into its own, and a `21 × 21` in `f64`
/// that existed only to be narrowed would be 3 528 bytes on the stack of the
/// path that sets its peak. Every entry not handed over is zero, and no entry
/// is handed over twice.
pub(crate) fn state_matrix_entries(
    x: &Symmetry,
    u: &Input,
    frame: GlobalFrame,
    mut put: impl FnMut(usize, usize, F),
) {
    let earth_rate = frame.earth_rate;
    let gravity = frame.gravity_at(x.c.position);
    let k = frame.gravity_gradient;
    let a = x.a();
    let mut block = |r0: usize, c0: usize, b: &Mat3| {
        for i in 0..3 {
            for j in 0..3 {
                put(r0 + i, c0 + j, b[(i, j)]);
            }
        }
    };

    // ₁A: gravity couples attitude into velocity, velocity integrates into
    // position. The two non-zero blocks of the extended-pose dynamics.
    if k == 0.0 {
        block(3, 0, &gravity.skew());
    }
    block(6, 3, &Mat3::identity());
    // The frame's rotation, on each of the three. Absent rather than zero in
    // a flat frame, so the factored form's sparse square still skips them.
    if frame.rotates() {
        let turn = (-earth_rate).skew();
        block(0, 0, &turn);
        block(3, 3, &turn);
        block(6, 6, &turn);
    }

    // The pose's dependence on the bias. The identity blocks come from the
    // input entering the lift as (ω − b_ω) and (a − b_a); the p̂^ comes from
    // Ad_Ĉ carrying the rotational part into the position column.
    block(0, 9, &Mat3::identity());
    block(3, 12, &Mat3::identity());
    block(6, 9, &x.c.position.skew());

    // ₃A, the bias-corrected rate in the global frame and relative to it, on
    // the lever arm and the magnetometer calibration. The attitude column of
    // the calibration row takes the rate without the frame's share: S's
    // `exp(ε_φ)` meets the `Rᵀω` of the lift and cancels, so an attitude error
    // never reaches the frame's rate.
    let turning = a * u.omega + x.gamma.omega;
    let a3 = (turning - earth_rate).skew();
    block(15, 15, &a3);
    block(18, 18, &a3);
    block(18, 0, &-turning.skew());
    block(18, 9, &Mat3::identity());

    // ₂A, the bias block. W = (ω, a, 0), G = (−ω_ie, g, 0). The γ̂ is the bias
    // correction the printed equation omits — see the doc comment.
    let w = Se23Tangent::new(u.omega, u.accel, Vec3::ZERO);
    let g = Se23Tangent::new(-earth_rate, gravity, Vec3::ZERO);
    let bias = (x.gamma + (x.c.adjoint_apply(w) + g).pi()).ad();
    for i in 0..6 {
        for j in 0..6 {
            put(9 + i, 9 + j, bias[(i, j)]);
        }
    }

    if k != 0.0 {
        gradient_entries(x, gravity, k, &mut put);
    }
}

/// What the gravity gradient adds to [`state_matrix`], and the attitude to
/// velocity block it changes.
///
/// Apart, and not inlined, so that a filter without the gradient does not carry
/// this function's matrices on the stack of the path that sets its peak.
///
/// The gradient reaches the bias rows because the lift's bias component is
/// `b ⊙ Π(Λ₁)`, and `Λ₁` now moves with position.
#[inline(never)]
fn gradient_entries(x: &Symmetry, gravity: Vec3, k: F, put: &mut impl FnMut(usize, usize, F)) {
    let position = x.c.position;
    // Γ, and what it does to an attitude error through δp = −p̂^ ε₁,ω.
    let gamma = Mat3::from_diagonal(&[-k, -k, 0.0]);
    let attitude = gravity.skew() - gamma.matmul(&position.skew());
    for i in 0..3 {
        for j in 0..3 {
            put(3 + i, j, attitude[(i, j)]);
            put(3 + i, 6 + j, gamma[(i, j)]);
        }
    }

    let estimate = act_state(x, &State::default());
    let to_body = estimate.pose.rotation.transpose();
    let column = |push: Vec3| {
        let c = Se23Tangent::new(Vec3::ZERO, to_body * push, Vec3::ZERO);
        let mapped = x
            .adjoint_apply(Algebra {
                c,
                gamma: estimate.bias.bracket(c.pi()),
                ..Algebra::ZERO
            })
            .to_array();
        let mut rows = [0.0; 6];
        for (slot, value) in rows.iter_mut().zip(mapped.iter().skip(9)) {
            *slot = *value;
        }
        rows
    };
    let north = column(Vec3::new(-k, 0.0, 0.0));
    let east = column(Vec3::new(0.0, -k, 0.0));
    // `δp = ε₁,ρ − p̂^ ε₁,ω`, written out for the two axes with a gradient.
    let Vec3 {
        x: px,
        y: py,
        z: pz,
    } = position;
    for (i, (n, e)) in north.iter().zip(&east).enumerate() {
        put(9 + i, 0, -e * pz);
        put(9 + i, 1, n * pz);
        put(9 + i, 2, e * px - n * py);
        put(9 + i, 6, *n);
        put(9 + i, 7, *e);
    }
}

/// The linearized magnetometer output `C*_m`, equation (11).
///
/// ```text
/// C*_m = ᴳm^ [ 0₃ₓ₁₈   ½(ᴳm + Ê y_d)^ ]
/// ```
///
/// `origin` is `ᴳm`, the known magnetic north direction, which is also the
/// output at the error origin. `transported` is `Ê y_d`, the raw measurement
/// carried into the error frame by `ρ_m(X̂⁻¹, ·)` —
/// [`transported_direction`] computes it from the action rather than from a
/// transcription. The two are equal when the estimate is consistent, and the
/// `½` average between them is what buys the third-order output error of
/// van Goor et al.'s Lemma 5.3.
///
/// # This block sits on the magnetometer columns, not the lever-arm ones
///
/// As extracted from the PDF, (11) reads `[0₃ₓ₁₅  ½(…)^  0₃ₓ₃]`, which places
/// the only non-zero block on columns 15..18 — the GNSS lever arm. That cannot
/// be right, and three separate arguments agree:
///
/// - a magnetometer cannot observe a GNSS antenna offset;
/// - (12) and (13) both place the lever arm at 15..18 and use it there,
///   so the ordering is not in question;
/// - the error output works out to `h_m(e) = ᴳm + ᴳm^ ε₄` exactly — the
///   attitude terms cancel against the calibration terms — so the derivative
///   is non-zero in `ε₄` and zero everywhere else.
///
/// It is likely the trailing two blocks swapped in extraction rather than an
/// error in the paper. Either way the numerical Jacobian settles it, and
/// `the_direction_output_matrix_matches_a_numerical_jacobian` is that check.
pub fn direction_output_matrix(origin: Vec3, transported: Vec3) -> OutputMatrix {
    let mut m = OutputMatrix::zeros();
    m.set_block(
        0,
        18,
        &origin.skew().matmul(&((origin + transported) * 0.5).skew()),
    );
    m
}

/// The linearized GNSS position output `C*_p`, equation (12).
///
/// ```text
/// C*_p = [ ½(y_p + b̂ − δ̂)^   0₃ₓ₃   −I₃   0₃ₓ₆   I₃   0₃ₓ₃ ]
/// ```
///
/// Reproduced by the derivation symbol for symbol, including the skew's
/// argument: `origin` is the raw antenna position `ᴳπ`, which is exactly the
/// output at the error origin, and `transported` is `ρ_p(X̂⁻¹, 0) = b̂ − δ̂`,
/// which is the *predicted* antenna position `p̂ + R̂ t̂`. Their difference is
/// the position innovation, so `C*_p ε ≈ −(measured − predicted)`.
pub fn position_output_matrix(origin: Vec3, transported: Vec3) -> OutputMatrix {
    let mut m = OutputMatrix::zeros();
    m.set_block(0, 0, &((origin + transported) * 0.5).skew());
    m.set_block(0, 6, &-Mat3::identity());
    m.set_block(0, 15, &Mat3::identity());
    m
}

/// The linearized output of a point at a known lever arm, `y = p + R ᴵl`,
/// for a position from an aid other than GNSS.
///
/// ```text
/// C*_l = [ ½(y + ŷ)^   0₃ₓ₃   −I₃   0₃ₓ₁₂ ]
/// ```
///
/// Not from the paper, which has only the GNSS antenna, whose lever arm is a
/// state. With `ᴵl` known the output is not equivariant: the pose's action
/// turns `R ᴵl` with the rotation and nothing in the output can absorb that.
/// So this is the plain linearization of `h(φ(X̂, ψ(ε)))` at `ε = 0`, which is
/// `C*_p` without its lever-arm block: an attitude error turns `p + R ᴵl` about
/// the global origin as it turns `p + R t`. `origin` is the measured point and
/// `predicted` is `p̂ + R̂ ᴵl`, and the `½` average makes the attitude block
/// second-order-accurate as in `C*_p`, since the two agree when the estimate
/// is consistent. `a_known_lever_arm_output_matches_a_numerical_jacobian`
/// checks it.
pub fn point_output_matrix(origin: Vec3, predicted: Vec3) -> OutputMatrix {
    let mut m = OutputMatrix::zeros();
    m.set_block(0, 0, &((origin + predicted) * 0.5).skew());
    m.set_block(0, 6, &-Mat3::identity());
    m
}

/// The point at `lever_arm` in the body frame, where the estimate puts it:
/// `p̂ + R̂ ᴵl`.
#[inline]
pub fn predicted_point(x: &Symmetry, lever_arm: Vec3) -> Vec3 {
    let estimate = act_state(x, &State::default());
    estimate.pose.position + estimate.pose.rotation * lever_arm
}

/// The linearized GNSS velocity output `C*_v`, equation (13).
///
/// ```text
/// C*_v = [ ½(y_v + â − (Â ᴵω)^ δ̂)^   −I₃   0₃ₓ₉   ᴵω^   0₃ₓ₃ ]
/// ```
///
/// # Both rates are in the global frame
///
/// The paper prints `½(y_v + â − ᴵω^ δ̂)^ … ᴵω^`, with the body-frame rate in
/// both places. It belongs in neither, and `rate` here is `Â ᴵω`.
///
/// **The skew's argument.** It is `ρ_v(X̂⁻¹, 0, ω)`, and evaluating that action
/// gives `â − (Â ᴵω)^ δ̂`. The `½` average is only second-order-accurate if its
/// two arguments coincide when the estimate is consistent, and at consistency
/// `â = v̂` and `δ̂ = −R̂ ᴵt`, so
///
/// ```text
/// â − (Â ᴵω)^ δ̂ = v̂ + (R̂ ᴵω) × (R̂ ᴵt) = v̂ + R̂ ᴵω^ ᴵt = ᴳν = y_v   ✓
/// ```
///
/// whereas `â − ᴵω^ δ̂ = v̂ + ᴵω × R̂ t̂` does not reduce to `ᴳν` — it crosses a
/// body-frame rate with a global-frame lever arm.
///
/// **The lever-arm block.** `ᴳν = v + R ᴵω^ ᴵt` with `ᴵt = t̂ − Âᵀ ε₃`, so
///
/// ```text
/// ∂ᴳν/∂ε₃ = −R̂ ᴵω^ Âᵀ = −Â ᴵω^ Âᵀ = −(Â ᴵω)^
/// ```
///
/// which is the same missing `Â`, in the same place, for the same reason.
///
/// # Why the test differentiates away from the identity
///
/// `the_velocity_output_matrix_matches_a_numerical_jacobian` differentiates the
/// measurement a real sensor would produce, as a function of the true state, at
/// a **non-identity** `X̂`. At the identity `Â = I` and the two readings are
/// indistinguishable, so the printed form would pass and the error would show
/// only in the closed loop, as a lever arm converging ten times slower than its
/// own covariance claims. This is the definition the filter needs:
/// `C* = −∂y/∂ε`, since the innovation is `transported − y`.
pub fn velocity_output_matrix(origin: Vec3, transported: Vec3, rate: Vec3) -> OutputMatrix {
    let mut m = OutputMatrix::zeros();
    m.set_block(0, 0, &((origin + transported) * 0.5).skew());
    m.set_block(0, 3, &-Mat3::identity());
    m.set_block(0, 15, &rate.skew());
    m
}

/// The raw direction measurement carried into the error frame, `ρ_m(X̂⁻¹, y)`.
#[inline]
pub fn transported_direction(x: &Symmetry, y: Vec3) -> Vec3 {
    act_direction(&x.inverse(), y)
}

/// The predicted antenna position in the error frame, `ρ_p(X̂⁻¹, 0) = b̂ − δ̂`.
#[inline]
pub fn transported_position(x: &Symmetry) -> Vec3 {
    act_position(&x.inverse(), Vec3::ZERO)
}

/// The predicted antenna velocity in the error frame,
/// `ρ_v(X̂⁻¹, 0, ω) = â − (Â ω)^ δ̂`.
#[inline]
pub fn transported_velocity(x: &Symmetry, omega: Vec3) -> Vec3 {
    act_velocity(&x.inverse(), Vec3::ZERO, omega)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use drifters_core::F;
    use drifters_core::math::Quat;

    use crate::group::Algebra;
    use crate::group::{State, act_state, curve, output_direction};
    use crate::lie::{Se3Tangent, Se23};
    use crate::lift::lift;

    const GRAVITY: Vec3 = Vec3::new(0.0, 0.0, 9.81);
    /// Step for the central differences. Large enough that `f(x+h) − f(x−h)`
    /// keeps ten significant digits on values of order `10²`, small enough that
    /// the `O(h²)` truncation stays below that.
    const H: F = 1e-6;

    fn rot(x: F, y: F, z: F) -> Mat3 {
        Quat::from_rotation_vector(Vec3::new(x, y, z)).to_dcm()
    }

    /// A deliberately un-special observer state: no zero blocks, magnitudes
    /// like a vehicle a few hundred meters from its anchor.
    fn observer() -> Symmetry {
        Symmetry::new(
            Se23::new(
                rot(0.12, -0.35, 1.1),
                Vec3::new(12.0, -3.0, 0.5),
                Vec3::new(180.0, -260.0, -35.0),
            ),
            Se3Tangent::new(Vec3::new(2e-3, -1e-3, 4e-3), Vec3::new(0.03, -0.02, 0.05)),
            Vec3::new(0.21, -0.34, 0.17),
            rot(-0.15, 0.25, 0.05),
        )
    }

    fn input() -> Input {
        Input::new(Vec3::new(0.05, -0.02, 0.3), Vec3::new(0.2, -0.1, -9.6))
    }

    /// The state at normal coordinates `ε`, to first order — all a Jacobian at
    /// the origin can see. See [`curve`] for why a true group exponential is
    /// not needed here.
    fn at(eps: &[F; DIM], h: F, x: &Symmetry) -> State {
        let e = Algebra::from_array(eps);
        act_state(&curve(e, h).compose(x), &State::default())
    }

    fn basis(k: usize) -> [F; DIM] {
        let mut e = [0.0; DIM];
        e[k] = 1.0;
        e
    }

    /// Scale-aware: the position column of `A_t⁰` carries entries of order
    /// `p̂ ≈ 300`, where an absolute tolerance would be either meaningless or
    /// unreachable.
    fn assert_close(numeric: F, analytic: F, what: &str, row: usize, col: usize) {
        let tol = 1e-6 * (1.0 + analytic.abs());
        assert!(
            (numeric - analytic).abs() <= tol,
            "{what}[{row},{col}]: numeric {numeric:.9} vs analytic {analytic:.9}"
        );
    }

    /// `A_t⁰ = Ad_X̂ ∂Λ/∂ε`, column by column, against central differences of the
    /// lift composed with the state action.
    ///
    /// This is the test the whole module exists for. It touches every block:
    /// `₁A`, the two identity blocks and `p̂^` in the pose rows, `₂A`, `₃A`
    /// three times, and every zero block in between — a stray non-zero anywhere
    /// fails here.
    #[test]
    fn the_state_matrix_matches_a_numerical_jacobian() {
        let (x, u) = (observer(), input());
        let analytic = state_matrix(&x, &u, GRAVITY);

        for k in 0..DIM {
            let e = basis(k);
            let fwd = lift(&at(&e, H, &x), &u, GRAVITY).to_array();
            let back = lift(&at(&e, -H, &x), &u, GRAVITY).to_array();

            let mut d = [0.0; DIM];
            for i in 0..DIM {
                d[i] = (fwd[i] - back[i]) / (2.0 * H);
            }
            let column = x.adjoint_apply(Algebra::from_array(&d)).to_array();

            for (i, value) in column.iter().enumerate() {
                assert_close(*value, analytic[(i, k)], "A_t0", i, k);
            }
        }
    }

    /// The same Jacobian in a rotating frame, at a rate large enough that any
    /// block missing its share of it fails by orders of magnitude.
    #[test]
    fn the_state_matrix_matches_a_numerical_jacobian_in_a_rotating_frame() {
        let (x, u) = (observer(), input());
        let frame = GlobalFrame::rotating(GRAVITY, Vec3::new(0.012, -0.007, 0.021));
        let analytic = state_matrix(&x, &u, frame);

        for k in 0..DIM {
            let e = basis(k);
            let fwd = lift(&at(&e, H, &x), &u, frame).to_array();
            let back = lift(&at(&e, -H, &x), &u, frame).to_array();

            let mut d = [0.0; DIM];
            for i in 0..DIM {
                d[i] = (fwd[i] - back[i]) / (2.0 * H);
            }
            let column = x.adjoint_apply(Algebra::from_array(&d)).to_array();

            for (i, value) in column.iter().enumerate() {
                assert_close(*value, analytic[(i, k)], "A_t0", i, k);
            }
        }

        let turn = (-frame.earth_rate).skew();
        for block in [0, 3, 6] {
            assert_eq!(analytic.block::<3, 3>(block, block), turn);
        }
    }

    /// The gradient makes the system state dependent, so every block it reaches
    /// is held to the numerical Jacobian, at a gradient large enough to show.
    #[test]
    fn the_state_matrix_matches_a_numerical_jacobian_with_a_gravity_gradient() {
        let (x, u) = (observer(), input());
        let frame = GlobalFrame::rotating(GRAVITY, Vec3::new(0.012, -0.007, 0.021))
            .with_gravity_gradient(2.0e-3);
        let analytic = state_matrix(&x, &u, frame);

        for k in 0..DIM {
            let e = basis(k);
            let fwd = lift(&at(&e, H, &x), &u, frame).to_array();
            let back = lift(&at(&e, -H, &x), &u, frame).to_array();

            let mut d = [0.0; DIM];
            for i in 0..DIM {
                d[i] = (fwd[i] - back[i]) / (2.0 * H);
            }
            let column = x.adjoint_apply(Algebra::from_array(&d)).to_array();

            for (i, value) in column.iter().enumerate() {
                assert_close(*value, analytic[(i, k)], "A_t0", i, k);
            }
        }
    }

    /// A flat frame hands over nothing on the pose diagonal. The factored
    /// covariance's square skips zero entries, and these would be nine rows
    /// of work for nothing on every step of every flat filter.
    #[test]
    fn a_flat_frame_leaves_the_pose_diagonal_alone() {
        let (x, u) = (observer(), input());
        let mut handed_over = 0;
        state_matrix_entries(&x, &u, GRAVITY.into(), |i, j, _| {
            if i < 9 && j < 9 && i / 3 == j / 3 {
                handed_over += 1;
            }
        });
        assert_eq!(handed_over, 0);
    }

    /// The blocks the paper names, checked individually against the assembled
    /// matrix. If a future edit moves a block, this says which one.
    #[test]
    fn the_named_blocks_land_where_the_derivation_puts_them() {
        let (x, u) = (observer(), input());
        let m = state_matrix(&x, &u, GRAVITY);

        // ₁A
        assert_eq!(m.block::<3, 3>(3, 0), GRAVITY.skew());
        assert_eq!(m.block::<3, 3>(6, 3), Mat3::identity());
        // ₃A on the lever arm, the calibration, and the attitude cross-term.
        let a3 = (x.a() * u.omega + x.gamma.omega).skew();
        assert_eq!(m.block::<3, 3>(15, 15), a3);
        assert_eq!(m.block::<3, 3>(18, 18), a3);
        assert_eq!(m.block::<3, 3>(18, 0), -a3);
        // b̂^ is the estimated position, not the bias.
        assert_eq!(m.block::<3, 3>(6, 9), x.c.position.skew());

        // ₂A stated the other way round: the se(3) part of the lift at the
        // estimate, carried into the global frame. Equal to the assembled form
        // because γ̂ = −Ad_B̂ b̂ by the definition of the estimated bias, so the
        // γ̂ term is exactly what turns the raw input into a corrected one.
        let estimate = act_state(&x, &State::default());
        let meaning = x
            .b()
            .adjoint_apply(lift(&estimate, &u, GRAVITY).c.pi())
            .ad();
        for i in 0..6 {
            for j in 0..6 {
                assert_relative_eq!(m[(9 + i, 9 + j)], meaning[(i, j)], epsilon = 1e-12);
            }
        }

        // The bias rows see nothing but ₂A: the pose coupling cancels exactly,
        // because γ̂ + Ad_B̂ b̂ = 0 by the definition of the estimated bias.
        for i in 9..15 {
            for j in (0..9).chain(15..DIM) {
                assert_eq!(m[(i, j)], 0.0, "bias row {i} column {j}");
            }
        }
    }

    /// `₃A` is the block most exposed to a sign convention, so it gets its own
    /// derivation check: `Â ω + γ̂_ω` must equal `Â(ω − b̂_ω)`, the
    /// bias-corrected rate rotated into the global frame.
    #[test]
    fn the_third_block_is_the_bias_corrected_rate_in_the_global_frame() {
        let (x, u) = (observer(), input());
        let estimate = act_state(&x, &State::default());
        let expected = x.a() * (u.omega - estimate.bias.omega);
        let printed = x.a() * u.omega + x.gamma.omega;
        for i in 0..3 {
            assert_relative_eq!(printed[i], expected[i], epsilon = 1e-12);
        }
    }

    /// `C* = ∂(innovation)/∂ε`, differentiating literally what
    /// [`crate::filter::EqFilter::update`] is handed.
    ///
    /// The true state is `ξ(ε) = φ(X̂, ψ(ε))`, the measurement is what a real
    /// sensor would return from it, and the innovation is however that sensor's
    /// update forms it. Nothing about the output map's own coordinates enters,
    /// which is the definition the filter requires.
    ///
    /// The observer is deliberately **not** the identity. At the identity a
    /// body-frame rate and a global-frame rate are the same thing, and a
    /// body-frame rate and a global-frame rate are the same thing, and a
    /// version of this test using `Symmetry::IDENTITY` would pass a `C*_v`
    /// with `ᴵω^` where `(Â ᴵω)^` is needed.
    fn assert_innovation_jacobian<M: Fn(&State) -> Vec3>(
        analytic: &OutputMatrix,
        innovation: M,
        x: &Symmetry,
        what: &str,
    ) {
        for k in 0..DIM {
            let e = basis(k);
            let fwd = innovation(&at(&e, H, x));
            let back = innovation(&at(&e, -H, x));
            for i in 0..3 {
                assert_close((fwd[i] - back[i]) / (2.0 * H), analytic[(i, k)], what, i, k);
            }
        }
    }

    #[test]
    fn the_direction_output_matrix_matches_a_numerical_jacobian() {
        let x = observer();
        let north = Vec3::new(0.48, 0.0, 0.88).normalized();
        let estimate = act_state(&x, &State::default());

        // Consistent measurement: the transported value then equals the origin
        // output, and C* reduces to the plain Jacobian, which is the only case
        // a Jacobian can check.
        let transported = transported_direction(&x, output_direction(&estimate, north));
        let analytic = direction_output_matrix(north, transported);

        // Both the chart δ(y) = ᴳm^ y and the transport are part of what the
        // filter compares, so both belong inside the differentiated quantity.
        assert_innovation_jacobian(
            &analytic,
            |s| north.skew() * transported_direction(&x, output_direction(s, north)),
            &x,
            "C*_m",
        );
        for i in 0..3 {
            for j in 0..18 {
                assert_eq!(analytic[(i, j)], 0.0, "C*_m column {j} should be zero");
            }
        }
        assert!(analytic.block::<3, 3>(0, 18).amax() > 0.1);
    }

    #[test]
    fn the_position_output_matrix_matches_a_numerical_jacobian() {
        let x = observer();
        let transported = transported_position(&x);
        let analytic = position_output_matrix(transported, transported);
        assert_innovation_jacobian(&analytic, |s| transported - antenna_position(s), &x, "C*_p");
    }

    #[test]
    fn a_known_lever_arm_output_matches_a_numerical_jacobian() {
        let x = observer();
        let lever = Vec3::new(1.2, -0.4, -0.9);
        let predicted = predicted_point(&x, lever);
        let analytic = point_output_matrix(predicted, predicted);
        assert_innovation_jacobian(
            &analytic,
            |s| predicted - (s.pose.position + s.pose.rotation * lever),
            &x,
            "C*_l",
        );
        // The GNSS lever arm is not this point's, and neither is anything else.
        for i in 0..3 {
            for j in (3..6).chain(9..DIM) {
                assert_eq!(analytic[(i, j)], 0.0, "C*_l column {j} should be zero");
            }
        }
    }

    /// The test that a body-frame rate would pass at the identity and fails
    /// here. Both the lever-arm block and the skew's argument need `Â ᴵω`.
    #[test]
    fn the_velocity_output_matrix_matches_a_numerical_jacobian() {
        let x = observer();
        let omega = input().omega;
        let transported = transported_velocity(&x, omega);
        let analytic = velocity_output_matrix(transported, transported, x.a() * omega);
        assert_innovation_jacobian(
            &analytic,
            |s| transported - antenna_velocity(s, omega),
            &x,
            "C*_v",
        );

        // And spelled out: the printed body-frame reading is a different matrix.
        assert!(
            (analytic.block::<3, 3>(0, 15) - omega.skew()).amax() > 1e-3,
            "the observer must separate ᴵω from Â ᴵω"
        );
    }

    /// `ᴳπ = p + R t`, the antenna position a GNSS receiver reports.
    fn antenna_position(s: &State) -> Vec3 {
        s.pose.position + s.pose.rotation * s.lever
    }

    /// `ᴳν = v + R ᴵω^ ᴵt`, the antenna velocity.
    fn antenna_velocity(s: &State, omega: Vec3) -> Vec3 {
        s.pose.velocity + s.pose.rotation * omega.cross(s.lever)
    }

    /// The identity that decides the `Â` in `C*_v`'s skew argument, and the
    /// same identity for the other two outputs.
    ///
    /// Build a measurement that is exactly consistent with the estimate, and
    /// the transported measurement must equal the output at the error origin —
    /// otherwise the `½` average is a bias, not a second-order refinement.
    #[test]
    fn the_transported_measurements_agree_with_the_prediction_when_consistent() {
        let x = observer();
        let estimate = act_state(&x, &State::default());
        let omega = input().omega;
        let (r, p, v, t) = (
            estimate.pose.rotation,
            estimate.pose.position,
            estimate.pose.velocity,
            estimate.lever,
        );

        // ᴳπ and ᴳν as the paper constructs them, from the estimate itself.
        let pi = p + r * t;
        let nu = v + r * omega.cross(t);

        for i in 0..3 {
            assert_relative_eq!(transported_position(&x)[i], pi[i], epsilon = 1e-9);
            assert_relative_eq!(transported_velocity(&x, omega)[i], nu[i], epsilon = 1e-9);
        }

        // The printed form of (13) uses the body-frame rate here. It does not
        // reproduce ᴳν, which is what rules it out.
        let printed = x.c.velocity - omega.cross(x.delta);
        assert!(
            (printed - nu).norm() > 1e-3,
            "the sample must distinguish the two readings"
        );

        // And the same for the magnetometer: Ê y_d returns ᴳm.
        let north = Vec3::new(0.48, 0.0, 0.88).normalized();
        let measured = output_direction(&estimate, north);
        let back = transported_direction(&x, measured);
        for i in 0..3 {
            assert_relative_eq!(back[i], north[i], epsilon = 1e-12);
        }
    }
}
