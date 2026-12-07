//! The lift `Λ : M × L → g`, Theorem 4.1 and equations (6)–(9).
//!
//! ```text
//! Λ₁(ξ,u) = (W − B + N) + T⁻¹(G − N)T        (6)
//! Λ₂(ξ,u) = ad^∨_b [Π(Λ₁(ξ,u))]              (7)
//! Λ₃(ξ,u) = t^(ω − b_ω)                      (8)
//! Λ₄(ξ,u) = Sᵀ(ω − b_ω)                      (9)
//! ```
//!
//! # The defining property
//!
//! The EqF requires the system's velocity field to be expressible as a group
//! action rather than as motion on a manifold:
//!
//! ```text
//! D_E|_id φ_ξ(E)[Λ(ξ,u)] = f_u(ξ)
//! ```
//!
//! Pushing the identity of `G` along `Λ` moves the state exactly as (1) says it
//! moves. The equation is checkable numerically, and
//! `the_lift_reproduces_the_system_dynamics` is that check. Every sign in this
//! module follows from it.
//!
//! `Λ₁` carries the navigation dynamics. `Λ₂`, `Λ₃` and `Λ₄` cancel the drag
//! `Λ₁` would otherwise exert on the bias, lever arm, and magnetometer
//! calibration through the state action; those states are constant in (1) and
//! the lift must reproduce that. Their tests are the three "stays constant"
//! assertions, so a sign error in any of them appears as motion in a state that
//! should not move.
//!
//! # Earth rotation stays inside the group
//!
//! In a frame fixed to the Earth, turning at `ω` and with `g₀` the plumb
//! gravity at its origin, a vehicle obeys
//!
//! ```text
//! Ṙ = R(ᴵω − b_ω)^ − ω^R
//! ṗ = v
//! v̇ = R(ᴵa − b_a) + g₀ − 2ω×v − ω×(ω×p)
//! ```
//!
//! Written that way the Coriolis term has twice the coefficient of the
//! attitude term, and no element of `se₂(3)` produces both. The velocity is
//! the wrong coordinate. With `v' = v + ω×p`, the velocity seen from a frame
//! that does not turn but is written on the Earth-fixed axes,
//!
//! ```text
//! ṗ  = v' − ω×p
//! v̇' = R(ᴵa − b_a) + g₀ − ω×v'
//! ```
//!
//! and all three rows now carry the same `−ω^` on the left. That is
//!
//! ```text
//! Ṫ = T(W − B + N) + (G − N)T,    G = (−ω, g₀, 0)^
//! ```
//!
//! the paper's equation with one more constant in `G`, so the system stays
//! group affine and (6)–(9) stand with `G` read this way. [`GlobalFrame`] holds
//! the two constants. `the_lift_reproduces_the_physics_of_a_rotating_frame`
//! checks the result against the first set of equations, in `v`.
//!
//! # The gravity gradient, and Schuler's oscillation
//!
//! `g₀` is right only at the origin. Move a distance `x` over the Earth and
//! gravitation leans back toward the start by `x/R`, which is a horizontal
//! acceleration of `−(g/R) x`. That restoring term is what makes the horizontal
//! errors of an inertial system oscillate with the Schuler period
//! `2π√(R/g)`, 84.4 minutes, and without it they grow as `t²` from a tilt.
//! [`GlobalFrame::gravity_gradient`] adds it:
//!
//! ```text
//! v̇' = R(ᴵa − b_a) + g₀ + Γp − ω×v',    Γ = (g/R) diag(−1, −1, 0)
//! ```
//!
//! The term depends on the state, so a filter with it is **not group affine**
//! and its error dynamics are no longer exactly autonomous. What is lost is of
//! the order of `g/R`, about `1.5 × 10⁻⁶ s⁻²`. The vertical gradient, `+2g/R`,
//! is left out on purpose: it is an instability, and it needs a height aid to
//! hold it.

use drifters_core::F;
use drifters_core::math::{Matrix, Vec3};

use crate::group::{Algebra, State};
use crate::lie::Se23Tangent;

/// The IMU input `u = (ω, a)`, both in the body frame `{I}`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Input {
    /// Gyroscope measurement `ᴵω`, rad/s.
    pub omega: Vec3,
    /// Accelerometer measurement (specific force) `ᴵa`, m/s².
    pub accel: Vec3,
}

impl Input {
    /// Construct from the two measurements.
    #[inline]
    pub const fn new(omega: Vec3, accel: Vec3) -> Self {
        Self { omega, accel }
    }
}

/// What the global frame contributes to the dynamics: the constant element
/// `G = (−ω, g, 0)` of `se₂(3)`.
///
/// With `earth_rate` zero this is the paper's flat, non-rotating Earth, and a
/// bare gravity vector converts to exactly that. With it set, the frame is
/// fixed to the Earth, and the velocity the filter holds is
/// [`group_velocity`](Self::group_velocity) and not the velocity over the
/// ground. See the [module documentation](self).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GlobalFrame {
    /// The constant gravity vector `ᴳg`: `(0, 0, +9.81)` or so in this
    /// project's NED convention. Plumb gravity, so it already includes the
    /// centrifugal term at the origin.
    pub gravity: Vec3,
    /// The frame's rotation rate `ω` in its own axes, rad/s.
    pub earth_rate: Vec3,
    /// The horizontal gravity gradient `g/R`, s⁻². Zero holds gravity constant
    /// and keeps the system group affine. See the [module documentation](self).
    pub gravity_gradient: F,
}

impl GlobalFrame {
    /// A flat frame that does not rotate, as the paper has it.
    #[inline]
    pub const fn flat(gravity: Vec3) -> Self {
        Self {
            gravity,
            earth_rate: Vec3::ZERO,
            gravity_gradient: 0.0,
        }
    }

    /// A frame fixed to an Earth turning at `earth_rate`.
    #[inline]
    pub const fn rotating(gravity: Vec3, earth_rate: Vec3) -> Self {
        Self {
            gravity,
            earth_rate,
            gravity_gradient: 0.0,
        }
    }

    /// This frame with a horizontal gravity gradient `g/R`, s⁻².
    #[inline]
    pub const fn with_gravity_gradient(mut self, gradient: F) -> Self {
        self.gravity_gradient = gradient;
        self
    }

    /// `Γ p`, what the gravity gradient adds to gravity at `position`.
    #[inline]
    pub fn gradient_acceleration(&self, position: Vec3) -> Vec3 {
        Vec3::new(
            -self.gravity_gradient * position.x,
            -self.gravity_gradient * position.y,
            0.0,
        )
    }

    /// Gravity at `position`: `g₀ + Γ p`.
    #[inline]
    pub fn gravity_at(&self, position: Vec3) -> Vec3 {
        self.gravity + self.gradient_acceleration(position)
    }

    /// Whether the frame turns at all.
    #[inline]
    pub fn rotates(&self) -> bool {
        self.earth_rate != Vec3::ZERO
    }

    /// The velocity the group holds, `v' = v + ω×p`, for a velocity `v` over
    /// the ground at `position`.
    #[inline]
    pub fn group_velocity(&self, velocity: Vec3, position: Vec3) -> Vec3 {
        velocity + self.earth_rate.cross(position)
    }

    /// The velocity over the ground, `v = v' − ω×p`, for the group's `v'` at
    /// `position`.
    #[inline]
    pub fn ground_velocity(&self, group_velocity: Vec3, position: Vec3) -> Vec3 {
        group_velocity - self.earth_rate.cross(position)
    }
}

impl From<Vec3> for GlobalFrame {
    #[inline]
    fn from(gravity: Vec3) -> Self {
        Self::flat(gravity)
    }
}

/// The lift `Λ(ξ, u)`, equations (6)–(9).
///
/// `frame` is usually a [`GlobalFrame`]. A bare vector is the constant `ᴳg` of
/// the paper's flat, non-rotating Earth. See the crate docs for why gravity is
/// constant here and not in the ESKF.
pub fn lift(xi: &State, u: &Input, frame: impl Into<GlobalFrame>) -> Algebra {
    let frame = frame.into();
    let earth_rate = frame.earth_rate;
    let gravity = frame.gravity_at(xi.pose.position);
    // (6), in closed form. The 5×5 product T⁻¹(G − N)T collapses because G − N
    // is non-zero only in the columns that meet T's identity corner:
    //
    //     T⁻¹(G − N)T = (−Rᵀω, Rᵀ(g − ω×v), Rᵀ(v − ω×p))^ − N
    //
    // so the two N's cancel and no 5×5 arithmetic survives. `lambda1_literal`
    // evaluates the matrix form and the tests assert the two agree.
    let r_t = xi.pose.rotation.transpose();
    let (velocity, position) = (xi.pose.velocity, xi.pose.position);
    // The body's rate relative to the frame, which is what turns R.
    let rate = u.omega - xi.bias.omega - r_t * earth_rate;
    let c = Se23Tangent::new(
        rate,
        u.accel - xi.bias.nu + r_t * (gravity - earth_rate.cross(velocity)),
        r_t * (velocity - earth_rate.cross(position)),
    );

    Algebra {
        c,
        // (7): ad_b[Π(Λ₁)] — the bias would otherwise be dragged by the
        // se(3) part of Λ₁ through Ad_{B⁻¹} in the state action.
        gamma: xi.bias.bracket(c.pi()),
        // (8): the lever arm rides on Aᵀ, so it needs t^ times the rotational
        // part of Λ₁, the bias-corrected gyro rate less the frame's own.
        delta: xi.lever.cross(rate),
        // (9): the magnetometer calibration rides on Aᵀ S E, so the E-direction
        // has to undo the Aᵀ, in S's frame.
        e: xi.mag.transpose() * rate,
        // The GNSS offset decays toward zero at rates only its model knows, so
        // the filter applies that itself: see `EqFilter::propagate`.
        #[cfg(feature = "gnss-offset")]
        offset: Vec3::ZERO,
    }
}

/// `Λ₁` evaluated as the paper writes it, with explicit `5 × 5` matrices.
///
/// Kept because it is the only direct transcription of (6) in the codebase:
/// [`lift`] ships the collapsed form, and this is what proves the collapse.
/// Not on any hot path.
pub fn lambda1_literal(xi: &State, u: &Input, frame: impl Into<GlobalFrame>) -> Matrix<5, 5> {
    let frame = frame.into();
    let w = Se23Tangent::new(u.omega, u.accel, Vec3::ZERO).wedge();
    let b = Se23Tangent::new(xi.bias.omega, xi.bias.nu, Vec3::ZERO).wedge();
    let g = Se23Tangent::new(
        -frame.earth_rate,
        frame.gravity_at(xi.pose.position),
        Vec3::ZERO,
    )
    .wedge();

    // N is not in se₂(3): its single 1 sits at (3, 4), below the wedge's block.
    // It supplies ṗ = v, which no se₂(3) element can, and cancels out of Λ₁.
    let mut n = Matrix::<5, 5>::zeros();
    n[(3, 4)] = 1.0;

    let t = xi.pose.to_matrix();
    let t_inv = xi.pose.inverse().to_matrix();
    let g_minus_n = g - n;

    w - b + n + t_inv.matmul(&g_minus_n).matmul(&t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use drifters_core::math::{Mat3, Quat};

    use crate::group::{Symmetry, act_state, curve};
    use crate::lie::Se23;

    const GRAVITY: Vec3 = Vec3::new(0.0, 0.0, 9.81);
    /// A rate some four hundred times the Earth's, so that a term missing
    /// from the lift is far above the tolerance of a numerical derivative.
    const SPINNING: GlobalFrame = GlobalFrame::rotating(GRAVITY, Vec3::new(0.012, -0.007, 0.021));

    fn rot(x: F, y: F, z: F) -> Mat3 {
        Quat::from_rotation_vector(Vec3::new(x, y, z)).to_dcm()
    }

    fn state() -> State {
        State {
            pose: Se23::new(
                rot(0.7, 0.1, -0.4),
                Vec3::new(12.0, -3.0, 0.5),
                Vec3::new(100.0, 250.0, -30.0),
            ),
            bias: crate::lie::Se3Tangent::new(
                Vec3::new(1e-3, -2e-3, 5e-4),
                Vec3::new(0.02, -0.01, 0.03),
            ),
            lever: Vec3::new(0.136, -0.301, -0.184),
            mag: rot(0.05, -0.02, 0.3),
            #[cfg(feature = "gnss-offset")]
            offset: Vec3::new(0.6, -1.1, 0.25),
        }
    }

    fn input() -> Input {
        Input::new(Vec3::new(0.05, -0.02, 0.3), Vec3::new(0.2, -0.1, -9.6))
    }

    #[test]
    fn the_closed_form_matches_the_matrix_form_of_equation_6() {
        let (xi, u) = (state(), input());
        let literal = lambda1_literal(&xi, &u, GRAVITY);
        let closed = lift(&xi, &u, GRAVITY).c.wedge();
        for i in 0..5 {
            for j in 0..5 {
                assert_relative_eq!(literal[(i, j)], closed[(i, j)], epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn the_closed_form_holds_in_a_rotating_frame_too() {
        let (xi, u) = (state(), input());
        let literal = lambda1_literal(&xi, &u, SPINNING);
        let closed = lift(&xi, &u, SPINNING).c.wedge();
        for i in 0..5 {
            for j in 0..5 {
                assert_relative_eq!(literal[(i, j)], closed[(i, j)], epsilon = 1e-12);
            }
        }
    }

    /// The whole claim of the module docs, against the equations of motion
    /// as any navigation text writes them: in the velocity over the ground,
    /// with Coriolis at twice the coefficient and the centrifugal term.
    #[test]
    fn the_lift_reproduces_the_physics_of_a_rotating_frame() {
        let (xi, u) = (state(), input());
        let w = SPINNING.earth_rate;
        let lambda = lift(&xi, &u, SPINNING);
        let h = 1e-6;
        let fwd = act_state(&curve(lambda, h), &xi);
        let back = act_state(&curve(lambda, -h), &xi);
        let scale = 1.0 / (2.0 * h);

        let (r, v_group, p) = (xi.pose.rotation, xi.pose.velocity, xi.pose.position);
        let v = SPINNING.ground_velocity(v_group, p);
        let rate = u.omega - xi.bias.omega;

        let r_dot = (fwd.pose.rotation - back.pose.rotation).scaled(scale);
        let expect_r = r.matmul(&rate.skew()) - w.skew().matmul(&r);
        for i in 0..3 {
            for j in 0..3 {
                assert_relative_eq!(r_dot[(i, j)], expect_r[(i, j)], epsilon = 1e-6);
            }
        }

        let ground = |s: &State| SPINNING.ground_velocity(s.pose.velocity, s.pose.position);
        let v_dot = (ground(&fwd) - ground(&back)) * scale;
        let expect_v =
            r * (u.accel - xi.bias.nu) + GRAVITY - w.cross(v) * 2.0 - w.cross(w.cross(p));
        let p_dot = (fwd.pose.position - back.pose.position) * scale;
        for i in 0..3 {
            assert_relative_eq!(v_dot[i], expect_v[i], epsilon = 1e-6);
            assert_relative_eq!(p_dot[i], v[i], epsilon = 1e-6);
        }

        for (a, b) in fwd.bias.to_array().iter().zip(back.bias.to_array().iter()) {
            assert_relative_eq!((a - b) * scale, 0.0, epsilon = 1e-7);
        }
        for i in 0..3 {
            assert_relative_eq!((fwd.lever[i] - back.lever[i]) * scale, 0.0, epsilon = 1e-7);
            for j in 0..3 {
                let moved = (fwd.mag[(i, j)] - back.mag[(i, j)]) * scale;
                assert_relative_eq!(moved, 0.0, epsilon = 1e-7);
            }
        }
    }

    /// Zero rate is not an approximation of the flat frame: it is the flat
    /// frame, to the bit.
    #[test]
    fn a_frame_that_does_not_turn_is_the_flat_one() {
        let (xi, u) = (state(), input());
        let frame = GlobalFrame::rotating(GRAVITY, Vec3::ZERO);
        assert!(!frame.rotates() && SPINNING.rotates());
        assert_eq!(frame, GlobalFrame::from(GRAVITY));
        assert_eq!(
            lift(&xi, &u, frame).to_array(),
            lift(&xi, &u, GRAVITY).to_array()
        );
    }

    /// The lift's defining property, checked numerically:
    ///
    /// ```text
    /// D_E|_id φ_ξ(E)[Λ(ξ,u)] = f_u(ξ)
    /// ```
    ///
    /// The curve differentiated along is first-order accurate, which suffices:
    /// a derivative at the identity depends on nothing beyond the tangent, and
    /// the central difference cancels the second-order term.
    #[test]
    fn the_lift_reproduces_the_system_dynamics() {
        let (xi, u) = (state(), input());
        let lambda = lift(&xi, &u, GRAVITY);
        let h = 1e-6;

        let fwd = act_state(&curve(lambda, h), &xi);
        let back = act_state(&curve(lambda, -h), &xi);

        // Ṫ = T(W − B + N) + (G − N)T, evaluated as 5×5 so that the position
        // row (which N supplies) is covered too.
        let t = xi.pose.to_matrix();
        let mut n = Matrix::<5, 5>::zeros();
        n[(3, 4)] = 1.0;
        let w_b_n =
            Se23Tangent::new(u.omega - xi.bias.omega, u.accel - xi.bias.nu, Vec3::ZERO).wedge() + n;
        let g_n = Se23Tangent::new(Vec3::ZERO, GRAVITY, Vec3::ZERO).wedge() - n;
        let expected = t.matmul(&w_b_n) + g_n.matmul(&t);

        let a = fwd.pose.to_matrix();
        let b = back.pose.to_matrix();
        for i in 0..5 {
            for j in 0..5 {
                let numeric = (a[(i, j)] - b[(i, j)]) / (2.0 * h);
                assert_relative_eq!(numeric, expected[(i, j)], epsilon = 1e-6);
            }
        }

        // Independently, in navigation terms: Ṙ = R(ω − b_ω)^, v̇ = R(a − b_a) + g,
        // ṗ = v. Same content as the block above, but it fails legibly.
        let r_dot = (fwd.pose.rotation - back.pose.rotation).scaled(1.0 / (2.0 * h));
        let expect_r = xi.pose.rotation.matmul(&(u.omega - xi.bias.omega).skew());
        for i in 0..3 {
            for j in 0..3 {
                assert_relative_eq!(r_dot[(i, j)], expect_r[(i, j)], epsilon = 1e-6);
            }
        }
        let v_dot = (fwd.pose.velocity - back.pose.velocity) * (1.0 / (2.0 * h));
        let expect_v = xi.pose.rotation * (u.accel - xi.bias.nu) + GRAVITY;
        let p_dot = (fwd.pose.position - back.pose.position) * (1.0 / (2.0 * h));
        for i in 0..3 {
            assert_relative_eq!(v_dot[i], expect_v[i], epsilon = 1e-6);
            assert_relative_eq!(p_dot[i], xi.pose.velocity[i], epsilon = 1e-6);
        }
    }

    /// `Λ₂`, `Λ₃` and `Λ₄` earn their place here and nowhere else: the biases,
    /// lever arm and magnetometer calibration are constant in (1), so the lift
    /// must move them at exactly zero rate. Drop any one of them and the
    /// corresponding assertion fails while the trajectory still looks fine.
    #[test]
    fn the_calibration_states_do_not_move_under_the_lift() {
        let (xi, u) = (state(), input());
        let lambda = lift(&xi, &u, GRAVITY);
        let h = 1e-6;
        let fwd = act_state(&curve(lambda, h), &xi);
        let back = act_state(&curve(lambda, -h), &xi);
        let scale = 1.0 / (2.0 * h);

        for (a, b) in fwd.bias.to_array().iter().zip(back.bias.to_array().iter()) {
            assert_relative_eq!((a - b) * scale, 0.0, epsilon = 1e-7);
        }
        for i in 0..3 {
            assert_relative_eq!((fwd.lever[i] - back.lever[i]) * scale, 0.0, epsilon = 1e-7);
            for j in 0..3 {
                assert_relative_eq!(
                    (fwd.mag[(i, j)] - back.mag[(i, j)]) * scale,
                    0.0,
                    epsilon = 1e-7
                );
            }
        }
    }

    /// Zeroing each of `Λ₂`, `Λ₃`, `Λ₄` in turn must break the corresponding
    /// invariance. Without this the previous test would still pass if the state
    /// action happened to ignore those components.
    #[test]
    fn each_calibration_term_is_load_bearing() {
        let (xi, u) = (state(), input());
        let lambda = lift(&xi, &u, GRAVITY);
        let h = 1e-6;

        let mut broken = lambda;
        broken.gamma = crate::lie::Se3Tangent::ZERO;
        let drift =
            act_state(&curve(broken, h), &xi).bias - act_state(&curve(broken, -h), &xi).bias;
        assert!(
            drift.to_array().iter().any(|v| v.abs() > 1e-9),
            "Λ₂ = 0 should leave the bias drifting"
        );

        let mut broken = lambda;
        broken.delta = Vec3::ZERO;
        let drift =
            act_state(&curve(broken, h), &xi).lever - act_state(&curve(broken, -h), &xi).lever;
        assert!(
            drift.norm() > 1e-9,
            "Λ₃ = 0 should leave the lever drifting"
        );

        let mut broken = lambda;
        broken.e = Vec3::ZERO;
        let a = act_state(&curve(broken, h), &xi).mag;
        let b = act_state(&curve(broken, -h), &xi).mag;
        assert!(
            (a - b).amax() > 1e-9,
            "Λ₄ = 0 should leave the calibration drifting"
        );
    }

    /// This lift is **not** an equivariant lift, and the obstruction is exactly
    /// one term.
    ///
    /// An equivariant lift would satisfy `Λ(φ(X,ξ), ψ_X(u)) = Ad_{X⁻¹}[Λ(ξ,u)]`
    /// for some action `ψ` on the input space. Two thirds of it does: the input
    /// and the bias enter the dynamics only through `u − b`, so the input must
    /// transform exactly as the bias does,
    ///
    /// ```text
    /// ψ(X, u) = Ad^∨_{B⁻¹}(u − γ)
    /// ```
    ///
    /// and with that the rotational and velocity columns of `Λ₁` transport
    /// correctly. The position column does not: it would additionally require
    /// `a_C = (ω − b_ω) × b_C`, which is a condition on the group element, not
    /// an identity.
    ///
    /// Theorem 4.1 claims only that `Λ` is a lift, not that it is equivariant,
    /// so nothing here contradicts the paper. It does explain why `A_t⁰` depends
    /// on `X̂` rather than being constant.
    #[test]
    fn the_lift_transports_by_the_adjoint_except_in_the_position_column() {
        let (xi, u) = (state(), input());
        let x = Symmetry::new(
            Se23::new(
                rot(0.2, -0.3, 0.5),
                Vec3::new(1.0, -2.0, 0.5),
                Vec3::new(-3.0, 1.5, 2.0),
            ),
            crate::lie::Se3Tangent::new(Vec3::new(0.01, -0.02, 0.03), Vec3::new(0.1, 0.2, -0.3)),
            Vec3::new(0.4, -0.7, 1.1),
            rot(-0.15, 0.25, 0.05),
        );

        // ψ(X, u) = Ad^∨_{B⁻¹}(u − γ) — the bias action of Table III, applied
        // to the input instead.
        let raw = crate::lie::Se3Tangent::new(u.omega, u.accel);
        let shifted = x.b().inverse().adjoint_apply(raw - x.gamma);
        let moved = lift(
            &act_state(&x, &xi),
            &Input::new(shifted.omega, shifted.nu),
            GRAVITY,
        )
        .c;
        let carried = x.c.inverse().adjoint_apply(lift(&xi, &u, GRAVITY).c);

        for i in 0..3 {
            assert_relative_eq!(moved.omega[i], carried.omega[i], epsilon = 1e-9);
            assert_relative_eq!(moved.nu[i], carried.nu[i], epsilon = 1e-9);
        }

        // And the position column differs by exactly Aᵀ[a_C + b_C × (ω − b_ω)].
        let gap = x.a().transpose() * (x.c.velocity + x.c.position.cross(u.omega - xi.bias.omega));
        assert!(
            gap.norm() > 1e-3,
            "the sample must exercise the obstruction"
        );
        for i in 0..3 {
            assert_relative_eq!(moved.rho[i] - carried.rho[i], gap[i], epsilon = 1e-9);
        }
    }
}
