//! Large-deflection (elastica) solution of a printed leaf with an optional rigid stem.
//!
//! The model is nondimensional: unit span, load parameter `α = F·L²/(E·I)`. In the
//! bending plane `x` runs along the relaxed leaf and `w` points away from the pad
//! (the leaf's −Z). `ψ(s)` is the centerline angle at arc length `s`, with
//! `sin ψ = dw/ds`. A frictionless pad pushes the crown along +w. The crown sits on a
//! rigid stem of length `p` that stays normal to the tip. Equilibrium of the
//! inextensible Euler–Bernoulli beam is
//!
//! ```text
//! ψ'' = −α cos ψ,   ψ(0) = 0,   ψ'(1) = κ_L = α p sin ψ_L
//! ```
//!
//! and its first integral is `ψ'² = κ_L² + 2α (sin ψ_L − sin ψ)`. With the
//! curvature `u = ψ'` as the integration variable (`ds = du / (α cos ψ)`), arc
//! length and tip deflection are smooth integrals over `u ∈ [κ_L, κ_0]`. The tip's
//! `x` is `(κ_0 − κ_L)/α` in closed form. The integrals use a fixed composite
//! Gauss–Legendre rule. For a given tip angle, the load is the unique root of
//! `arc(α) = 1`, because `arc` is strictly decreasing. A crown travel is matched on
//! the tip angle. Both roots are found by bracketed Illinois regula falsi.
//!
//! Every loop has a fixed iteration cap. Results depend only on the inputs, so
//! the solve is deterministic. Without a stem this reproduces the classical
//! tip-loaded elastica of Bisshopp and Drucker (1945).

/// Largest solved tip angle. It keeps `cos ψ` well away from zero.
pub const MAX_TIP_ANGLE: f64 = 80.0 * std::f64::consts::PI / 180.0;
/// Uniqueness of the operating equilibrium is screened up to this crown travel
/// (fraction of span). It is above the printed-leaf travel limit.
pub const SCREENED_TRAVEL: f64 = 0.35;

/// 16-point Gauss–Legendre rule on [−1, 1], as symmetric (node, weight) pairs.
const NODES: [(f64, f64); 8] = [
    (0.095_012_509_837_637_44, 0.189_450_610_455_068_5),
    (0.281_603_550_779_258_9, 0.182_603_415_044_923_6),
    (0.458_016_777_657_227_4, 0.169_156_519_395_002_5),
    (0.617_876_244_402_643_8, 0.149_595_988_816_576_7),
    (0.755_404_408_355_003, 0.124_628_971_255_533_9),
    (0.865_631_202_387_831_8, 0.095_158_511_682_492_8),
    (0.944_575_023_073_232_6, 0.062_253_523_938_647_9),
    (0.989_400_934_991_649_9, 0.027_152_459_411_754_1),
];
const PANELS: usize = 8;
const MAX_ITER: usize = 200;
const SCREEN_SAMPLES: usize = 64;

/// One solved equilibrium, nondimensional (span 1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Elastica {
    /// `α = F·L²/(E·I)`.
    pub load: f64,
    /// Tip angle `ψ_L` in radians. The stem turns by the same angle.
    pub tip_angle: f64,
    /// Tip of the neutral axis, `(x, w)`.
    pub tip: [f64; 2],
    /// Crown centre at the end of the stem, `(x, w)`.
    pub crown: [f64; 2],
    /// Root curvature `ψ'(0)`. It is the largest curvature along the span.
    pub root_curvature: f64,
    /// Crown travel along +w from its relaxed position.
    pub travel: f64,
}

impl Elastica {
    /// The unloaded straight leaf.
    pub fn relaxed(stem: f64) -> Self {
        Self {
            load: 0.0,
            tip_angle: 0.0,
            tip: [1.0, 0.0],
            crown: [1.0, -stem],
            root_curvature: 0.0,
            travel: 0.0,
        }
    }

    /// The centerline at `segments + 1` equally spaced arc-length stations,
    /// as `(x, w)`. It is integrated with fixed-step RK4 from the root.
    pub fn centerline(&self, segments: usize) -> Vec<[f64; 2]> {
        let segments = segments.max(1);
        let substeps = 8;
        let h = 1.0 / (segments * substeps) as f64;
        let alpha = self.load;
        let rate = |[_, _, psi, kappa]: [f64; 4]| {
            let (s, c) = psi.sin_cos();
            [c, s, kappa, -alpha * c]
        };
        let mut y = [0.0, 0.0, 0.0, self.root_curvature];
        let mut out = Vec::with_capacity(segments + 1);
        out.push([0.0, 0.0]);
        for _ in 0..segments {
            for _ in 0..substeps {
                let k1 = rate(y);
                let k2 = rate(std::array::from_fn(|i| y[i] + 0.5 * h * k1[i]));
                let k3 = rate(std::array::from_fn(|i| y[i] + 0.5 * h * k2[i]));
                let k4 = rate(std::array::from_fn(|i| y[i] + h * k3[i]));
                y = std::array::from_fn(|i| {
                    y[i] + h / 6.0 * (k1[i] + 2.0 * (k2[i] + k3[i]) + k4[i])
                });
            }
            out.push([y[0], y[1]]);
        }
        out
    }
}

struct Sums {
    arc: f64,
    w: f64,
}

/// Arc length and tip `w` at load `α` and tip angle with sine `sin_tip`. The
/// integration variable is the curvature `u = ψ'`, from `κ_L` at the tip to
/// `κ_0` at the root. Here `ds = du / (α cos ψ)` and
/// `sin ψ = sin ψ_L − (u² − κ_L²)/(2α)`. Both integrands are smooth for
/// `ψ < 90°`, so a stem's small tip curvature leaves no end singularity.
fn sums(load: f64, sin_tip: f64, stem: f64) -> Sums {
    let kl = load * stem * sin_tip;
    let k0 = (kl * kl + 2.0 * load * sin_tip).sqrt();
    let h = (k0 - kl) / PANELS as f64;
    let mut out = Sums { arc: 0.0, w: 0.0 };
    for panel in 0..PANELS {
        let mid = kl + h * (panel as f64 + 0.5);
        for &(node, weight) in &NODES {
            for u in [mid - 0.5 * h * node, mid + 0.5 * h * node] {
                let sin = sin_tip - (u * u - kl * kl) / (2.0 * load);
                let cos = (1.0 - sin * sin).max(0.0).sqrt();
                let term = weight * 0.5 * h / (load * cos);
                out.arc += term;
                out.w += term * sin;
            }
        }
    }
    out
}

/// Illinois regula falsi for an increasing `f` on `[a, b]` with
/// `f(a) < 0 ≤ f(b)`, with a fixed iteration cap.
fn illinois(
    f: impl Fn(f64) -> Option<f64>,
    (mut a, mut fa): (f64, f64),
    (mut b, mut fb): (f64, f64),
) -> Option<f64> {
    if fb == 0.0 {
        return Some(b);
    }
    let mut side = 0;
    for _ in 0..MAX_ITER {
        let falsi = (a * fb - b * fa) / (fb - fa);
        let m = if falsi > a && falsi < b {
            falsi
        } else {
            0.5 * (a + b)
        };
        let fm = f(m)?;
        if fm.abs() <= 1e-14 || b - a <= 4.0 * f64::EPSILON * b.abs() {
            return Some(m);
        }
        if fm > 0.0 {
            b = m;
            fb = fm;
            if side == -1 {
                fa *= 0.5;
            }
            side = -1;
        } else {
            a = m;
            fa = fm;
            if side == 1 {
                fb *= 0.5;
            }
            side = 1;
        }
    }
    None
}

/// The load that makes the arc length one at tip angle `ψ_L`, for `0 < ψ_L`.
fn load_at(tip_angle: f64, stem: f64) -> Option<f64> {
    let (s, c) = tip_angle.sin_cos();
    let excess = |load: f64| {
        let arc = sums(load, s, stem).arc;
        arc.is_finite().then_some(1.0 - arc)
    };
    // With κ_L ≥ 0 the arc is at most 2√(sin ψ_L) / (cos ψ_L √(2α)), so this
    // load has arc ≤ 1. The arc grows without bound as the load vanishes.
    let hi = 2.0 * s / (c * c);
    let f_hi = excess(hi)?;
    let mut lo = hi;
    let mut f_lo = f_hi;
    for _ in 0..MAX_ITER {
        if f_lo < 0.0 {
            break;
        }
        lo *= 0.5;
        f_lo = excess(lo)?;
    }
    if !(f_lo < 0.0 && f_hi >= 0.0) {
        return None;
    }
    illinois(excess, (lo, f_lo), (hi, f_hi))
}

/// The equilibrium with tip angle `ψ_L ∈ [0, MAX_TIP_ANGLE]` and stem length
/// `stem` (span 1). It returns `None` outside that domain or if the solve fails.
pub fn at_angle(tip_angle: f64, stem: f64) -> Option<Elastica> {
    if !(tip_angle.is_finite() && stem.is_finite() && stem >= 0.0)
        || !(0.0..=MAX_TIP_ANGLE).contains(&tip_angle)
    {
        return None;
    }
    if tip_angle == 0.0 {
        return Some(Elastica::relaxed(stem));
    }
    let load = load_at(tip_angle, stem)?;
    let (s, c) = tip_angle.sin_cos();
    let f = sums(load, s, stem);
    let kl = load * stem * s;
    let k0 = (kl * kl + 2.0 * load * s).sqrt();
    // x(1) = ∫ cos ψ ds = (κ_0 − κ_L)/α in closed form.
    let x = (k0 - kl) / load;
    let out = Elastica {
        load,
        tip_angle,
        tip: [x, f.w],
        crown: [x + stem * s, f.w - stem * c],
        root_curvature: k0,
        travel: f.w + stem * (1.0 - c),
    };
    [
        out.load,
        out.tip[0],
        out.tip[1],
        out.root_curvature,
        out.travel,
    ]
    .iter()
    .all(|v| v.is_finite())
    .then_some(out)
}

/// The equilibrium whose crown has moved `travel` (span 1) away from the pad side.
/// A non-positive travel is the relaxed leaf. It returns `None` when the travel
/// cannot be reached below [`MAX_TIP_ANGLE`] or the solve does not converge.
pub fn at_travel(travel: f64, stem: f64) -> Option<Elastica> {
    if !(travel.is_finite() && stem.is_finite() && stem >= 0.0) {
        return None;
    }
    if travel <= 0.0 {
        return Some(Elastica::relaxed(stem));
    }
    let top = at_angle(MAX_TIP_ANGLE, stem)?;
    if top.travel < travel {
        return None;
    }
    let reach = |angle: f64| at_angle(angle, stem).map(|state| state.travel - travel);
    let angle = illinois(reach, (0.0, -travel), (MAX_TIP_ANGLE, top.travel - travel))?;
    at_angle(angle, stem)
}

/// Whether crown travel and load both rise strictly with tip angle up to
/// [`SCREENED_TRAVEL`]. Then each travel has exactly one equilibrium and the
/// tangent stiffness is positive. The check samples the tip angle on a fixed grid.
pub fn unique_up_to_screen(stem: f64) -> bool {
    let mut previous = Elastica::relaxed(stem);
    for i in 1..=SCREEN_SAMPLES {
        let angle = MAX_TIP_ANGLE * i as f64 / SCREEN_SAMPLES as f64;
        let Some(state) = at_angle(angle, stem) else {
            return false;
        };
        if !(state.travel > previous.travel && state.load > previous.load) {
            return false;
        }
        if state.travel >= SCREENED_TRAVEL {
            return true;
        }
        previous = state;
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(actual: f64, expected: f64, tol: f64) {
        assert!(
            (actual - expected).abs() <= tol,
            "{actual} != {expected} (±{tol})"
        );
    }

    /// Tip angle for a given load, by bisection on the monotone load(angle).
    fn at_load(load: f64, stem: f64) -> Elastica {
        let (mut lo, mut hi) = (0.0, MAX_TIP_ANGLE);
        for _ in 0..80 {
            let m = 0.5 * (lo + hi);
            if at_angle(m, stem).unwrap().load < load {
                lo = m;
            } else {
                hi = m;
            }
        }
        at_angle(0.5 * (lo + hi), stem).unwrap()
    }

    #[test]
    fn the_rule_integrates_polynomials_exactly() {
        let weights: f64 = NODES.iter().map(|&(_, w)| 2.0 * w).sum();
        close(weights, 2.0, 1e-14);
        // x^30 is exact on a 16-point rule: ∫_{-1}^{1} x^30 dx = 2/31.
        let moment: f64 = NODES.iter().map(|&(x, w)| 2.0 * w * x.powi(30)).sum();
        close(moment, 2.0 / 31.0, 1e-14);
    }

    /// Bisshopp & Drucker (1945), "Large deflection of cantilever beams",
    /// Q. Appl. Math. 3(3): 272–275, tip-load table. The vertical and horizontal
    /// tip deflections over span, for `PL²/EI` = 1, 2, 5, to the four printed digits.
    #[test]
    fn the_tip_load_elastica_matches_bisshopp_drucker() {
        for (load, vertical, horizontal) in [
            (1.0, 0.3017, 0.0564),
            (2.0, 0.4935, 0.1606),
            (5.0, 0.7138, 0.3876),
        ] {
            let e = at_load(load, 0.0);
            close(e.tip[1], vertical, 5e-5);
            close(1.0 - e.tip[0], horizontal, 5e-5);
        }
    }

    /// Elliptic-integral closed form of the same problem (Gere & Timoshenko,
    /// Mechanics of Materials, §9.9): for tip angle φ, k = √((1 + sin φ)/2),
    /// sin θ₁ = 1/(k√2), √α = K(k) − F(θ₁, k), δ/L = 1 − 2[E(k) − E(θ₁, k)]/√α,
    /// x/L = √(2 sin φ / α). The integrals are evaluated here independently by a
    /// fine midpoint rule.
    #[test]
    fn the_quadrature_matches_the_elliptic_closed_form() {
        let integral = |f: &dyn Fn(f64) -> f64, b: f64| {
            let n = 200_000;
            let h = b / n as f64;
            (0..n).map(|i| f((i as f64 + 0.5) * h) * h).sum::<f64>()
        };
        for degrees in [5.0_f64, 20.0, 40.0, 60.0] {
            let phi = degrees.to_radians();
            let k = ((1.0 + phi.sin()) / 2.0).sqrt();
            let theta = (1.0 / (k * 2f64.sqrt())).asin();
            let ff = |b: f64| integral(&|t: f64| 1.0 / (1.0 - (k * t.sin()).powi(2)).sqrt(), b);
            let ee = |b: f64| integral(&|t: f64| (1.0 - (k * t.sin()).powi(2)).sqrt(), b);
            let sqrt_load = ff(std::f64::consts::FRAC_PI_2) - ff(theta);
            let load = sqrt_load * sqrt_load;
            let vertical = 1.0 - 2.0 * (ee(std::f64::consts::FRAC_PI_2) - ee(theta)) / sqrt_load;
            let horizontal = (2.0 * phi.sin() / load).sqrt();
            let e = at_angle(phi, 0.0).unwrap();
            close(e.load, load, 1e-8 * load.max(1.0));
            close(e.tip[1], vertical, 1e-8);
            close(e.tip[0], horizontal, 1e-8);
        }
    }

    #[test]
    fn small_deflection_reduces_to_the_linear_cantilever() {
        let e = at_travel(1e-4, 0.0).unwrap();
        close(e.load, 3.0 * e.travel, 1e-7);
        close(e.tip_angle, 1.5 * e.travel, 1e-7);
        close(e.root_curvature, e.load, 1e-9);
    }

    #[test]
    fn the_stem_lever_is_consistent_with_the_root_moment() {
        for stem in [0.0, 0.3, 21.0 / 45.0, 1.0] {
            for travel in [0.02, 0.1, 0.2284, 0.3] {
                let e = at_travel(travel, stem).unwrap();
                close(e.travel, travel, 1e-12);
                // Root moment = load × lever arm of the pad force about the root.
                close(e.root_curvature, e.load * e.crown[0], 1e-9);
                // The integrated centerline closes on the quadrature tip.
                let line = e.centerline(32);
                let end = line[32];
                close(end[0], e.tip[0], 1e-8);
                close(end[1], e.tip[1], 1e-8);
                // The crown follows the rigid stem normal to the tip.
                let (s, c) = e.tip_angle.sin_cos();
                close(e.crown[0], e.tip[0] + stem * s, 1e-15);
                close(e.crown[1], e.tip[1] - stem * c, 1e-15);
            }
        }
    }

    #[test]
    fn positions_move_monotonically_with_travel() {
        for stem in [0.0, 21.0 / 45.0, 1.0] {
            let lines: Vec<_> = (0..=30)
                .map(|i| at_travel(0.01 * i as f64, stem).unwrap().centerline(16))
                .collect();
            for pair in lines.windows(2) {
                for (a, b) in pair[0].iter().zip(&pair[1]).skip(1) {
                    assert!(b[0] <= a[0] + 1e-15 && b[1] >= a[1] - 1e-15);
                }
            }
            for line in &lines {
                for pair in line.windows(2) {
                    assert!(pair[1][0] > pair[0][0] && pair[1][1] >= pair[0][1] - 1e-15);
                }
            }
        }
    }

    #[test]
    fn the_supported_stems_have_a_unique_equilibrium() {
        for stem in [0.0, 0.1, 21.0 / 45.0, 1.0] {
            assert!(unique_up_to_screen(stem), "stem {stem}");
        }
    }

    #[test]
    fn unreachable_or_invalid_requests_have_no_equilibrium() {
        assert!(at_travel(5.0, 0.0).is_none());
        assert!(at_travel(f64::NAN, 0.0).is_none());
        assert!(at_angle(MAX_TIP_ANGLE + 0.1, 0.0).is_none());
        assert!(at_angle(0.1, -1.0).is_none());
        assert_eq!(at_travel(-1.0, 0.5), Some(Elastica::relaxed(0.5)));
    }

    #[test]
    fn the_solve_is_deterministic() {
        let a = at_travel(0.2284, 21.0 / 45.0).unwrap();
        let b = at_travel(0.2284, 21.0 / 45.0).unwrap();
        assert_eq!(a, b);
        assert_eq!(a.centerline(32), b.centerline(32));
    }
}
