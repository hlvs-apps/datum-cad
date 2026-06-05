//! Involute gear tooth-profile generation (kernel-agnostic, pure f64).
//!
//! Produces the 2D cross-section polygon of a standard full-depth involute gear in
//! the XY plane, centred on the origin, as a closed CCW point loop. The geometry
//! backend extrudes it — straight for a spur gear, with a progressive twist for a
//! helical gear (see [`helix_twist`]). There is NO geometry-kernel dependency here,
//! so the involute math is unit-tested on its own.
//!
//! ## The involute flank
//!
//! A tooth flank is the involute of the base circle (radius `r_b = r_p·cos α`). The
//! half-angle from a tooth's centreline to its flank at radius `r ≥ r_b` is the
//! standard
//!
//! ```text
//!   ψ(r) = π/(2z) + inv(α) − inv(α_r),   inv(x) = tan x − x,   α_r = acos(r_b/r)
//! ```
//!
//! At the pitch circle (`r = r_p`, `α_r = α`) this is `π/(2z)` — half the angular
//! tooth thickness. It DECREASES with radius, so the tooth narrows toward the tip
//! (a real involute tooth), and the flanks of one tooth are `±ψ(r)`. Below the base
//! circle the flank is approximated by a radial line down to the root (dedendum)
//! circle — a true trochoidal root fillet is deferred.
//!
//! Proportions are ISO 53 full-depth: addendum = `module`, dedendum = `1.25·module`.

use std::f64::consts::PI;

/// The involute function `inv(a) = tan(a) − a`.
fn inv(a: f64) -> f64 {
    a.tan() - a
}

/// Key radii of a gear (millimetres): pitch, base, addendum (tip), dedendum (root).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearRadii {
    pub pitch: f64,
    pub base: f64,
    pub addendum: f64,
    pub dedendum: f64,
}

/// The standard full-depth radii for `teeth` teeth of the given `module` (mm) and
/// `pressure_angle` (radians).
pub fn gear_radii(module: f64, teeth: u32, pressure_angle: f64) -> GearRadii {
    let z = teeth.max(1) as f64;
    let pitch = module * z / 2.0;
    GearRadii {
        pitch,
        base: pitch * pressure_angle.cos(),
        addendum: pitch + module,
        dedendum: (pitch - 1.25 * module).max(0.05 * module),
    }
}

/// Generate the closed CCW cross-section polygon (XY, millimetres) of a standard
/// involute gear: `teeth` teeth, `module` mm, `pressure_angle` rad. Returns the
/// `(x, y)` vertices in counter-clockwise order; the caller closes the loop. The
/// loop is a simple (non-self-intersecting) polygon for standard proportions.
pub fn involute_profile(module: f64, teeth: u32, pressure_angle: f64) -> Vec<(f64, f64)> {
    let teeth = teeth.max(1);
    let z = teeth as f64;
    let r = gear_radii(module, teeth, pressure_angle);
    let half_pitch = PI / (2.0 * z); // half tooth-thickness angle at the pitch circle
    let inv_a = inv(pressure_angle);

    // Half-angle from a tooth centreline to its flank at radius `rad` (>= base).
    let psi = |rad: f64| -> f64 {
        let c = (r.base / rad).clamp(-1.0, 1.0);
        let a_r = c.acos(); // pressure angle at this radius
        half_pitch + inv_a - inv(a_r)
    };

    let r_start = r.base.max(r.dedendum); // the involute exists only at r >= base
    let n_flank = 14; // samples along each involute flank
    let n_tip = 4; // segments across the tip land arc
    let n_root = 3; // segments across the root gap arc

    // Radii sampled root->tip along a flank.
    let flank_radii: Vec<f64> = (0..=n_flank)
        .map(|i| r_start + (r.addendum - r_start) * (i as f64 / n_flank as f64))
        .collect();

    let ang_pitch = 2.0 * PI / z;
    let polar = |rad: f64, a: f64| (rad * a.cos(), rad * a.sin());
    let mut pts: Vec<(f64, f64)> = Vec::new();

    for k in 0..teeth {
        let theta = k as f64 * ang_pitch; // this tooth's centreline angle
        let psi_root = psi(r_start).max(0.0);
        let psi_tip = psi(r.addendum);

        // Leading (−) flank, root -> tip: polar angle theta − ψ(r), increasing.
        if r.dedendum < r_start {
            pts.push(polar(r.dedendum, theta - psi_root)); // radial root point
        }
        for &rad in &flank_radii {
            let p = psi(rad);
            if p <= 0.0 {
                break; // pointed tooth: flanks already met
            }
            pts.push(polar(rad, theta - p));
        }
        // Tip land arc: interior points from −ψ_tip to +ψ_tip at the tip radius.
        if psi_tip > 0.0 {
            for i in 1..n_tip {
                let a = -psi_tip + 2.0 * psi_tip * (i as f64 / n_tip as f64);
                pts.push(polar(r.addendum, theta + a));
            }
        }
        // Trailing (+) flank, tip -> root: polar angle theta + ψ(r), increasing.
        for &rad in flank_radii.iter().rev() {
            let p = psi(rad);
            if p <= 0.0 {
                continue;
            }
            pts.push(polar(rad, theta + p));
        }
        if r.dedendum < r_start {
            pts.push(polar(r.dedendum, theta + psi_root)); // radial root point
        }
        // Root gap arc to the next tooth's leading-flank root.
        let next = (k + 1) as f64 * ang_pitch;
        let from = theta + psi_root;
        let to = next - psi_root;
        for i in 1..n_root {
            let a = from + (to - from) * (i as f64 / n_root as f64);
            pts.push(polar(r.dedendum, a));
        }
    }
    pts
}

/// The total twist (radians) a helical gear's profile rotates over its face
/// `width` (mm) for a `helix_angle` (rad, measured from the axis) at the pitch
/// radius: `width · tan(β) / r_pitch`. Zero helix → zero twist (a spur gear).
pub fn helix_twist(width: f64, helix_angle: f64, pitch_radius: f64) -> f64 {
    if pitch_radius <= 0.0 {
        return 0.0;
    }
    width * helix_angle.tan() / pitch_radius
}

#[cfg(test)]
mod tests {
    use super::*;

    const PA: f64 = 20.0 * PI / 180.0;

    #[test]
    fn radii_follow_the_iso_full_depth_proportions() {
        // module 2mm, 17 teeth, 20°: r_p = 17, r_a = 19, r_f = 17 - 2.5 = 14.5,
        // r_b = 17·cos20° ≈ 15.97.
        let r = gear_radii(2.0, 17, PA);
        assert!((r.pitch - 17.0).abs() < 1e-9);
        assert!((r.addendum - 19.0).abs() < 1e-9);
        assert!((r.dedendum - 14.5).abs() < 1e-9);
        assert!((r.base - 17.0 * PA.cos()).abs() < 1e-9);
    }

    #[test]
    fn profile_is_finite_and_bounded_by_the_root_and_tip_radii() {
        let pts = involute_profile(2.0, 17, PA);
        assert!(pts.len() > 17 * 4, "a toothed profile has many points");
        let r = gear_radii(2.0, 17, PA);
        for (x, y) in &pts {
            assert!(x.is_finite() && y.is_finite(), "no NaN/Inf in the profile");
            let rad = (x * x + y * y).sqrt();
            assert!(
                rad >= r.dedendum - 1e-6 && rad <= r.addendum + 1e-6,
                "every point lies between the root ({}) and tip ({}) radii, got {rad}",
                r.dedendum,
                r.addendum
            );
        }
    }

    #[test]
    fn the_profile_has_exactly_one_radial_maximum_per_tooth() {
        // Each tooth contributes one tip (a local maximum in radius). Counting the
        // radial maxima of the closed loop must equal the tooth count.
        let teeth = 17u32;
        let pts = involute_profile(2.0, teeth, PA);
        let n = pts.len();
        let rad = |i: usize| {
            let (x, y) = pts[i % n];
            (x * x + y * y).sqrt()
        };
        // Count points at (near) the tip radius that are local maxima on the loop.
        let r = gear_radii(2.0, teeth, PA);
        let mut tips = 0usize;
        for i in 0..n {
            let here = rad(i);
            if (here - r.addendum).abs() < 1e-6 {
                // a tip-radius vertex; count the run once by only counting its centre
                let prev = rad(i + n - 1);
                let next = rad(i + 1);
                if here >= prev - 1e-9 && here >= next - 1e-9 && next < here - 1e-9 {
                    tips += 1;
                }
            }
        }
        assert_eq!(tips as u32, teeth, "one tip per tooth, got {tips}");
    }

    #[test]
    fn helix_twist_is_zero_for_a_spur_gear_and_grows_with_width() {
        assert_eq!(helix_twist(6.0, 0.0, 17.0), 0.0);
        let t = helix_twist(6.0, 15.0 * PI / 180.0, 17.0);
        // 6 · tan(15°) / 17 ≈ 6 · 0.2679 / 17 ≈ 0.0946 rad.
        assert!((t - 6.0 * (15.0_f64 * PI / 180.0).tan() / 17.0).abs() < 1e-12);
        assert!(t > 0.0);
        // A wider face twists more.
        assert!(helix_twist(12.0, 15.0 * PI / 180.0, 17.0) > t);
    }

    #[test]
    fn a_finer_module_still_produces_a_valid_bounded_profile() {
        // Guard against blow-ups at small/large parameters.
        for (m, z) in [(1.0, 12u32), (3.0, 40), (0.5, 8), (5.0, 100)] {
            let pts = involute_profile(m, z, PA);
            let r = gear_radii(m, z, PA);
            assert!(!pts.is_empty());
            for (x, y) in &pts {
                let rad = (x * x + y * y).sqrt();
                assert!(rad.is_finite() && rad <= r.addendum + 1e-6 && rad >= r.dedendum - 1e-6);
            }
        }
    }

    #[test]
    fn zero_teeth_silently_clamps_to_one_tooth_profile() {
        // The pure-math layer clamps teeth=0 to 1 (the upper layer rejects it with
        // E0404 before reaching here). Documenting the silent clamp explicitly.
        let pts_zero = involute_profile(2.0, 0, PA);
        let pts_one = involute_profile(2.0, 1, PA);
        assert_eq!(
            pts_zero.len(),
            pts_one.len(),
            "zero-tooth is clamped to 1-tooth profile by the math layer"
        );
    }
}
