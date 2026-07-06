//! Assembly-motion inference — **M1: mating-axis + contact recognition** for a part PAIR.
//!
//! Given two solids in their MOUNTED (assembled) poses, this module recovers the single
//! physical axis the parts mate along and classifies their contact — the feature-recognition
//! front of the disassembly planner (see `docs/design/assembly-motion-inference.md`). The
//! actual disassembly MOTION SEARCH (straight pull → `[Insert]`, bounded twist search →
//! `[Insert, Twist(θ)]`) is M2/M3 and lives elsewhere; M1 only decides whether a pair has a
//! single, honestly-recognizable mating axis to search along.
//!
//! # Honesty bar (the whole point)
//!
//! Every step prefers a localized give-up over a confident wrong answer:
//!
//! - **No dominant cylinder / ambiguous feature** is caught UPSTREAM by
//!   [`crate::geom::GeometryBackend::measure_mate`] (`E0450`/`E0451`); this module only runs
//!   once each part HAS a resolved dominant mate feature (its axis).
//! - **Axis explains the mate.** The two parts' dominant-feature axes must be COAXIAL
//!   (colinear within tolerance) — a housing/roundover whose axis the mate does not share
//!   fails the gate → [`MateInference::Indeterminate`]. (The stronger proof that a straight
//!   separation actually CLEARS along the axis is the M2 clearance sweep; coaxiality is the
//!   necessary M1 condition.)
//! - **In contact.** A measurable gap → not mated → Indeterminate.
//! - **Sign is physical, not kernel convention.** A kernel cylinder axis is UNORIENTED; the
//!   sign is pinned from geometry (the moving centroid projected on the axis relative to the
//!   static one), so `+θ`/`−θ` is a fact of the parts. Undecidable (no axial offset) →
//!   Indeterminate.
//! - **The start must be possible.** If the as-imported mounted pose already interpenetrates
//!   beyond the tolerance budget, the input is physically [`MateInference::Impossible`] — an
//!   impossible assembled state must never yield a plan.
//!
//! The classification math is pure (no kernel), so it unit-tests with no OCCT; the OCCT
//! integration tests (`crates/datum-occt/tests/motion_infer.rs`) feed it REAL measurements.

use crate::geom::MateMeasurement;

/// A canonically-oriented mating axis recovered for an ordered (static, moving) part pair.
/// [`Self::dir`] is a unit vector pinned to point from the STATIC part toward the MOVING
/// part (the physical extraction sense), so `+θ`/`−θ` about it is a fact of the geometry,
/// not the kernel's arbitrary axis convention; [`Self::loc`] is a point the axis LINE passes
/// through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MatingAxis {
    /// Unit direction, sign-canonicalized static→moving (the retraction/extraction sense).
    pub dir: [f64; 3],
    /// A point on the axis line (mm) — a location on the shared mate axis.
    pub loc: [f64; 3],
}

/// How two mounted parts touch, from a `distance` + `common_volume` measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactClass {
    /// Surfaces touch (min distance within the contact band) with interpenetration within
    /// the tolerance budget — a real mate.
    Contact,
    /// A measurable clearance gap: the parts are apart, so there is no mate to reverse.
    Separated,
    /// Interpenetration beyond the tolerance budget — an impossible mounted pose.
    Interpenetrating,
}

/// Tolerances for pair axis/contact classification. All in mm except [`Self::angle`]
/// (radians) and [`Self::interpenetration`] (mm³). The defaults are conservative heuristics;
/// a caller with a known feature/fit size should tighten them (the whole module is generic
/// over the tolerance so the honesty bar is tunable, never hard-coded).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateTol {
    /// Max angle (radians) between two axis directions still called PARALLEL.
    pub angle: f64,
    /// Max perpendicular distance (mm) between two parallel axis lines still called COLINEAR.
    pub colinear: f64,
    /// Max surface gap (mm) still called CONTACT (min `distance` at/under this is a touch).
    pub contact_gap: f64,
    /// Interpenetration budget (mm³): `common_volume` ABOVE this is an impossible start.
    pub interpenetration: f64,
    /// Min axial separation (mm) of the two centroids for the axis SIGN to be decidable.
    pub min_axial_sep: f64,
}

impl Default for MateTol {
    fn default() -> Self {
        MateTol {
            // 1° — well above kernel axis jitter, far below a meaningful misalignment.
            angle: std::f64::consts::PI / 180.0,
            colinear: 0.2,
            contact_gap: 0.2,
            // A small absolute budget: a clearance fit meshes to ~0 common volume, a real
            // press/overlap to many mm³. A caller should scale this to the feature size.
            interpenetration: 1.0,
            min_axial_sep: 1.0e-3,
        }
    }
}

/// The outcome of M1 mating-axis detection for an ordered `(static, moving)` part pair.
#[derive(Clone, Debug, PartialEq)]
pub enum MateInference {
    /// A single, physically-meaningful mating axis + contact class was recovered.
    Mated {
        /// The sign-canonicalized shared mate axis.
        axis: MatingAxis,
        /// How the two parts touch in the mounted pose (always [`ContactClass::Contact`]
        /// here — the other classes route to `Indeterminate`/`Impossible`).
        contact: ContactClass,
    },
    /// The pair has no honestly-recognizable mating axis (not coaxial / not in contact /
    /// undecidable sign). The tool cannot MEASURE a motion — an Indeterminate (never a
    /// silent guess). Carries the localized E-code + reason the caller attaches to the
    /// part's source span.
    Indeterminate {
        /// The localized diagnostic code (e.g. `E0467`).
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
    /// The as-imported mounted pose is physically IMPOSSIBLE (interpenetrates beyond the
    /// budget). A hard rejection of the INPUT — the parts as given cannot be an assembled
    /// state — distinct from an unmeasurable Indeterminate.
    Impossible {
        /// The localized diagnostic code (`E0472`).
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
}

/// `E0467`: a mounted part pair has no single, honestly-recognizable mating axis.
pub const E_NO_MATING_AXIS: &str = "E0467";
/// `E0472`: a mounted part pair already interpenetrates — an impossible assembled state.
pub const E_INTERPENETRATING_START: &str = "E0472";

// ---- small vector helpers (self-contained; determinism = pure f64 arithmetic) --------

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// A unit vector in the direction of `a`, or `None` if `a` is too short to have a direction
/// (a degenerate/unresolvable axis — an honest give-up, never a fabricated direction). Also
/// rejects any non-finite component.
fn normalized(a: [f64; 3]) -> Option<[f64; 3]> {
    if !a.iter().all(|c| c.is_finite()) {
        return None;
    }
    let n = norm(a);
    if n <= 1.0e-9 {
        return None;
    }
    Some([a[0] / n, a[1] / n, a[2] / n])
}

/// Orient an UNORIENTED axis direction `raw_dir` so it points from the STATIC part toward the
/// MOVING part — the physical extraction sense — making the twist sign a fact of the geometry
/// rather than the kernel's arbitrary convention.
///
/// Returns `None` when the axis is degenerate, OR when the two centroids project to the SAME
/// point on the axis (their axial separation is under `min_axial_sep`): the sign is then
/// geometrically undecidable, an Indeterminate the caller must surface — never a silent guess.
pub fn canonicalize_axis_sign(
    raw_dir: [f64; 3],
    static_centroid: [f64; 3],
    moving_centroid: [f64; 3],
    min_axial_sep: f64,
) -> Option<[f64; 3]> {
    let u = normalized(raw_dir)?;
    // Signed axial separation of the moving centroid past the static one, along `u`.
    let delta = dot(sub(moving_centroid, static_centroid), u);
    if !delta.is_finite() || delta.abs() < min_axial_sep {
        return None; // no axial offset ⇒ the sign is undecidable
    }
    if delta > 0.0 {
        Some(u) // `u` already points static→moving
    } else {
        Some([-u[0], -u[1], -u[2]]) // flip to point static→moving
    }
}

/// Whether two axis LINES (each a direction + a point) are COAXIAL: their directions are
/// parallel or antiparallel within `tol.angle`, AND the lines are colinear (the perpendicular
/// offset between them is within `tol.colinear`). Offset-parallel axes (same direction,
/// different line) and skew axes are NOT coaxial. A degenerate axis is never coaxial.
pub fn axes_coaxial(
    dir_a: [f64; 3],
    loc_a: [f64; 3],
    dir_b: [f64; 3],
    loc_b: [f64; 3],
    tol: &MateTol,
) -> bool {
    let (ua, ub) = match (normalized(dir_a), normalized(dir_b)) {
        (Some(a), Some(b)) => (a, b),
        _ => return false,
    };
    // Parallel or antiparallel: |cos(angle between)| ≥ cos(tol.angle). `.abs()` folds the
    // antiparallel case (a cylinder axis is unoriented) into the parallel one.
    if dot(ua, ub).abs() < tol.angle.cos() {
        return false;
    }
    // Colinear: the component of (loc_b − loc_a) PERPENDICULAR to the (shared) direction is
    // the distance between the two parallel lines; require it within `tol.colinear`.
    let w = sub(loc_b, loc_a);
    let along = dot(w, ua);
    let perp = [
        w[0] - along * ua[0],
        w[1] - along * ua[1],
        w[2] - along * ua[2],
    ];
    norm(perp) <= tol.colinear
}

/// Classify how two mounted solids touch from a `distance` (min surface gap, mm) and a
/// `common_volume` (interference, mm³) measurement. Interpenetration beyond the budget wins
/// (an impossible pose), else a within-band `distance` is [`ContactClass::Contact`], else a
/// measurable gap is [`ContactClass::Separated`].
pub fn classify_contact(distance: f64, common_volume: f64, tol: &MateTol) -> ContactClass {
    if !common_volume.is_finite() || common_volume > tol.interpenetration {
        // A non-finite measurement is treated as the UNSAFE case (impossible), never a pass.
        ContactClass::Interpenetrating
    } else if distance.is_finite() && distance <= tol.contact_gap {
        ContactClass::Contact
    } else {
        ContactClass::Separated
    }
}

/// M1 mating-axis detection for an ordered `(static, moving)` part pair. Inputs are already
/// MEASURED: each part's dominant mate feature ([`MateMeasurement`], carrying its axis), each
/// part's centroid (mm), and the pair's `distance` (min gap, mm) + `common_volume`
/// (interference, mm³). Returns the sign-canonicalized shared mate axis when the pair mates
/// honestly, else a localized [`MateInference::Indeterminate`]/[`MateInference::Impossible`].
///
/// The order of gates is the honesty order: validate the START first (interpenetration),
/// then require the axis to EXPLAIN the mate (coaxial), then CONTACT, then a decidable SIGN.
#[allow(clippy::too_many_arguments)]
pub fn infer_mating_axis(
    static_mate: &MateMeasurement,
    static_centroid: [f64; 3],
    moving_mate: &MateMeasurement,
    moving_centroid: [f64; 3],
    distance: f64,
    common_volume: f64,
    tol: &MateTol,
) -> MateInference {
    // (1) VALIDATE THE START. An already-interpenetrating "mounted" pose is not an assembled
    // state at all — reject the input rather than infer a bogus motion from it.
    let contact = classify_contact(distance, common_volume, tol);
    if contact == ContactClass::Interpenetrating {
        return MateInference::Impossible {
            code: E_INTERPENETRATING_START,
            reason: format!(
                "the mounted pose interpenetrates ({common_volume:.3} mm³ common volume \
                 exceeds the {:.3} mm³ budget) — an impossible assembled state, no motion \
                 can be inferred",
                tol.interpenetration
            ),
        };
    }

    // (2) THE AXIS MUST EXPLAIN THE MATE. Both parts' dominant features must share one axis;
    // a housing/roundover whose axis the mate does not share fails here (the biggest cylinder
    // is not trusted as the mating axis on its own).
    if !axes_coaxial(
        static_mate.axis_dir,
        static_mate.axis_loc,
        moving_mate.axis_dir,
        moving_mate.axis_loc,
        tol,
    ) {
        return MateInference::Indeterminate {
            code: E_NO_MATING_AXIS,
            reason: "the two parts' dominant mate features are not coaxial — the dominant \
                     cylinder does not explain a shared mating axis"
                .to_string(),
        };
    }

    // (3) THE PARTS MUST BE IN CONTACT. A measurable gap means they are not mated.
    if contact == ContactClass::Separated {
        return MateInference::Indeterminate {
            code: E_NO_MATING_AXIS,
            reason: format!(
                "the parts are not in contact ({distance:.3} mm gap exceeds the {:.3} mm \
                 contact band) — no mate along the shared axis",
                tol.contact_gap
            ),
        };
    }

    // (4) PIN THE SIGN FROM GEOMETRY. The shared axis direction (take the static/ground
    // frame's) is oriented static→moving; an undecidable sign (no axial offset) is Indeterminate.
    let dir = match canonicalize_axis_sign(
        static_mate.axis_dir,
        static_centroid,
        moving_centroid,
        tol.min_axial_sep,
    ) {
        Some(d) => d,
        None => {
            return MateInference::Indeterminate {
                code: E_NO_MATING_AXIS,
                reason: "the mating-axis sign is geometrically undecidable — the two parts \
                         have no axial offset to orient the extraction direction"
                    .to_string(),
            };
        }
    };

    MateInference::Mated {
        axis: MatingAxis {
            dir,
            loc: static_mate.axis_loc,
        },
        contact: ContactClass::Contact,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mate(axis_dir: [f64; 3], axis_loc: [f64; 3]) -> MateMeasurement {
        MateMeasurement {
            diameter: 12.0,
            depth: 18.0,
            axis_dir,
            axis_loc,
        }
    }

    // ---- canonicalize_axis_sign -------------------------------------------------------

    #[test]
    fn sign_points_static_to_moving_regardless_of_raw_kernel_orientation() {
        let static_c = [0.0, 0.0, 5.0];
        let moving_c = [0.0, 0.0, 15.0]; // moving is ABOVE the static one along +Z
        // Kernel hands +Z: already static→moving, kept.
        let up = canonicalize_axis_sign([0.0, 0.0, 1.0], static_c, moving_c, 1e-3).unwrap();
        assert!((up[2] - 1.0).abs() < 1e-12, "kept +Z: {up:?}");
        // Kernel hands −Z (the SAME physical axis, opposite convention): FLIPPED to +Z, so
        // the result is a fact of the geometry, not the kernel's arbitrary sign.
        let dn = canonicalize_axis_sign([0.0, 0.0, -1.0], static_c, moving_c, 1e-3).unwrap();
        assert!((dn[2] - 1.0).abs() < 1e-12, "flipped −Z to +Z: {dn:?}");
        assert_eq!(up, dn, "both kernel conventions canonicalize to the same axis");
    }

    #[test]
    fn sign_is_normalized_to_unit_length() {
        let d = canonicalize_axis_sign([0.0, 0.0, 3.0], [0.0, 0.0, 0.0], [0.0, 0.0, 9.0], 1e-3)
            .unwrap();
        assert!((norm(d) - 1.0).abs() < 1e-12, "unit length: {d:?}");
    }

    #[test]
    fn sign_is_undecidable_without_an_axial_offset() {
        // Two centroids that project to the SAME point on the axis (offset is purely
        // PERPENDICULAR to +Z): no axial separation ⇒ the sign cannot be pinned ⇒ None.
        assert_eq!(
            canonicalize_axis_sign([0.0, 0.0, 1.0], [0.0, 0.0, 7.0], [5.0, 5.0, 7.0], 1e-3),
            None
        );
        // A degenerate axis direction has no sign to pin either.
        assert_eq!(
            canonicalize_axis_sign([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 9.0], 1e-3),
            None
        );
    }

    // ---- axes_coaxial -----------------------------------------------------------------

    #[test]
    fn coaxial_true_for_colinear_axes_even_with_different_loc_and_antiparallel_dir() {
        let tol = MateTol::default();
        // Same +Z line, points at different z — colinear.
        assert!(axes_coaxial(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 30.0],
            &tol
        ));
        // Antiparallel but on the SAME line — a cylinder axis is unoriented, so still coaxial.
        assert!(axes_coaxial(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -1.0],
            [0.0, 0.0, 30.0],
            &tol
        ));
    }

    #[test]
    fn coaxial_false_for_offset_parallel_and_for_skew_axes() {
        let tol = MateTol::default();
        // Parallel +Z but the second line is shifted 20 mm in X — NOT colinear.
        assert!(!axes_coaxial(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [20.0, 0.0, 5.0],
            &tol
        ));
        // Skew: +Z vs +X through the same point — not parallel.
        assert!(!axes_coaxial(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            &tol
        ));
    }

    #[test]
    fn coaxial_respects_the_angle_and_colinear_tolerances() {
        let tol = MateTol::default(); // 1°, 0.2 mm
        // 0.5° tilt is within the 1° band and on-line ⇒ coaxial.
        let a = 0.5_f64.to_radians();
        assert!(axes_coaxial(
            [a.sin(), 0.0, a.cos()],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            &tol
        ));
        // 5° tilt exceeds the band ⇒ not coaxial.
        let b = 5.0_f64.to_radians();
        assert!(!axes_coaxial(
            [b.sin(), 0.0, b.cos()],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            &tol
        ));
    }

    // ---- classify_contact -------------------------------------------------------------

    #[test]
    fn contact_separated_and_interpenetrating_classify_by_the_budgets() {
        let tol = MateTol::default(); // gap 0.2 mm, budget 1.0 mm³
        assert_eq!(classify_contact(0.0, 0.0, &tol), ContactClass::Contact);
        assert_eq!(classify_contact(0.1, 0.0, &tol), ContactClass::Contact);
        assert_eq!(classify_contact(2.0, 0.0, &tol), ContactClass::Separated);
        assert_eq!(classify_contact(0.0, 50.0, &tol), ContactClass::Interpenetrating);
        // A non-finite common volume is the UNSAFE case, never a silent Contact/pass.
        assert_eq!(
            classify_contact(0.0, f64::NAN, &tol),
            ContactClass::Interpenetrating
        );
    }

    // ---- infer_mating_axis (the composed gate) ----------------------------------------

    #[test]
    fn infer_recovers_a_signed_axis_for_a_coaxial_contacting_pair() {
        let tol = MateTol::default();
        // Static below (centroid z=5), moving above (z=15), coaxial +Z, touching.
        let out = infer_mating_axis(
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [0.0, 0.0, 5.0],
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 10.0]),
            [0.0, 0.0, 15.0],
            0.0,
            0.0,
            &tol,
        );
        match out {
            MateInference::Mated { axis, contact } => {
                assert_eq!(contact, ContactClass::Contact);
                assert!((axis.dir[2] - 1.0).abs() < 1e-12, "axis is +Z: {:?}", axis.dir);
            }
            other => panic!("expected Mated, got {other:?}"),
        }
    }

    #[test]
    fn infer_rejects_an_interpenetrating_start_as_impossible() {
        let tol = MateTol::default();
        let out = infer_mating_axis(
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [0.0, 0.0, 5.0],
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 2.0]),
            [0.0, 0.0, 7.0],
            0.0,
            900.0, // massive interference
            &tol,
        );
        assert!(
            matches!(out, MateInference::Impossible { code, .. } if code == E_INTERPENETRATING_START),
            "an interpenetrating start is Impossible(E0472), got {out:?}"
        );
    }

    #[test]
    fn infer_is_indeterminate_when_axes_are_not_coaxial() {
        let tol = MateTol::default();
        // Moving axis is offset-parallel (shifted 20 mm in X): the dominant cylinder does not
        // explain a shared axis.
        let out = infer_mating_axis(
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [0.0, 0.0, 5.0],
            &mate([0.0, 0.0, 1.0], [20.0, 0.0, 10.0]),
            [20.0, 0.0, 15.0],
            0.0,
            0.0,
            &tol,
        );
        assert!(
            matches!(out, MateInference::Indeterminate { code, .. } if code == E_NO_MATING_AXIS),
            "non-coaxial ⇒ Indeterminate(E0467), got {out:?}"
        );
    }

    #[test]
    fn infer_is_indeterminate_when_the_parts_are_separated() {
        let tol = MateTol::default();
        // Coaxial but a 5 mm gap: not in contact ⇒ no mate.
        let out = infer_mating_axis(
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [0.0, 0.0, 5.0],
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 10.0]),
            [0.0, 0.0, 20.0],
            5.0,
            0.0,
            &tol,
        );
        assert!(
            matches!(out, MateInference::Indeterminate { code, .. } if code == E_NO_MATING_AXIS),
            "a gap ⇒ Indeterminate(E0467), got {out:?}"
        );
    }

    #[test]
    fn infer_is_indeterminate_when_the_sign_is_undecidable() {
        let tol = MateTol::default();
        // Coaxial + in contact, but the centroids have NO axial offset (both at z=5): the sign
        // cannot be pinned from geometry ⇒ Indeterminate rather than a coin-flip.
        let out = infer_mating_axis(
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [3.0, 0.0, 5.0],
            &mate([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]),
            [-3.0, 0.0, 5.0],
            0.0,
            0.0,
            &tol,
        );
        assert!(
            matches!(out, MateInference::Indeterminate { code, .. } if code == E_NO_MATING_AXIS),
            "an undecidable sign ⇒ Indeterminate(E0467), got {out:?}"
        );
    }
}
