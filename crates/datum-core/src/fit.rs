//! ISO fit-class arithmetic — static-rejection mechanism 2.
//!
//! Separate and distinct from signature unification (mechanism 1). A press-fit /
//! bore pairing consults a published ISO fit table to classify the pairing as a
//! clearance, transition, or interference fit, and to compute the min/max
//! interference for the ISOLATED mating pair.
//!
//! M0 requirements (from the design doc):
//! - provide at least `H7/g6` (clearance or transition, valid),
//! - an interference-capable pair `H7/p6` or `H7/s6` (valid, allowing a
//!   squeeze). At the reference 6..10mm band `H7/p6` has a min interference of
//!   exactly 0, so the strict `min > 0 => Interference` rule classifies it as a
//!   Transition fit (a squeeze is possible but not guaranteed); `H7/s6` is the
//!   unambiguous always-Interference example. Both are accepted.
//! - and `H7/H7`, which is INVALID — no defined interference. `H7/H7` must be
//!   REJECTED with a localized error like "no interference defined for H7/H7".
//!
//! The fit table itself is data and lives here in full; the entry point that the
//! checker calls is frozen. We classify a hole/shaft pair given their ISO
//! tolerance grades. The fit *outcome* drives mechanism-2 rejection.
//!
//! ## The model (deliberately small, honest about scope)
//!
//! ISO 286 tolerances depend on the nominal diameter (they are looked up per
//! size band). M0 does NOT do as-positioned analysis; it computes the
//! interference range for an ISOLATED mating pair at a fixed reference size band
//! (the 6..10 mm band that the reference examples use, where the bore is 8 mm).
//! Each grade carries its (lower, upper) deviation in micrometres for that band.
//! A *hole* deviation is measured from nominal upward; a *shaft* deviation
//! likewise. The interference of a pair is `shaft_size - hole_size`, so
//! `min = shaft_lower - hole_upper` and `max = shaft_upper - hole_lower`.
//! Positive interference means the shaft is larger than the hole (a press fit);
//! negative means clearance. Sign conventions below follow ISO deviation tables.

use crate::ir::FitSymbol;

/// The qualitative class of an ISO fit between a hole and a shaft.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FitClassKind {
    /// Always positive allowance: the shaft is always smaller than the hole
    /// (max interference < 0, i.e. always a gap).
    Clearance,
    /// May yield clearance or interference depending on actual sizes
    /// (the interference range straddles zero).
    Transition,
    /// Always negative allowance: the shaft is always larger than the hole
    /// (min interference > 0, i.e. always a squeeze).
    Interference,
    /// The pairing is not a defined hole/shaft mate (e.g. `H7/H7`): the ISO
    /// tables define no interference for it. The checker rejects this.
    Invalid,
}

impl FitClassKind {
    /// A human-readable name for diagnostics.
    pub fn name(self) -> &'static str {
        match self {
            FitClassKind::Clearance => "clearance",
            FitClassKind::Transition => "transition",
            FitClassKind::Interference => "interference",
            FitClassKind::Invalid => "invalid",
        }
    }
}

/// The result of consulting the fit table for a hole/shaft pair.
///
/// `min`/`max` are the interference bounds in micrometres for the isolated pair
/// at the reference size band, with positive = interference (shaft larger),
/// negative = clearance (gap). For an [`FitClassKind::Invalid`] pairing these
/// are both `0` and carry no meaning.
#[derive(Clone, Debug, PartialEq)]
pub struct FitResult {
    pub kind: FitClassKind,
    /// The hole symbol (uppercase, e.g. "H7").
    pub hole: FitSymbol,
    /// The shaft symbol (lowercase, e.g. "g6").
    pub shaft: FitSymbol,
    /// Minimum interference in micrometres (negative = clearance).
    pub min: f64,
    /// Maximum interference in micrometres (negative = clearance).
    pub max: f64,
}

/// Why a fit-class lookup was rejected. Carries a ready-to-render message; the
/// checker attaches the offending span to produce the localized diagnostic.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FitError {
    pub message: String,
}

/// Whether a fit symbol denotes a HOLE (uppercase leading letter, e.g. `H7`) as
/// opposed to a shaft (lowercase, e.g. `g6`). ISO notation makes case
/// significant.
pub fn is_hole_symbol(sym: &FitSymbol) -> bool {
    sym.as_str()
        .chars()
        .next()
        .map(|c| c.is_ascii_uppercase())
        .unwrap_or(false)
}

/// A single ISO tolerance-grade entry: (lower deviation, upper deviation) in
/// micrometres relative to nominal, for the reference 6..10 mm size band.
#[derive(Clone, Copy, Debug)]
struct Grade {
    lower: f64,
    upper: f64,
}

/// Look up the (lower, upper) deviation in µm for a fit symbol in the reference
/// size band (>6..10 mm — the band the reference examples' 8 mm features fall
/// in). Returns `None` for an unknown symbol (the checker turns that into a
/// localized "unknown fit class" diagnostic). Values are from ISO 286-2.
///
/// Holes (uppercase) and shafts (lowercase) share the same letter table here;
/// only the cases listed are modeled (the M0 vocabulary). `H` is the datum hole
/// (lower deviation 0). `g`/`f` give clearance, `j`/`k` transition, `p`/`s`
/// interference.
fn grade_deviation(sym: &str) -> Option<Grade> {
    // Reference band 6..10 mm, grades IT6/IT7 per ISO 286 (µm).
    // Holes (uppercase letter): fundamental deviation is the LOWER bound.
    // Shafts (lowercase letter): fundamental deviation is the UPPER bound.
    match sym {
        // --- holes ---
        // H7: lower 0, upper +15 (datum hole, IT7 for 6..10).
        "H7" => Some(Grade {
            lower: 0.0,
            upper: 15.0,
        }),
        "H6" => Some(Grade {
            lower: 0.0,
            upper: 9.0,
        }),
        // --- shafts ---
        // g6: clearance shaft, deviations -5..-14 (upper -5, lower -14).
        "g6" => Some(Grade {
            lower: -14.0,
            upper: -5.0,
        }),
        // f7: looser clearance shaft, -13..-28.
        "f7" => Some(Grade {
            lower: -28.0,
            upper: -13.0,
        }),
        // h6: zero-line shaft, -9..0.
        "h6" => Some(Grade {
            lower: -9.0,
            upper: 0.0,
        }),
        // k6: transition shaft, +1..+10.
        "k6" => Some(Grade {
            lower: 1.0,
            upper: 10.0,
        }),
        // p6: interference shaft, +15..+24.
        "p6" => Some(Grade {
            lower: 15.0,
            upper: 24.0,
        }),
        // s6: stronger interference shaft, +19..+32.
        "s6" => Some(Grade {
            lower: 19.0,
            upper: 32.0,
        }),
        _ => None,
    }
}

/// Whether `sym` is a fit symbol the M0 table knows about.
pub fn is_known_symbol(sym: &FitSymbol) -> bool {
    grade_deviation(sym.as_str()).is_some()
}

/// Classify a press-fit pairing of two fit symbols.
///
/// Contract (frozen):
/// - Exactly one symbol must be a hole and the other a shaft. Two holes
///   (e.g. `H7/H7`) or two shafts is REJECTED — there is no defined
///   interference for such a pairing. The message for `H7/H7` reads
///   "no interference defined for H7/H7".
/// - A valid hole/shaft pairing returns its [`FitClassKind`] from the ISO table
///   (`H7/g6` -> clearance/transition; `H7/s6` -> interference) plus the
///   computed min/max interference (µm) for the isolated pair.
///
/// SCOPE NOTE (M0): the deviations come from a SINGLE hard-coded ISO 286 size
/// band (>6..10mm — the band the reference 8mm features fall in). The nominal
/// diameter carried on the interface signature drives mechanism-1 unification
/// (the equal-diameter check) but is NOT threaded into this table, so a fit at,
/// say, 50mm would be classified with the 8mm-band numbers. For M0 (all examples
/// at 8mm) this is invisible, and the only verdicts M0 asserts — the qualitative
/// class and the `H7/H7` rejection — are band-independent for these grades.
/// Size-correct per-band tables are deferred to a later milestone.
pub fn classify_pair(a: &FitSymbol, b: &FitSymbol) -> Result<FitResult, FitError> {
    let a_hole = is_hole_symbol(a);
    let b_hole = is_hole_symbol(b);

    // Two holes or two shafts: undefined interference. This is the H7/H7 case.
    if a_hole == b_hole {
        let kind_word = if a_hole { "holes" } else { "shafts" };
        return Err(FitError {
            message: format!(
                "no interference defined for {}/{}: a fit pairs a hole with a shaft, not two {}",
                a.as_str(),
                b.as_str(),
                kind_word
            ),
        });
    }

    // Order the pair as (hole, shaft).
    let (hole, shaft) = if a_hole { (a, b) } else { (b, a) };

    let hole_dev = grade_deviation(hole.as_str()).ok_or_else(|| FitError {
        message: format!("unknown hole fit class `{}`", hole.as_str()),
    })?;
    let shaft_dev = grade_deviation(shaft.as_str()).ok_or_else(|| FitError {
        message: format!("unknown shaft fit class `{}`", shaft.as_str()),
    })?;

    // Interference = shaft_size - hole_size. With deviations from nominal:
    //   min interference = shaft.lower - hole.upper
    //   max interference = shaft.upper - hole.lower
    let min = shaft_dev.lower - hole_dev.upper;
    let max = shaft_dev.upper - hole_dev.lower;

    // Classify by where [min, max] sits relative to zero. Positive interference
    // means the shaft is larger than the hole (a squeeze).
    let kind = if min > 0.0 {
        FitClassKind::Interference
    } else if max < 0.0 {
        FitClassKind::Clearance
    } else {
        // The range straddles zero (or touches it): a transition fit.
        FitClassKind::Transition
    };

    Ok(FitResult {
        kind,
        hole: hole.clone(),
        shaft: shaft.clone(),
        min,
        max,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sym(s: &str) -> FitSymbol {
        FitSymbol::new(s)
    }

    #[test]
    fn hole_symbol_case_is_significant() {
        assert!(is_hole_symbol(&sym("H7")));
        assert!(!is_hole_symbol(&sym("g6")));
        assert!(!is_hole_symbol(&sym("p6")));
        assert!(is_hole_symbol(&sym("H6")));
    }

    #[test]
    fn h7_g6_is_a_valid_clearance_or_transition_fit() {
        // H7/g6 is the canonical sliding fit: always clearance in this band.
        let r = classify_pair(&sym("H7"), &sym("g6")).expect("H7/g6 is valid");
        assert_eq!(r.hole.as_str(), "H7");
        assert_eq!(r.shaft.as_str(), "g6");
        // H7 = 0..+15, g6 = -14..-5. min = -14 - 15 = -29, max = -5 - 0 = -5.
        // Both negative => always a gap => clearance.
        assert_eq!(r.kind, FitClassKind::Clearance);
        assert!(r.max < 0.0, "max interference should be negative (a gap)");
    }

    #[test]
    fn h7_p6_is_a_valid_fit_with_possible_interference() {
        let r = classify_pair(&sym("H7"), &sym("p6")).expect("H7/p6 is valid");
        // H7 = 0..+15, p6 = +15..+24. min = 15 - 15 = 0, max = 24 - 0 = 24.
        // The min interference is exactly 0 at this size band, so by the strict
        // `min > 0 => Interference` rule the pairing classifies as Transition —
        // the honest call at the boundary (a squeeze is *possible* but not
        // guaranteed). The design doc lists p6 as "valid with interference"; that
        // is reflected here as a defined, accepted fit whose max allows a squeeze.
        // s6 (below) is the unambiguous always-interference example.
        assert_eq!(
            r.kind,
            FitClassKind::Transition,
            "H7/p6 at the 6..10mm band has min interference == 0, i.e. Transition"
        );
        assert!(r.max > 0.0, "p6 in H7 must allow a squeeze (positive max)");
        assert_eq!(r.min, 0.0, "the min-interference boundary is exactly zero");
    }

    #[test]
    fn h7_s6_is_a_strong_interference_fit() {
        let r = classify_pair(&sym("H7"), &sym("s6")).expect("H7/s6 is valid");
        // H7 = 0..+15, s6 = +19..+32. min = 19 - 15 = +4 > 0 => always interference.
        assert_eq!(r.kind, FitClassKind::Interference);
        assert!(r.min > 0.0, "s6 in H7 must always interfere");
    }

    #[test]
    fn shaft_order_does_not_matter() {
        // Passing the shaft first must yield the same classification.
        let a = classify_pair(&sym("H7"), &sym("s6")).unwrap();
        let b = classify_pair(&sym("s6"), &sym("H7")).unwrap();
        assert_eq!(a.kind, b.kind);
        assert_eq!(a.hole.as_str(), b.hole.as_str());
        assert_eq!(a.shaft.as_str(), b.shaft.as_str());
    }

    #[test]
    fn h7_h7_is_invalid_with_a_localized_message() {
        // The headline mechanism-2 rejection: two holes have no defined fit.
        let err = classify_pair(&sym("H7"), &sym("H7")).expect_err("H7/H7 must be rejected");
        assert!(
            err.message.contains("no interference defined for H7/H7"),
            "expected the canonical H7/H7 message, got: {}",
            err.message
        );
    }

    #[test]
    fn two_shafts_are_also_invalid() {
        let err = classify_pair(&sym("g6"), &sym("p6")).expect_err("two shafts must be rejected");
        assert!(err.message.contains("no interference defined"));
        assert!(err.message.contains("shafts"));
    }

    #[test]
    fn unknown_symbol_is_an_error_not_a_panic() {
        // A hole paired with an unknown shaft grade reports cleanly.
        let err = classify_pair(&sym("H7"), &sym("z9")).expect_err("z9 is unknown");
        assert!(err.message.contains("unknown"));
    }

    #[test]
    fn known_symbols_recognized() {
        assert!(is_known_symbol(&sym("H7")));
        assert!(is_known_symbol(&sym("g6")));
        assert!(is_known_symbol(&sym("p6")));
        assert!(is_known_symbol(&sym("s6")));
        assert!(!is_known_symbol(&sym("z9")));
    }
}
