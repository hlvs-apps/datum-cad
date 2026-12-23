//! Assembly-motion inference — **M1 mating-axis recognition + M2 straight-separation** for a
//! part PAIR.
//!
//! Given two solids in their MOUNTED (assembled) poses, this module recovers the single
//! physical axis the parts mate along, classifies their contact (**M1** —
//! [`infer_mating_axis`]), and decides whether a STRAIGHT pull along that axis separates
//! them (**M2** — [`straight_separation`]): a clean pull is a SLIP mate (`[Insert]`), a
//! collision is a TRAPPED joint that hands off to the M3 bounded twist search. See
//! `docs/design/assembly-motion-inference.md`. The M3 twist search itself lives elsewhere.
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

use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle, MateMeasurement};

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
        /// The localized diagnostic code (e.g. `E0481`).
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

/// `E0481`: a mounted part pair has no single, honestly-recognizable mating axis.
pub const E_NO_MATING_AXIS: &str = "E0481";
/// `E0472`: a mounted part pair already interpenetrates — an impossible assembled state.
pub const E_INTERPENETRATING_START: &str = "E0472";
/// `E0482`: a mounted pair's STRAIGHT separation along the mating axis could not be
/// confidently decided (assembly-motion inference M2) — a near-contact sample, no kernel,
/// or no safe sampling step establishable within the bounded cap.
pub const E_SEPARATION_INDETERMINATE: &str = "E0482";

/// How many times the SMALLEST engaged mate feature is sub-sampled across its axial extent
/// when deriving the conservative M2 sampling step ([`safe_sample_step`]): a step of
/// `depth / N` lands at least `N` samples inside the thinnest feature, so a trap whose
/// axial extent is that feature cannot hide between two samples. Fixed (determinism).
pub const SAFE_STEP_SUBDIVISIONS: f64 = 4.0;

/// The outcome of the **M2** STRAIGHT-separation test: does a straight pull along the
/// (sign-canonicalized) mating axis separate the moving part from the statics?
///
/// The honesty discipline is the same as M1: a straight pull is only [`Self::Slip`] when
/// every sample of a CONSERVATIVELY-sampled sweep is a confident clear; any near-contact /
/// unmeasured sample, or an un-establishable safe step, is [`Self::Indeterminate`], never a
/// silent "slips".
#[derive(Clone, Debug, PartialEq)]
pub enum SeparationOutcome {
    /// A straight pull along the axis CLEARS: the parts SLIP apart, so the assembly motion
    /// is a single insert down the axis (`[Insert]`).
    Slip {
        /// The sign-canonicalized extraction/insertion axis (static→moving = extraction).
        axis: MatingAxis,
        /// The seating travel (mm) the single insert covers — the retraction distance the
        /// straight pull was proved clear over.
        insert_distance_mm: f64,
    },
    /// A straight pull COLLIDES with a static: the parts are TRAPPED by a non-slip feature
    /// (e.g. a bayonet lug caught under a roof). This is the hand-off to the M3 bounded
    /// twist search — not an error, a different joint class.
    Trapped {
        /// The sign-canonicalized axis the trapped straight pull was tried along (the M3
        /// twist search reuses it as the rotation axis).
        axis: MatingAxis,
    },
    /// The straight separation could not be confidently decided: a near-contact sample, no
    /// kernel, or no safe sampling step establishable within the bounded cap. An honest
    /// Indeterminate — never a silent "slips". Carries the localized E-code + reason the
    /// caller attaches to the part's source span.
    Indeterminate {
        /// The localized diagnostic code (`E0482`).
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
}

/// A CONSERVATIVE sampling step (mm) for the M2 straight-separation sweep, derived from the
/// mating feature's MEASURED axial extents (`feature_depths`, e.g. each part's dominant-mate
/// [`MateMeasurement::depth`]): a fraction ([`SAFE_STEP_SUBDIVISIONS`]) of the SMALLEST
/// engaged depth, and NEVER coarser than the base sweep's flat
/// [`crate::insertion::MAX_SAMPLE_STEP_MM`] ceiling. This is the codex soundness bar's
/// "step bounded by the measured feature size, not a flat 2 mm".
///
/// Returns `None` when NO feature size is usable — an empty slice, or any non-finite /
/// non-positive depth — so the caller routes an un-establishable safe step to
/// [`SeparationOutcome::Indeterminate`] rather than fabricating a coarse step. Pure
/// arithmetic, deterministic in the input depths.
pub fn safe_sample_step(feature_depths: &[f64]) -> Option<f64> {
    let mut smallest = f64::INFINITY;
    for &d in feature_depths {
        if !(d.is_finite() && d > 0.0) {
            return None; // an unmeasured / degenerate feature ⇒ no safe step
        }
        if d < smallest {
            smallest = d;
        }
    }
    if !smallest.is_finite() {
        return None; // empty slice: no feature to bound the step
    }
    let step = smallest / SAFE_STEP_SUBDIVISIONS;
    let capped = step.min(crate::insertion::MAX_SAMPLE_STEP_MM);
    if capped.is_finite() && capped > 0.0 {
        Some(capped)
    } else {
        None
    }
}

/// **M2**: decide whether a STRAIGHT pull along the (sign-canonicalized) mating `axis`
/// separates `moving_seated` from the `statics`.
///
/// Reverses the assembly insert: the moving body is swept from a retracted start (fully
/// clear, `retraction` mm up the extraction axis) DOWN to its seat by
/// [`crate::insertion::conservative_separation_status`], which bounds the inter-sample step
/// by the MEASURED `safe_step` (see [`safe_sample_step`]) — so a thin trapping feature is
/// not tunneled — and treats any near-contact / unmeasured sample, or an un-establishable
/// safe step, as `Indeterminate` (never a silent clear).
///
///  - CLEARS ⇒ [`SeparationOutcome::Slip`]: a slip mate, motion `[Insert]` down the axis;
///  - COLLIDES ⇒ [`SeparationOutcome::Trapped`]: hand off to the M3 bounded twist search;
///  - otherwise ⇒ [`SeparationOutcome::Indeterminate`] (`E0482`).
///
/// `axis` comes from M1 ([`infer_mating_axis`]); its `dir` is oriented static→moving, i.e.
/// the extraction sense, so sweeping along `+dir` is the reverse of the physical insert.
/// `retraction` must be large enough that the retracted start is fully clear of every static
/// (the caller's contract — the M4 wiring measures it from the parts' axial extents).
/// Generic over any [`GeometryBackend`]; with the dependency-free stub every overlap is a
/// backend error, so the result is `Indeterminate`, never a silent `Slip`. Deterministic.
pub fn straight_separation(
    backend: &mut impl GeometryBackend,
    moving_seated: Handle,
    statics: &[Handle],
    axis: MatingAxis,
    retraction: f64,
    safe_step: f64,
) -> SeparationOutcome {
    match crate::insertion::conservative_separation_status(
        backend,
        moving_seated,
        statics,
        axis.dir,
        retraction,
        safe_step,
    ) {
        // Every sample confidently clear ⇒ the parts slip apart along the axis.
        Status::Pass => SeparationOutcome::Slip {
            axis,
            insert_distance_mm: retraction,
        },
        // Some sample confidently collides ⇒ trapped; the twist search (M3) takes over.
        Status::Fail => SeparationOutcome::Trapped { axis },
        // A near-contact / unmeasured sample, or an un-establishable safe step.
        Status::Indeterminate => SeparationOutcome::Indeterminate {
            code: E_SEPARATION_INDETERMINATE,
            reason: "a straight pull along the mating axis could not be confidently decided \
                     (a near-contact or unmeasured sample, no kernel, or no safe sampling \
                     step establishable within the bounded cap) — not silently reported as \
                     a slip mate"
                .to_string(),
        },
    }
}

// ==== M3: bounded twist search — recover the unlock rotation of a TRAPPED pair ==========

/// `E0604`: a TRAPPED mounted pair has no collision-free UNLOCKING twist (assembly-motion M3) —
/// the search tried every candidate twist in `(0, 2π]` and none let a straight pull separate the
/// parts (including candidates rejected because the twist jams mid-rotation). A genuine "found
/// nothing", not a measurement failure.
pub const E_NO_UNLOCKING_TWIST: &str = "E0604";
/// `E0605`: a trapped pair has MULTIPLE distinct valid unlocking twists (a symmetric joint, e.g. a
/// twin-lug bayonet) — the tool refuses to guess which the author intended, an ambiguity
/// Indeterminate rather than a silent "first-clear-wins" (assembly-motion M3).
pub const E_AMBIGUOUS_UNLOCK: &str = "E0605";
/// `E0606`: the M3 twist search itself could not be established / decided — no kernel, an
/// unmeasurable moving-part radius (so no conservative angular step), a near-contact taint that
/// left the search undecidable, or the "mounted" pose is not actually trapped. Distinct from the
/// confident-empty `E0604`.
pub const E_TWIST_SEARCH_UNDECIDABLE: &str = "E0606";

/// The number of candidate twist angles the **M3** search tries over the half-open circle
/// `(0, 2π]` — a FIXED, hard-capped constant (determinism + the fuel-limited-total-evaluator
/// bound, mirroring [`crate::insertion`]'s sample discipline). 72 gives a 5° grid: fine enough to
/// land inside a real bayonet's unlock window (the authored groove clears the lug over ~25°) yet
/// bounded and cheap. A coarser grid can only MISS a narrow window (a conservative Indeterminate),
/// never invent a false unlock. Kept within the insertion sampler's `[8, 4096]` bound.
pub const TWIST_SEARCH_SAMPLES: usize = 72;

/// The fraction of the mounted part's volume the reverse-replayed pose must still share with the
/// mounted pose for the motion to count as re-seating (the semantic reverse check). A rigid
/// twist-then-untwist recovers the pose near-exactly; the slack absorbs kernel round-off only.
const REVERSE_RESEAT_FRACTION: f64 = 0.9;

const TWO_PI: f64 = std::f64::consts::TAU;

/// The recovered motion for a TRAPPED mounted pair — the outcome of the **M3** twist search.
#[derive(Clone, Debug, PartialEq)]
pub enum TwistUnlock {
    /// Exactly one valid unlock window was found: rotating the mounted moving part by
    /// [`Self::Unlocked::twist_rad`] about the mating axis realigns it so a straight pull extracts,
    /// giving the assembly motion `[Insert, Twist]`.
    Unlocked {
        /// The sign-canonicalized mating axis (the twist axis and the straight-pull axis).
        axis: MatingAxis,
        /// The recovered DISASSEMBLY unlock twist (radians, in `(0, 2π]`): rotating the mounted
        /// moving part by this about the mating axis realigns it so a straight pull extracts. The
        /// ASSEMBLY manifest's lock twist is this played BACKWARDS (`−θ`); M4 performs that
        /// inversion when it emits the `[Insert, Twist]` path.
        twist_rad: f64,
        /// The straight-pull travel (mm) proved clear AFTER the twist — the `[Insert]` distance.
        insert_distance_mm: f64,
    },
    /// No single confidently-valid unlock twist. Either the search found none (`E0604`), several
    /// (an ambiguous symmetric joint — `E0605`), or the search could not be established / decided
    /// (`E0606`). Carries the localized code + reason the caller attaches to the part's span.
    Indeterminate {
        /// The localized diagnostic code (`E0604` / `E0605` / `E0606`).
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
}

/// The `k`-th candidate twist angle (radians) of the M3 search over `(0, 2π]`: evenly spaced,
/// `θ_k = 2π·(k+1)/n` for `k in 0..n`, so `θ_0 > 0` and `θ_{n-1} = 2π` (a full turn ≡ the mounted
/// pose). Deterministic.
fn candidate_twist(k: usize, n: usize) -> f64 {
    TWO_PI * (k as f64 + 1.0) / n as f64
}

/// The conservative ANGULAR step (radians) for the intermediate-twist clearance sweep: the arc at
/// the part's outermost radius must move no more than the MEASURED linear `safe_step` per sample,
/// so `angle_step = safe_step / moving_radius`. `None` — routed to Indeterminate — when either
/// input is not a usable positive finite length (no establishable step), never a fabricated coarse
/// step. Pure arithmetic, deterministic.
fn conservative_angle_step(safe_step: f64, moving_radius: f64) -> Option<f64> {
    if !(safe_step.is_finite() && safe_step > 0.0) {
        return None;
    }
    if !(moving_radius.is_finite() && moving_radius > 0.0) {
        return None;
    }
    let step = safe_step / moving_radius;
    if step.is_finite() && step > 0.0 {
        Some(step)
    } else {
        None
    }
}

/// Group the per-candidate extraction-clear flags into maximal runs of consecutive clear samples,
/// each an unlock WINDOW, as `(start_index, len)`. Indices are taken modulo `n` so a window
/// straddling the `(0, 2π]` wrap is ONE run — never split into two, which would misread a single
/// window as an ambiguity. The scan starts at a NOT-clear index so a wrapped run stays contiguous.
/// The all-clear case is one whole-circle run (the caller guards that degenerate input upstream).
/// Deterministic.
fn clear_runs(clear: &[bool]) -> Vec<(usize, usize)> {
    let n = clear.len();
    if n == 0 {
        return Vec::new();
    }
    let start0 = match clear.iter().position(|&c| !c) {
        Some(i) => i,
        None => return vec![(0, n)], // every candidate clears (degenerate)
    };
    let mut runs = Vec::new();
    let mut i = 0;
    while i < n {
        let idx = (start0 + i) % n;
        if clear[idx] {
            let run_start = idx;
            let mut len = 1;
            while i + 1 < n && clear[(start0 + i + 1) % n] {
                len += 1;
                i += 1;
            }
            runs.push((run_start, len));
        }
        i += 1;
    }
    runs
}

/// The canonical twist (radians) for an unlock window `(start, len)`: the MIDPOINT sample's angle.
/// The center of the clear window is the most robust unlock angle — maximal clearance to either
/// wall of the slot — a DOCUMENTED physical rule, not a silent "first-clear-wins". Deterministic
/// (the lower-middle index for an even-length window).
fn window_canonical_twist(start: usize, len: usize, n: usize) -> f64 {
    let mid = (start + (len - 1) / 2) % n;
    candidate_twist(mid, n)
}

/// The semantic REVERSE check: replay the disassembly motion (twist by `theta`, then pull out
/// `retraction` along the axis) and then its INVERSE (push back in, untwist by `theta`), and
/// confirm the recovered pose re-seats onto the mounted pose — it must still share
/// [`REVERSE_RESEAT_FRACTION`] of the mounted part's volume. `Some(true)` re-seats, `Some(false)`
/// does not, `None` when unmeasurable (no kernel / a backend error, or the two bounds of the part's
/// volume do not agree) — routed to Indeterminate, never a silent pass. This proves θ SEMANTICALLY (a reversible rigid motion), not by angle
/// equality against an authored lock angle.
fn reverse_reseats(
    backend: &mut impl GeometryBackend,
    mounted: Handle,
    axis: MatingAxis,
    theta: f64,
    retraction: f64,
) -> Option<bool> {
    let rotated =
        crate::insertion::rotate_about_axis(backend, mounted, axis.dir, axis.loc, theta).ok()?;
    let out = backend
        .translate(
            rotated,
            axis.dir[0] * retraction,
            axis.dir[1] * retraction,
            axis.dir[2] * retraction,
        )
        .ok()?;
    let back = backend
        .translate(
            out,
            -axis.dir[0] * retraction,
            -axis.dir[1] * retraction,
            -axis.dir[2] * retraction,
        )
        .ok()?;
    let recovered =
        crate::insertion::rotate_about_axis(backend, back, axis.dir, axis.loc, -theta).ok()?;
    let (low, high) = crate::discharge::body_volume(backend, mounted).ok()?;
    let common = backend.common_volume(recovered, mounted).ok()?;
    if !(high.is_finite() && high > 0.0 && common.is_finite()) {
        return None;
    }
    let shares = |volume: f64| common >= REVERSE_RESEAT_FRACTION * volume;
    if std::env::var("DATUM_INFER_DEBUG").is_ok() {
        eprintln!(
            "[reseat] theta={:.1}deg common/vol={:.4} (need >= {}) -> {}",
            theta.to_degrees(),
            common / high,
            REVERSE_RESEAT_FRACTION,
            shares(high)
        );
    }
    (shares(low) == shares(high)).then_some(shares(high))
}

/// **M3**: given a TRAPPED mounted pair (M2 [`straight_separation`] returned
/// [`SeparationOutcome::Trapped`] — a straight pull along the mating axis COLLIDES), search for the
/// twist that UNLOCKS a straight extraction.
///
/// Over a FIXED, bounded grid of [`TWIST_SEARCH_SAMPLES`] candidate twists θ in `(0, 2π]`, rotate
/// the mounted moving part by θ about the sign-canonicalized mating `axis` (via
/// [`crate::insertion::rotate_about_axis`]) and re-run the M2 conservative straight-pull
/// ([`straight_separation`]): the θ that let the part slip out are the unlock WINDOWS. For each
/// window's canonical twist (its midpoint — [`window_canonical_twist`]) the two SOUNDNESS gates
/// must BOTH hold:
///
///  1. the intermediate rotation from the mounted pose to θ is itself collision-free
///     ([`crate::insertion::conservative_twist_clearance`], sampled at a conservative angular step
///     — a lug that clears at θ but JAMS mid-twist is REJECTED, the codex hole #1);
///  2. the reverse motion re-seats to the mounted pose ([`reverse_reseats`] — θ proved
///     SEMANTICALLY, not by angle equality).
///
/// Exactly one valid window ⇒ [`TwistUnlock::Unlocked`] (motion `[Insert, Twist(θ)]`); none ⇒
/// Indeterminate (`E0604`, or `E0606` if a taint left it undecidable); several ⇒ an ambiguity
/// Indeterminate (`E0605`, a symmetric joint the tool will not guess between).
///
/// Honesty / soundness: the mounted pose is REQUIRED to be trapped (`θ = 2π` ≡ the mounted pose
/// must NOT itself extract, else `E0606`); every give-up is a localized E-code, never a confident
/// wrong twist; an unmeasured / near-contact sample is never treated as a clear. Bounded + total
/// (a fixed candidate count, each intermediate sweep hard-capped) — a search that finds nothing is
/// an Indeterminate, never a hang. Deterministic (`Vec`, fixed order).
///
/// `retraction` + `safe_step` are the M2 straight-pull parameters; `moving_radius` is the moving
/// part's outermost radius from the axis (mm) — the caller MEASURES it to bound the conservative
/// angular step. A NEW function ALONGSIDE the shipped +Z insertion-order solver, which is untouched.
#[allow(clippy::too_many_arguments)]
pub fn twist_to_unlock(
    backend: &mut impl GeometryBackend,
    moving_mounted: Handle,
    statics: &[Handle],
    axis: MatingAxis,
    retraction: f64,
    safe_step: f64,
    moving_radius: f64,
) -> TwistUnlock {
    // A trapped joint has statics to unlock from; with none the straight pull already cleared, so
    // M3 is not applicable (a caller error) — Indeterminate, never a fabricated twist.
    if statics.is_empty() {
        return TwistUnlock::Indeterminate {
            code: E_TWIST_SEARCH_UNDECIDABLE,
            reason: "no statics to unlock from — a straight pull already separates the parts; the \
                     twist search applies only to a trapped pair"
                .to_string(),
        };
    }

    // The conservative angular step for the intermediate-twist collision sweep, bounded by the
    // measured linear safe-step and the part's outermost radius. Un-establishable ⇒ Indeterminate.
    let angle_step = match conservative_angle_step(safe_step, moving_radius) {
        Some(s) => s,
        None => {
            return TwistUnlock::Indeterminate {
                code: E_TWIST_SEARCH_UNDECIDABLE,
                reason: "no conservative angular step could be established (an unmeasurable \
                         moving-part radius or safe-step), so the intermediate-twist clearance \
                         cannot be sampled safely"
                    .to_string(),
            };
        }
    };

    // PHASE A: for each candidate twist, does a straight pull AFTER rotating the mounted part by it
    // CLEAR? Record clear / trapped per candidate; a near-contact / unmeasured pull taints.
    let n = TWIST_SEARCH_SAMPLES;
    let mut extract_clear = vec![false; n];
    let mut saw_indeterminate = false;
    for (k, clear) in extract_clear.iter_mut().enumerate() {
        let theta = candidate_twist(k, n);
        let rotated = match crate::insertion::rotate_about_axis(
            backend,
            moving_mounted,
            axis.dir,
            axis.loc,
            theta,
        ) {
            Ok(h) => h,
            Err(_) => {
                saw_indeterminate = true;
                continue;
            }
        };
        match straight_separation(backend, rotated, statics, axis, retraction, safe_step) {
            SeparationOutcome::Slip { .. } => *clear = true,
            SeparationOutcome::Trapped { .. } => { /* still trapped at this twist */ }
            SeparationOutcome::Indeterminate { .. } => saw_indeterminate = true,
        }
    }

    // The mounted pose is θ = 2π (a full turn, candidate n-1). If IT extracts straight, the pair is
    // not actually trapped — M3's precondition is violated, so refuse rather than emit a
    // meaningless twist.
    if extract_clear[n - 1] {
        return TwistUnlock::Indeterminate {
            code: E_TWIST_SEARCH_UNDECIDABLE,
            reason: "the mounted pose extracts along the axis without a twist — the pair is not \
                     trapped, so there is no distinct unlocking twist to recover"
                .to_string(),
        };
    }

    // PHASE B: the extraction-clear candidates group into unlock windows (wrap-aware).
    let windows = clear_runs(&extract_clear);
    if std::env::var("DATUM_INFER_DEBUG").is_ok() {
        let nclear = extract_clear.iter().filter(|&&c| c).count();
        eprintln!(
            "[twist] samples={} extract_clear={} windows={} angle_step={:.2}deg saw_indet={}",
            n,
            nclear,
            windows.len(),
            angle_step.to_degrees(),
            saw_indeterminate
        );
    }
    if windows.is_empty() {
        // Searched the whole circle; nothing let the part slip out.
        let code = if saw_indeterminate {
            E_TWIST_SEARCH_UNDECIDABLE
        } else {
            E_NO_UNLOCKING_TWIST
        };
        return TwistUnlock::Indeterminate {
            code,
            reason: "no twist in (0, 2π] unlocked a straight extraction — the search found no \
                     collision-free unlocking rotation for the trapped pair"
                .to_string(),
        };
    }

    // PHASE C: prove each window's canonical twist passes BOTH soundness gates (intermediate-twist
    // clearance + reverse re-seat). Collect the valid windows' canonical twists.
    let mut valid: Vec<f64> = Vec::new();
    let mut gate_indeterminate = false;
    for &(start, len) in &windows {
        // A window's extract-clear pose is reached by EITHER the positive arc `theta_pos` ∈ (0, 2π]
        // or its shorter SIGNED equivalent `theta_pos − 2π`: the SAME final pose, two different
        // rotational PATHS. Phase A only proved the final POSE extracts; the intermediate PATH is
        // what the gate below sweeps. A real bayonet unlocks by the SHORT reverse turn (the reverse
        // of its small lock twist), NOT the long way round through the locked side — sweeping the
        // long positive arc drives the lug through the lock and reports a FALSE jam (the bug a
        // user's constrained-groove bayonet hit: unlock at canonical +280° ≡ the short −80°). So
        // map the window to the SHORTEST signed arc in (−π, π] and sweep THAT. (An exotic joint
        // whose short arc genuinely jams stays honestly Indeterminate — never a fabricated 300°+
        // long-way motion.)
        let theta_pos = window_canonical_twist(start, len, n);
        let theta = if theta_pos <= std::f64::consts::PI {
            theta_pos
        } else {
            theta_pos - TWO_PI
        };
        if std::env::var("DATUM_INFER_DEBUG").is_ok() {
            eprintln!(
                "[twist] window start={start} len={len} short_arc={:.1}deg (canonical {:.1}deg)",
                theta.to_degrees(),
                theta_pos.to_degrees()
            );
        }
        match crate::insertion::conservative_twist_clearance(
            backend,
            moving_mounted,
            statics,
            axis.dir,
            axis.loc,
            theta,
            angle_step,
        ) {
            Status::Pass => {}
            Status::Fail => continue, // the short-arc twist jams mid-rotation ⇒ not a clean unlock
            Status::Indeterminate => {
                gate_indeterminate = true;
                continue;
            }
        }
        match reverse_reseats(backend, moving_mounted, axis, theta, retraction) {
            Some(true) => valid.push(theta),
            Some(false) => continue, // the reverse motion does not re-seat ⇒ reject
            None => {
                gate_indeterminate = true;
                continue;
            }
        }
    }

    match valid.len() {
        0 => {
            let code = if gate_indeterminate || saw_indeterminate {
                E_TWIST_SEARCH_UNDECIDABLE
            } else {
                E_NO_UNLOCKING_TWIST
            };
            TwistUnlock::Indeterminate {
                code,
                reason: "every candidate unlock window failed a soundness gate — the twist jams \
                         mid-rotation, or the reverse motion does not re-seat to the mounted pose \
                         — so no unlocking twist is confidently valid"
                    .to_string(),
            }
        }
        1 => TwistUnlock::Unlocked {
            axis,
            twist_rad: valid[0],
            insert_distance_mm: retraction,
        },
        _ => TwistUnlock::Indeterminate {
            code: E_AMBIGUOUS_UNLOCK,
            reason: format!(
                "{} distinct unlocking twists are valid (a symmetric joint) — refusing to guess \
                 which the author intended",
                valid.len()
            ),
        },
    }
}

// ==== M4: pair-motion orchestrator + canonical +Z frame reduction =======================

/// The recovered ASSEMBLY motion of an ordered `(static, moving)` mounted pair — the composed
/// outcome of the whole M1→M2→M3 pipeline ([`infer_pair_motion`]). The motion is the physical
/// DISASSEMBLY played backwards: a slip pair inserts straight down the axis; a trapped
/// (bayonet) pair inserts then twists to lock.
///
/// The honesty discipline of the milestones is preserved end to end: any un-measurable /
/// unproven step is [`Self::Indeterminate`] (never a fabricated motion), and a physically
/// impossible mounted pose is [`Self::Impossible`] — the tool never emits a plan it cannot
/// stand behind.
#[derive(Clone, Debug, PartialEq)]
pub enum PairMotion {
    /// A straight pull along the mating axis separates the parts: the assembly motion is a
    /// single insert down the axis (`[Insert]`).
    Slip {
        /// The sign-canonicalized mating axis (static→moving = the extraction sense).
        axis: MatingAxis,
        /// The seating travel (mm) the straight pull was proved clear over.
        insert_distance_mm: f64,
    },
    /// A straight pull is TRAPPED but a recovered twist unlocks it: the assembly motion is an
    /// insert down the axis followed by a lock twist (`[Insert, Twist(θ)]`).
    Twist {
        /// The sign-canonicalized mating axis (the insert axis and the twist axis).
        axis: MatingAxis,
        /// The recovered DISASSEMBLY unlock twist (radians, in `(0, 2π]`) — see
        /// [`TwistUnlock::Unlocked::twist_rad`]. The ASSEMBLY lock twist is this played
        /// BACKWARDS (`−θ`); the emitter performs that inversion.
        twist_rad: f64,
        /// The post-twist straight-pull travel (mm) — the `[Insert]` distance.
        insert_distance_mm: f64,
    },
    /// No motion could be honestly recovered — a give-up carrying the localized E-code + reason
    /// the caller attaches to the part's source span (`E0481`/`E0482`/`E0604`/`E0605`/`E0606`).
    Indeterminate {
        /// The localized diagnostic code.
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
    /// The as-imported mounted pose is physically IMPOSSIBLE (`E0472`) — a hard rejection of
    /// the INPUT, distinct from an unmeasurable Indeterminate.
    Impossible {
        /// The localized diagnostic code (`E0472`).
        code: &'static str,
        /// A human-readable reason.
        reason: String,
    },
}

/// The `mate_code` for the dominant OUTER mating cylinder (`mate_outer`) — the feature
/// [`infer_pair_motion`] recovers the shared axis from (see [`crate::ir::MateKind::code`]).
const MATE_OUTER: u8 = 0;

/// The world-space VOLUMETRIC centroid (true center of mass, mm) of a solid — the reference
/// the M1 mating-axis SIGN is pinned from ([`canonicalize_axis_sign`]). This is the
/// volume centroid ([`GeometryBackend::centroid`]), NOT the AABB midpoint: for an ASYMMETRIC
/// part the box center can sit on the OPPOSITE side of the static from the true centroid,
/// flipping the extraction sense / `+θ`-vs-`−θ`, so the contract requires the real centroid.
/// `None` if unmeasurable (no kernel / a backend error), routed to Indeterminate rather than
/// a fabricated centroid.
fn volume_centroid(backend: &mut impl GeometryBackend, h: Handle) -> Option<[f64; 3]> {
    backend.centroid(h).ok()
}

/// The moving part's OUTERMOST radius (mm) from the mating-axis LINE, taken over its AABB
/// corners — the conservative bound the M3 angular step needs (an over-estimate is SAFE: it
/// only makes the angular step finer). `None` if the box is unmeasurable. Correct for a `+Z`
/// axis (the tests' case) and conservative for any tilted axis.
fn moving_radius_from_axis(
    backend: &mut impl GeometryBackend,
    h: Handle,
    axis: MatingAxis,
) -> Option<f64> {
    let bb = backend.measure_bbox(h).ok()?;
    let dir = normalized(axis.dir)?;
    let mut r: f64 = 0.0;
    for &x in &[bb.min[0], bb.max[0]] {
        for &y in &[bb.min[1], bb.max[1]] {
            for &z in &[bb.min[2], bb.max[2]] {
                // Perpendicular distance from the corner to the axis line through `axis.loc`.
                let w = sub([x, y, z], axis.loc);
                let along = dot(w, dir);
                let perp = [
                    w[0] - along * dir[0],
                    w[1] - along * dir[1],
                    w[2] - along * dir[2],
                ];
                r = r.max(norm(perp));
            }
        }
    }
    if r.is_finite() && r > 0.0 {
        Some(r)
    } else {
        None
    }
}

/// The RETRACTION distance (mm) that fully clears the moving part from the static along the
/// mating axis: the sum of both parts' axial extents (measured with
/// [`GeometryBackend::bounding_extent`] along the axis direction) — a safe over-estimate, so
/// the retracted start is unconditionally clear. `None` if either extent is unmeasurable / not
/// a usable positive finite length, routed to Indeterminate rather than a too-short (UNSAFE)
/// retraction.
fn full_clear_retraction(
    backend: &mut impl GeometryBackend,
    static_h: Handle,
    moving_h: Handle,
    axis: MatingAxis,
) -> Option<f64> {
    let d = normalized(axis.dir)?;
    let es = backend.bounding_extent(static_h, d[0], d[1], d[2]).ok()?;
    let em = backend.bounding_extent(moving_h, d[0], d[1], d[2]).ok()?;
    if !(es.is_finite() && es > 0.0 && em.is_finite() && em > 0.0) {
        return None;
    }
    let r = es + em;
    if r.is_finite() && r > 0.0 {
        Some(r)
    } else {
        None
    }
}

/// **M4 orchestrator**: infer the ASSEMBLY motion of an ordered `(static, moving)` mounted pair
/// straight from geometry, composing the milestones — M1 mating-axis recognition
/// ([`infer_mating_axis`]), M2 straight-separation ([`straight_separation`]), and, for a trapped
/// pair, the M3 bounded twist search ([`twist_to_unlock`]).
///
/// `static_h` is the part treated as GROUND (seated first, unmoved); `moving_h` is the part
/// whose assembly motion is recovered. All measurements — each part's dominant-cylinder axis,
/// centroid, gap, interference, axial extent, and the moving part's radius — are taken from the
/// `backend`, so with the dependency-free stub every measurement is a backend error and the
/// result is `Indeterminate`, never a silent motion. Deterministic (pure `Vec`/fixed-order
/// searches inside the milestones), total + fuel-limited (the M2/M3 sweeps are hard-capped), and
/// no silent failure (every give-up is a localized E-code). `tol` tunes the M1 axis/contact
/// classification.
pub fn infer_pair_motion(
    backend: &mut impl GeometryBackend,
    static_h: Handle,
    moving_h: Handle,
    tol: &MateTol,
) -> PairMotion {
    // M1: measure both parts' dominant mate feature (its axis), centroids, gap, interference.
    let indet = |reason: String| PairMotion::Indeterminate {
        code: E_NO_MATING_AXIS,
        reason,
    };
    let static_mate = match backend.measure_mate(static_h, MATE_OUTER) {
        Ok(m) => m,
        Err(e) => {
            return indet(format!(
                "could not measure the static part's dominant mate feature: {}",
                e.message
            ))
        }
    };
    let moving_mate = match backend.measure_mate(moving_h, MATE_OUTER) {
        Ok(m) => m,
        Err(e) => {
            return indet(format!(
                "could not measure the moving part's dominant mate feature: {}",
                e.message
            ))
        }
    };
    let Some(static_c) = volume_centroid(backend, static_h) else {
        return indet(
            "could not measure the static part's volumetric centroid (no kernel / backend error)"
                .into(),
        );
    };
    let Some(moving_c) = volume_centroid(backend, moving_h) else {
        return indet(
            "could not measure the moving part's volumetric centroid (no kernel / backend error)"
                .into(),
        );
    };
    let distance = match backend.distance(static_h, moving_h) {
        Ok(d) => d,
        Err(e) => {
            return indet(format!(
                "could not measure the pair's surface gap: {}",
                e.message
            ))
        }
    };
    let common_volume = match backend.common_volume(static_h, moving_h) {
        Ok(v) => v,
        Err(e) => {
            return indet(format!(
                "could not measure the pair's interference: {}",
                e.message
            ))
        }
    };

    let axis = match infer_mating_axis(
        &static_mate,
        static_c,
        &moving_mate,
        moving_c,
        distance,
        common_volume,
        tol,
    ) {
        MateInference::Mated { axis, .. } => axis,
        MateInference::Indeterminate { code, reason } => {
            return PairMotion::Indeterminate { code, reason }
        }
        MateInference::Impossible { code, reason } => {
            return PairMotion::Impossible { code, reason }
        }
    };

    // The canonical +Z frame reduction MUST be well-defined for the emit path to reuse the
    // shipped +Z pose/standoff/grip code — a degenerate (norm-too-small) axis is an honest
    // Indeterminate, never a fabricated frame.
    if reduce_axis_to_z(axis.dir).is_none() {
        return PairMotion::Indeterminate {
            code: E_NO_MATING_AXIS,
            reason: "the recovered mating axis is too short to reduce to a canonical +Z frame — \
                     a degenerate axis, not a usable insertion direction"
                .to_string(),
        };
    }

    // M2 parameters, MEASURED from geometry (never fabricated): a full-clear retraction and a
    // conservative sampling step bounded by the smaller engaged feature depth.
    let Some(retraction) = full_clear_retraction(backend, static_h, moving_h, axis) else {
        return PairMotion::Indeterminate {
            code: E_SEPARATION_INDETERMINATE,
            reason: "could not measure a full-clear retraction along the mating axis (an \
                     unmeasurable axial extent), so a straight separation cannot be swept safely"
                .to_string(),
        };
    };
    let Some(safe_step) = safe_sample_step(&[static_mate.depth, moving_mate.depth]) else {
        return PairMotion::Indeterminate {
            code: E_SEPARATION_INDETERMINATE,
            reason: "no conservative sampling step could be established from the measured mate \
                     feature depths, so a straight separation cannot be swept safely"
                .to_string(),
        };
    };

    // M2: does a straight pull separate the pair?
    match straight_separation(backend, moving_h, &[static_h], axis, retraction, safe_step) {
        SeparationOutcome::Slip {
            axis,
            insert_distance_mm,
        } => PairMotion::Slip {
            axis,
            insert_distance_mm,
        },
        SeparationOutcome::Indeterminate { code, reason } => {
            PairMotion::Indeterminate { code, reason }
        }
        SeparationOutcome::Trapped { axis } => {
            // M3: the pair is trapped — search for the twist that unlocks a straight extraction.
            let Some(moving_radius) = moving_radius_from_axis(backend, moving_h, axis) else {
                return PairMotion::Indeterminate {
                    code: E_TWIST_SEARCH_UNDECIDABLE,
                    reason: "could not measure the moving part's outermost radius, so no \
                             conservative angular step for the twist search can be established"
                        .to_string(),
                };
            };
            match twist_to_unlock(
                backend,
                moving_h,
                &[static_h],
                axis,
                retraction,
                safe_step,
                moving_radius,
            ) {
                TwistUnlock::Unlocked {
                    axis,
                    twist_rad,
                    insert_distance_mm,
                } => PairMotion::Twist {
                    axis,
                    twist_rad,
                    insert_distance_mm,
                },
                TwistUnlock::Indeterminate { code, reason } => {
                    PairMotion::Indeterminate { code, reason }
                }
            }
        }
    }
}

/// Reduce an inferred mating-axis DIRECTION to the canonical `+Z` frame: the shortest-arc
/// rotation ([`crate::insertion::align_z_to`]) that carries world `+Z` onto the (normalized)
/// axis, as the `(ax, ay, az, angle)` tuple [`GeometryBackend::rotate`] expects.
///
/// This is the emit path's bridge to the shipped `+Z` robot-plan pose/standoff/grip code: the
/// inference recovers an axis in world space, and reducing it to `+Z` lets that code run
/// UNCHANGED. `align_z_to` already handles the antiparallel (`−Z`) case; this wrapper ADDS the
/// norm-too-small guard the raw helper lacks — a degenerate axis is `None` (an Indeterminate at
/// the caller), never a fabricated frame. Pure, deterministic.
pub fn reduce_axis_to_z(axis_dir: [f64; 3]) -> Option<(f64, f64, f64, f64)> {
    let u = normalized(axis_dir)?;
    Some(crate::insertion::align_z_to(u))
}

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
    use crate::geom::{GeometryResult, StubBackend};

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
        assert_eq!(
            up, dn,
            "both kernel conventions canonicalize to the same axis"
        );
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
        assert_eq!(
            classify_contact(0.0, 50.0, &tol),
            ContactClass::Interpenetrating
        );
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
                assert!(
                    (axis.dir[2] - 1.0).abs() < 1e-12,
                    "axis is +Z: {:?}",
                    axis.dir
                );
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
            "non-coaxial ⇒ Indeterminate(E0481), got {out:?}"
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
            "a gap ⇒ Indeterminate(E0481), got {out:?}"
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
            "an undecidable sign ⇒ Indeterminate(E0481), got {out:?}"
        );
    }

    // ---- M2 safe_sample_step ----------------------------------------------------------

    #[test]
    fn safe_step_is_a_fraction_of_the_smallest_measured_feature_capped_at_the_flat_ceiling() {
        // A small feature (1 mm depth) yields a step FINER than the flat 2 mm ceiling —
        // depth / SAFE_STEP_SUBDIVISIONS = 1/4 = 0.25.
        let step = safe_sample_step(&[10.0, 1.0, 4.0]).expect("a positive feature is usable");
        assert!(
            (step - 0.25).abs() < 1e-12,
            "step is depth/4 of the smallest, got {step}"
        );
        // A large feature is capped at the flat ceiling (never coarser than the base sweep).
        let big = safe_sample_step(&[100.0]).expect("usable");
        assert!(
            (big - crate::insertion::MAX_SAMPLE_STEP_MM).abs() < 1e-12,
            "a big feature's step is capped at the flat ceiling, got {big}"
        );
    }

    #[test]
    fn safe_step_is_none_when_no_feature_size_is_usable() {
        // No feature, or a non-finite / non-positive depth ⇒ no safe step establishable.
        assert_eq!(safe_sample_step(&[]), None);
        assert_eq!(safe_sample_step(&[f64::NAN]), None);
        assert_eq!(safe_sample_step(&[0.0]), None);
        assert_eq!(safe_sample_step(&[5.0, -1.0]), None);
    }

    // ---- M2 straight_separation (Status → outcome mapping) ----------------------------

    /// A backend whose `common_volume` returns a SCRIPTED constant (the real lowering /
    /// translate path runs on the stub), so the separation DECISION mapping is exercised
    /// with no OCCT. Mirrors the collision/insertion checks' `FakeBackend`.
    struct FixedBackend {
        inner: StubBackend,
        common_volume: f64,
    }
    impl FixedBackend {
        fn new(common_volume: f64) -> Self {
            FixedBackend {
                inner: StubBackend::new(),
                common_volume,
            }
        }
    }
    impl GeometryBackend for FixedBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(self.common_volume)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    fn axis_z() -> MatingAxis {
        MatingAxis {
            dir: [0.0, 0.0, 1.0],
            loc: [0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn straight_separation_clears_to_a_slip_with_a_single_insert() {
        // Every sample clear (overlap 0) ⇒ a straight pull separates the parts ⇒ Slip, whose
        // single insert covers the full retraction travel.
        let mut b = FixedBackend::new(0.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = straight_separation(&mut b, moving, &[stat], axis_z(), 30.0, 0.5);
        match out {
            SeparationOutcome::Slip {
                axis,
                insert_distance_mm,
            } => {
                assert!((axis.dir[2] - 1.0).abs() < 1e-12, "extraction axis is +Z");
                assert!(
                    (insert_distance_mm - 30.0).abs() < 1e-9,
                    "insert covers the travel"
                );
            }
            other => panic!("a clear straight pull is a Slip, got {other:?}"),
        }
    }

    #[test]
    fn straight_separation_collision_is_trapped_for_the_m3_twist_search() {
        // A confident collision at every sample ⇒ the straight pull is blocked ⇒ Trapped
        // (the bayonet-style hand-off to M3), never a silent Slip.
        let mut b = FixedBackend::new(500.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = straight_separation(&mut b, moving, &[stat], axis_z(), 30.0, 0.5);
        assert!(
            matches!(out, SeparationOutcome::Trapped { .. }),
            "a colliding straight pull is Trapped (hand off to M3), got {out:?}"
        );
    }

    #[test]
    fn straight_separation_is_indeterminate_without_a_kernel() {
        // No kernel ⇒ common_volume errors ⇒ no sample can be confidently cleared ⇒
        // Indeterminate(E0482), NEVER a silent Slip.
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = straight_separation(&mut b, moving, &[stat], axis_z(), 30.0, 0.5);
        assert!(
            matches!(out, SeparationOutcome::Indeterminate { code, .. } if code == E_SEPARATION_INDETERMINATE),
            "no kernel ⇒ Indeterminate(E0482), got {out:?}"
        );
    }

    #[test]
    fn straight_separation_is_indeterminate_when_no_safe_step_can_be_established() {
        // An un-establishable safe step (non-finite) is Indeterminate even with an all-clear
        // kernel — never a coarse silent Slip.
        let mut b = FixedBackend::new(0.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = straight_separation(&mut b, moving, &[stat], axis_z(), 30.0, f64::NAN);
        assert!(
            matches!(out, SeparationOutcome::Indeterminate { code, .. } if code == E_SEPARATION_INDETERMINATE),
            "an un-establishable safe step ⇒ Indeterminate, got {out:?}"
        );
    }

    // ---- M3 pure helpers --------------------------------------------------------------

    #[test]
    fn candidate_twists_span_the_open_circle_up_to_two_pi() {
        let n = 72;
        let first = candidate_twist(0, n);
        let last = candidate_twist(n - 1, n);
        assert!(
            first > 0.0,
            "the first candidate is strictly positive: {first}"
        );
        assert!(
            (first - TWO_PI / n as f64).abs() < 1e-12,
            "first is one step in"
        );
        assert!(
            (last - TWO_PI).abs() < 1e-12,
            "the last candidate is a full turn (2π)"
        );
    }

    #[test]
    fn conservative_angle_step_bounds_the_arc_by_the_measured_safe_step() {
        // arc-length at radius R ≤ safe_step ⇒ angle_step = safe_step / R.
        let s = conservative_angle_step(1.25, 20.0).expect("a real radius + step is usable");
        assert!(
            (s - 1.25 / 20.0).abs() < 1e-12,
            "angle step is safe_step/R, got {s}"
        );
        // Any unusable input ⇒ None (routed to Indeterminate, never a fabricated step).
        assert_eq!(conservative_angle_step(f64::NAN, 20.0), None);
        assert_eq!(conservative_angle_step(1.25, 0.0), None);
        assert_eq!(conservative_angle_step(1.25, -5.0), None);
        assert_eq!(conservative_angle_step(0.0, 20.0), None);
    }

    #[test]
    fn clear_runs_groups_consecutive_windows_and_picks_the_midpoint() {
        let n = 8;
        // A single window over indices 2..=4 (len 3).
        let clear = [false, false, true, true, true, false, false, false];
        let runs = clear_runs(&clear);
        assert_eq!(runs, vec![(2, 3)], "one contiguous window");
        // Its canonical twist is the MIDPOINT sample (index 3), not the first-clear (index 2).
        let theta = window_canonical_twist(2, 3, n);
        assert!(
            (theta - candidate_twist(3, n)).abs() < 1e-12,
            "midpoint index 3"
        );
    }

    #[test]
    fn clear_runs_merges_a_window_straddling_the_wrap_into_one() {
        // A window that wraps the 2π/0 seam (indices 7,0,1) must be ONE run, not two — else a
        // single unlock window would be misread as an ambiguity.
        let clear = [true, true, false, false, false, false, false, true];
        let runs = clear_runs(&clear);
        assert_eq!(
            runs.len(),
            1,
            "a wrapped window is a single run, got {runs:?}"
        );
        let (start, len) = runs[0];
        assert_eq!(len, 3, "the wrapped window has length 3");
        assert_eq!(start, 7, "the wrapped run starts at index 7 (…,7,0,1)");
    }

    #[test]
    fn clear_runs_handles_the_all_and_none_boundaries() {
        assert!(
            clear_runs(&[false, false, false]).is_empty(),
            "none clear ⇒ no windows"
        );
        assert_eq!(
            clear_runs(&[true, true, true]),
            vec![(0, 3)],
            "all clear ⇒ one whole run"
        );
    }

    // ---- M3 twist_to_unlock (Indeterminate / guard paths; the geometry-driven success,
    //      ambiguity, and mid-twist-jam paths are OCCT integration tests) -----------------

    fn axis_z_at_origin() -> MatingAxis {
        MatingAxis {
            dir: [0.0, 0.0, 1.0],
            loc: [0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn twist_to_unlock_with_no_statics_is_undecidable() {
        // No statics ⇒ nothing traps the part ⇒ M3 is not applicable (E0606), never a twist.
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let out = twist_to_unlock(&mut b, moving, &[], axis_z_at_origin(), 30.0, 1.0, 20.0);
        assert!(
            matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_TWIST_SEARCH_UNDECIDABLE),
            "no statics ⇒ Indeterminate(E0606), got {out:?}"
        );
    }

    #[test]
    fn twist_to_unlock_without_a_kernel_is_undecidable_not_a_fabricated_twist() {
        // No kernel ⇒ every straight pull is Indeterminate ⇒ the search cannot be decided ⇒
        // Indeterminate(E0606), NEVER a confident twist.
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = twist_to_unlock(&mut b, moving, &[stat], axis_z_at_origin(), 30.0, 1.0, 20.0);
        assert!(
            matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_TWIST_SEARCH_UNDECIDABLE),
            "no kernel ⇒ Indeterminate(E0606), got {out:?}"
        );
    }

    #[test]
    fn twist_to_unlock_is_undecidable_when_no_angular_step_can_be_established() {
        // An unmeasurable moving radius ⇒ no conservative angular step ⇒ Indeterminate(E0606).
        let mut b = FixedBackend::new(0.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = twist_to_unlock(
            &mut b,
            moving,
            &[stat],
            axis_z_at_origin(),
            30.0,
            1.0,
            f64::NAN,
        );
        assert!(
            matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_TWIST_SEARCH_UNDECIDABLE),
            "an unmeasurable radius ⇒ Indeterminate(E0606), got {out:?}"
        );
    }

    #[test]
    fn twist_to_unlock_finds_no_unlock_when_every_twist_stays_trapped() {
        // A confident collision at EVERY offset and EVERY twist (constant overlap) ⇒ no twist
        // unlocks a straight pull ⇒ E0604 (a confident "found nothing"), never a fabricated twist.
        let mut b = FixedBackend::new(500.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = twist_to_unlock(&mut b, moving, &[stat], axis_z_at_origin(), 30.0, 1.0, 20.0);
        assert!(
            matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_NO_UNLOCKING_TWIST),
            "all-trapped ⇒ Indeterminate(E0604), got {out:?}"
        );
    }

    #[test]
    fn twist_to_unlock_refuses_when_the_mounted_pose_is_not_actually_trapped() {
        // A part that clears at EVERY twist (constant zero overlap) is not trapped — the mounted
        // (full-turn) pose already extracts, so there is no distinct unlock twist ⇒ E0606, never a
        // meaningless arbitrary twist.
        let mut b = FixedBackend::new(0.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let out = twist_to_unlock(&mut b, moving, &[stat], axis_z_at_origin(), 30.0, 1.0, 20.0);
        assert!(
            matches!(out, TwistUnlock::Indeterminate { code, .. } if code == E_TWIST_SEARCH_UNDECIDABLE),
            "a not-actually-trapped pair ⇒ Indeterminate(E0606), got {out:?}"
        );
    }

    // ---- M4: canonical +Z frame reduction ---------------------------------------------

    /// Apply the `(ax, ay, az, angle)` rotation `reduce_axis_to_z` returns to a vector, via
    /// Rodrigues' formula — so we can CHECK the frame reduction without a kernel.
    fn rotate_vec(v: [f64; 3], ax: f64, ay: f64, az: f64, angle: f64) -> [f64; 3] {
        let k = normalized([ax, ay, az]).unwrap_or([0.0, 0.0, 1.0]);
        let (s, c) = (angle.sin(), angle.cos());
        let kv = dot(k, v);
        let cross = [
            k[1] * v[2] - k[2] * v[1],
            k[2] * v[0] - k[0] * v[2],
            k[0] * v[1] - k[1] * v[0],
        ];
        [
            v[0] * c + cross[0] * s + k[0] * kv * (1.0 - c),
            v[1] * c + cross[1] * s + k[1] * kv * (1.0 - c),
            v[2] * c + cross[2] * s + k[2] * kv * (1.0 - c),
        ]
    }

    #[test]
    fn reduce_axis_to_z_carries_plus_z_onto_a_tilted_axis_and_back() {
        // The canonical-frame round-trip: `reduce_axis_to_z` returns the rotation that carries
        // world +Z onto the inferred axis. Applying it to +Z must land on the (normalized) axis;
        // applying its INVERSE (−angle) to the axis must return to +Z — so the emit path can move
        // an ARBITRARY inferred axis into the shipped +Z frame and back losslessly.
        let raw = [0.4, -0.7, 0.6]; // a generic tilted axis (not axis-aligned)
        let unit = normalized(raw).expect("finite non-degenerate axis");
        let (ax, ay, az, angle) = reduce_axis_to_z(raw).expect("a real axis reduces to +Z");

        // +Z → axis.
        let mapped = rotate_vec([0.0, 0.0, 1.0], ax, ay, az, angle);
        for i in 0..3 {
            assert!(
                (mapped[i] - unit[i]).abs() < 1e-9,
                "rotation must carry +Z onto the axis: got {mapped:?} vs {unit:?}"
            );
        }
        // axis → +Z under the inverse (−angle about the same axis).
        let back = rotate_vec(unit, ax, ay, az, -angle);
        assert!(
            back[2] > 1.0 - 1e-9 && back[0].abs() < 1e-9 && back[1].abs() < 1e-9,
            "the inverse must carry the axis back onto +Z, got {back:?}"
        );
    }

    #[test]
    fn reduce_axis_to_z_handles_antiparallel_and_rejects_a_degenerate_axis() {
        // −Z is antiparallel to +Z: `align_z_to` picks a canonical π rotation (not a NaN), so the
        // reduction is well-defined.
        let (ax, ay, az, angle) = reduce_axis_to_z([0.0, 0.0, -3.0]).expect("−Z reduces");
        let mapped = rotate_vec([0.0, 0.0, 1.0], ax, ay, az, angle);
        assert!(
            mapped[2] < -1.0 + 1e-9,
            "the reduction carries +Z onto −Z, got {mapped:?}"
        );
        // A norm-too-small (degenerate) axis has NO direction ⇒ None (the guard this wrapper adds
        // over the raw `align_z_to`), never a fabricated frame.
        assert!(reduce_axis_to_z([0.0, 0.0, 0.0]).is_none());
        assert!(reduce_axis_to_z([f64::NAN, 0.0, 1.0]).is_none());
    }

    // ---- M4: infer_pair_motion honesty on the kernel-free stub ------------------------

    #[test]
    fn infer_pair_motion_is_indeterminate_without_a_kernel() {
        // The whole pipeline over the dependency-free stub: every measurement is a backend error,
        // so the composed inference is INDETERMINATE — never a silently fabricated slip/twist.
        let mut b = StubBackend::new();
        let a = b.cylinder(12.0, 10.0).expect("cylinder");
        let c = b.cylinder(12.0, 10.0).expect("cylinder");
        let out = infer_pair_motion(&mut b, a, c, &MateTol::default());
        assert!(
            matches!(out, PairMotion::Indeterminate { .. }),
            "no kernel ⇒ Indeterminate, never a fabricated motion, got {out:?}"
        );
    }

    // ---- FIX 2: the axis sign follows the TRUE centroid, not the AABB midpoint ---------

    /// A scripted backend for the FIX 2 sign test: it returns each solid's true volumetric
    /// [`GeometryBackend::centroid`] DISTINCT from its AABB midpoint, so the two disagree on
    /// which side of the static the moving part sits. Everything else is a coaxial, in-contact,
    /// zero-overlap SLIP pair, so `infer_pair_motion` reaches a `Slip` whose axis SIGN is pinned
    /// purely by the centroid source — exactly the code path FIX 2 corrects.
    struct AsymCentroidBackend {
        inner: StubBackend,
        /// `(handle, volumetric centroid, aabb midpoint)` per part.
        parts: Vec<(Handle, [f64; 3], [f64; 3])>,
    }
    impl AsymCentroidBackend {
        fn new() -> Self {
            AsymCentroidBackend {
                inner: StubBackend::new(),
                parts: Vec::new(),
            }
        }
        /// Register a part with a scripted true centroid and a (deliberately different) AABB
        /// midpoint, returning its handle.
        fn add(&mut self, centroid: [f64; 3], bbox_center: [f64; 3]) -> Handle {
            let h = self.inner.cylinder(12.0, 20.0).expect("cylinder");
            self.parts.push((h, centroid, bbox_center));
            h
        }
        fn scripted_centroid(&self, h: Handle) -> Option<[f64; 3]> {
            self.parts
                .iter()
                .find(|(ph, _, _)| *ph == h)
                .map(|(_, c, _)| *c)
        }
    }
    impl GeometryBackend for AsymCentroidBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        /// Coaxial +Z mate at the origin for every part (so the axis line is shared).
        fn measure_mate(&mut self, _h: Handle, _mate_code: u8) -> GeometryResult<MateMeasurement> {
            Ok(MateMeasurement {
                diameter: 12.0,
                depth: 18.0,
                axis_dir: [0.0, 0.0, 1.0],
                axis_loc: [0.0, 0.0, 0.0],
            })
        }
        /// The scripted TRUE centroid (the reference the sign must use).
        fn centroid(&mut self, h: Handle) -> GeometryResult<[f64; 3]> {
            self.scripted_centroid(h)
                .ok_or_else(|| crate::geom::GeometryError::new("no scripted centroid for handle"))
        }
        /// In contact (touching): a zero gap is within the contact band.
        fn distance(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        /// No interference anywhere: the straight pull clears at every sample ⇒ Slip.
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        /// A finite positive axial extent so the full-clear retraction is measurable.
        fn bounding_extent(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<f64> {
            Ok(20.0)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    #[test]
    fn infer_pins_the_axis_sign_from_the_true_centroid_not_the_bbox_midpoint() {
        // FIX 2: an ASYMMETRIC moving part whose AABB midpoint sits on the OPPOSITE side of the
        // static from its true volumetric centroid. The recovered extraction sign must follow the
        // CENTROID, never the box midpoint.
        let mut b = AsymCentroidBackend::new();
        // Static: centroid & bbox midpoint both at the origin.
        let static_h = b.add([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        // Moving: volumetric centroid ABOVE the static (+Z, its mass sits high), but the AABB
        // midpoint BELOW it (−Z, a long thin tail hangs down) — the two disagree on the side.
        let moving_h = b.add([0.0, 0.0, 6.0], [0.0, 0.0, -8.0]);

        // The two centroid sources genuinely DISAGREE on the sign (the bug the fix closes).
        let by_centroid =
            canonicalize_axis_sign([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 6.0], 1e-3)
                .unwrap();
        let by_bbox =
            canonicalize_axis_sign([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, -8.0], 1e-3)
                .unwrap();
        assert!(
            by_centroid[2] > 0.0,
            "the true centroid puts the moving part ABOVE (+Z)"
        );
        assert!(
            by_bbox[2] < 0.0,
            "the AABB midpoint would (wrongly) flip the sign to −Z"
        );

        // The pipeline must take the CENTROID sign: the extraction axis is +Z.
        match infer_pair_motion(&mut b, static_h, moving_h, &MateTol::default()) {
            PairMotion::Slip { axis, .. } => {
                assert!(
                    axis.dir[2] > 0.99,
                    "the mating-axis sign must follow the volumetric centroid (+Z), not the bbox \
                     midpoint (−Z): got {:?}",
                    axis.dir
                );
            }
            other => panic!("expected a Slip along +Z, got {other:?}"),
        }
    }
}
