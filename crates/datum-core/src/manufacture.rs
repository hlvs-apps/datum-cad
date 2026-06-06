//! Milestone 10 — STATIC manufacturability analysis by process (kernel-AGNOSTIC).
//!
//! Given the design IR and the effective fabrication process of each emitted
//! deliverable, this module answers a single static question: *can this part be
//! made by that process?* It does so WITHOUT a geometry kernel — it reads the
//! parametric IR ([`crate::ir`]), the 2D sketch profiles ([`crate::sketch`]), and
//! the built-in process parameters ([`crate::process`]) only.
//!
//! ## HARD boundary (eng + adversarial + CEO)
//!
//! This module depends ONLY on `ir` + `sketch` + `process` + `span`/`diag`. It does
//! NOT reference [`crate::geom::GeometryBackend`] or any OCCT type — so it builds and
//! tests with NO kernel. If a verdict would require a MEASURED number (a true 3D
//! reach, an enclosed void, a cast draft on a real face), this module reports
//! [`Verdict::Indeterminate`] — it NEVER fabricates a PASS. The measurement-needing
//! checks belong to the obligation/verify path, which already builds and measures.
//!
//! ## The three geometry classes ([`GeometryClass`])
//!
//! A part is classified by its construction (the sketch profile + the revolve angle
//! + axis-coincidence), NEVER by the top builder name alone:
//!
//!  - **Axisymmetric** — a solid of revolution about `+Z` (a cylinder, a circle
//!    extrude, a FULL revolve, a coaxial union of those, a coaxial bore of one).
//!    `full_revolution = false` is reserved for a partial sector — which is in fact
//!    NOT axisymmetric and is classified Freeform; the flag exists so a turning
//!    verdict can require a FULL solid of revolution.
//!  - **Prismatic** — a constant cross-section prism with planar `XY` base (a
//!    polygon/arc extrude with no sub-threshold concave fillet, a gear blank).
//!  - **Freeform** — anything not PROVABLY axisymmetric or prismatic (a loft, a
//!    twisted extrude, a helical gear, a partial revolve, a freeform-profile
//!    extrude). The conservative DEFAULT.
//!
//! ## The per-process verdict ([`Verdict`])
//!
//!  - **fdm / sla** (additive) — Manufacturable for ANY class (additive prints
//!    anything); only a soft note.
//!  - **turning** — Manufacturable IFF Axisymmetric{full} AND turning-chuckable
//!    (a grippable OD over `>= 0.5·OD`); else NotManufacturable (E0500 / E0501).
//!  - **cnc_mill** — Manufacturable IFF (Prismatic OR Axisymmetric) AND
//!    mill-chuckable AND the tool-reach pre-check does not FAIL; a freeform part is
//!    NotManufacturable (E0502), a sub-tool-radius authored fillet is
//!    NotManufacturable (E0503); a true 3D reach / enclosed void is Indeterminate.
//!  - **casting** — Indeterminate for any Extrude/Union (vertical extrude walls have
//!    0° draft, unprovable statically — E0505); a Revolve gets a best-effort
//!    re-entrant-undercut check via [`crate::sketch::Sketch::min_u`] monotonicity,
//!    else Indeterminate. We NEVER fabricate a casting PASS.
//!
//! ## APPROXIMATIONS, called out (CEO + eng + adversarial)
//!
//!  - **Tool-reach** ([`smallest_concave_radius`]) is a CONSERVATIVE SKETCH-LEVEL
//!    pre-check: it walks a Prismatic Extrude profile's authored `PathSeg::Arc`s and
//!    finds the smallest CONCAVE arc radius (an arc bulging INTO the material on the
//!    CCW-canonical loop). It catches AUTHORED-ARC fillets only — it cannot see a
//!    concavity formed by the boolean INTERACTION of features (those are
//!    Indeterminate). A spline profile's minimum curvature is not cheaply provable
//!    statically => Indeterminate for reach. This is a SEPARATE, clearly-labelled
//!    computation from [`crate::accessibility`] (which measures real 3D tool
//!    clearance in the SOLVED assembly); it does not contradict it.
//!  - **Chuckability** ([`turning_chuckable`] / mill base) is a dims-based
//!    APPROXIMATION: turning needs a cylindrical OD whose grip length is `>= 0.5·OD`;
//!    a Prismatic Extrude ALWAYS has a planar `XY` base by construction (we say so —
//!    we do NOT claim a fixture simulation). Where it genuinely cannot be read =>
//!    Indeterminate, never PASS.
//!
//! ## Determinism
//!
//! No `HashMap`: every collection is a `Vec`. Reports are emitted in deliverable /
//! shape INDEX order, so a [`PartReport`] sequence is reproducible. A determinism
//! test pins the ordering. Float comparisons are tolerance-banded (`1e-9`), never
//! bare `partial_cmp().unwrap()`.

use crate::ir::{format_value, Design, ShapeId, ShapeKind};
use crate::process::BuiltinProcess;
use crate::sketch::{circle_through, PathSeg, Point2, Sketch};
use crate::span::Span;
use std::f64::consts::PI;

/// The absolute tolerance for the static float comparisons here (a full-revolution
/// angle ≈ 2π, a degenerate radius). Matches the rest of the IR's `1e-9` band.
const TOL: f64 = 1e-9;

/// The grip ratio for turning chuckability: a part is grippable when its cylindrical
/// OD has an axial grip length of at least this fraction of its OD. A short stub
/// (`L < 0.5·OD`) cannot be safely held in a 3-jaw chuck for turning.
pub const TURNING_GRIP_RATIO: f64 = 0.5;

/// How a part is classified for manufacturability — by its CONSTRUCTION, not its top
/// builder name. See the module docs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GeometryClass {
    /// A solid of revolution about `+Z`. `full_revolution` is `true` for a complete
    /// turn (a cylinder, a circle extrude, a 360° revolve, a coaxial union/bore of
    /// those). A partial sector is NOT axisymmetric (it is classified Freeform), so
    /// this variant always carries `full_revolution = true` in practice; the flag is
    /// kept so a turning verdict can demand a FULL solid of revolution.
    Axisymmetric { full_revolution: bool },
    /// A constant cross-section prism with a planar `XY` base.
    Prismatic,
    /// Anything not PROVABLY axisymmetric or prismatic (the conservative default).
    Freeform,
}

impl GeometryClass {
    /// A short, stable, human-readable description for reports.
    pub fn describe(self) -> String {
        match self {
            GeometryClass::Axisymmetric { full_revolution: true } => {
                "Axisymmetric (full revolution, axis +Z)".to_string()
            }
            GeometryClass::Axisymmetric { full_revolution: false } => {
                "Axisymmetric (partial revolution, axis +Z)".to_string()
            }
            GeometryClass::Prismatic => "Prismatic".to_string(),
            GeometryClass::Freeform => "Freeform".to_string(),
        }
    }

    /// A short tag (no parenthetical) for inline use in a reason sentence.
    fn tag(self) -> &'static str {
        match self {
            GeometryClass::Axisymmetric { .. } => "axisymmetric",
            GeometryClass::Prismatic => "prismatic",
            GeometryClass::Freeform => "freeform",
        }
    }
}

/// The manufacturability verdict for one part under one process. Mirrors the
/// discharge engine's lattice ([`crate::discharge::Status`]): a hard
/// [`Verdict::NotManufacturable`] flips the CLI exit code; a soft
/// [`Verdict::Indeterminate`] is reported loudly but does not, on its own — and is
/// NEVER a fabricated pass.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// The part can be made by this process (a confident pass).
    Manufacturable,
    /// The part canNOT be made by this process (a confident, HARD fail).
    NotManufacturable,
    /// We could not decide statically without a kernel measurement (a SOFT fail).
    /// NEVER a silent pass.
    Indeterminate,
}

impl Verdict {
    /// The uppercase headline tag used in reports.
    pub fn tag(self) -> &'static str {
        match self {
            Verdict::Manufacturable => "MANUFACTURABLE",
            Verdict::NotManufacturable => "NOT MANUFACTURABLE",
            Verdict::Indeterminate => "INDETERMINATE",
        }
    }

    /// Whether this is a HARD failure (a confident "cannot make"). Only
    /// [`Verdict::NotManufacturable`] is hard; [`Verdict::Indeterminate`] is soft.
    pub fn is_hard_fail(self) -> bool {
        matches!(self, Verdict::NotManufacturable)
    }
}

/// One localized reason behind a verdict: a human sentence, an optional concrete
/// FIX, and the source span to caret. Reused for both the headline reason and any
/// soft note.
#[derive(Clone, Debug, PartialEq)]
pub struct Reason {
    /// The human-readable explanation (e.g. "turning requires a full solid of
    /// revolution; this part is prismatic (E0500)").
    pub text: String,
    /// A concrete remediation, when one applies (e.g. "increase the fillet radius
    /// to >= 3mm, or use fdm/sla").
    pub fix: Option<String>,
    /// The source span to caret (the disqualifying builder where derivable, else the
    /// deliverable/shape span as a fallback).
    pub span: Span,
}

impl Reason {
    fn new(text: impl Into<String>, span: Span) -> Self {
        Reason { text: text.into(), fix: None, span }
    }

    fn with_fix(mut self, fix: impl Into<String>) -> Self {
        self.fix = Some(fix.into());
        self
    }
}

/// The full manufacturability report for ONE emitted deliverable.
#[derive(Clone, Debug, PartialEq)]
pub struct PartReport {
    /// The deliverable's name (the emitted call's function name).
    pub name: String,
    /// The classified geometry class.
    pub class: GeometryClass,
    /// The effective fabrication process ident (e.g. `"cnc_mill"`).
    pub process: String,
    /// The verdict for this part under this process.
    pub verdict: Verdict,
    /// The reasons behind the verdict (the headline first, then any soft notes), in
    /// a stable order.
    pub reasons: Vec<Reason>,
    /// The source span of the deliverable / its disqualifying builder (for a caret).
    pub span: Span,
}

/// A driver input: one emitted deliverable's name, its underlying solid (if any),
/// its effective process ident (if any), and the emit span. A thin, dependency-free
/// mirror of the fields [`crate::eval::EmittedDeliverable`] carries, so the analyzer
/// does not depend on the evaluator's value types.
#[derive(Clone, Debug, PartialEq)]
pub struct EmittedPart {
    /// The deliverable's name.
    pub name: String,
    /// The underlying solid shape, or `None` (a purchased standard part).
    pub shape: Option<ShapeId>,
    /// The effective process ident, or `None` (no process resolved — e.g. a
    /// purchased part, or a build with no default process). For a routed part this
    /// mirrors the first step; the full routing is in [`EmittedPart::plan`].
    pub process: Option<String>,
    /// An ORDERED multi-step process plan (Milestone 11), when the part was routed
    /// with `route(turning, cnc_mill)`. `None` = no plan = the single-process
    /// behavior. When `Some`, the CLI reports a numbered routing via
    /// [`route_report`] instead of the single-process [`report`].
    pub plan: Option<Vec<String>>,
    /// The emit statement's source span (the fallback caret).
    pub span: Span,
}

// ---------------------------------------------------------------------------
// M10.b — the classifier
// ---------------------------------------------------------------------------

/// Classify a shape's [`GeometryClass`] by a pure, deterministic descent of the
/// construction history. The `match` over [`ShapeKind`] is EXHAUSTIVE (no `_`
/// wildcard) so a new builder variant is a COMPILE error here, never silently
/// mis-classified.
///
/// Keyed on the SKETCH PROFILE + revolve angle + axis-coincidence, NEVER on the top
/// builder name alone (a circle extrude is a cylinder; a partial revolve is NOT a
/// solid of revolution). The default is the conservative [`GeometryClass::Freeform`].
///
/// The descent MEMOIZES each shape's class by [`ShapeId`] (a `Vec<Memo>` keyed on the
/// shape index), so a shape REFERENCED TWICE (e.g. `union(a, a)`, or a shared
/// subtree of a DAG) classifies the SAME both times rather than false-failing the
/// second occurrence. An in-progress marker still terminates a genuine cycle
/// (=> `Freeform` on a true back-edge), but a legitimate DAG re-reference returns the
/// cached class.
pub fn classify(design: &Design, shape: ShapeId) -> GeometryClass {
    classify_inner(design, shape, &mut vec![Memo::Unvisited; design.shapes.len()])
}

/// The memoization cell for one shape during a [`classify`] descent: not yet seen,
/// currently on the recursion stack (a back-edge to it is a cycle), or resolved to a
/// known class (reusable for a repeated DAG reference).
#[derive(Clone, Copy)]
enum Memo {
    /// Not yet visited.
    Unvisited,
    /// On the current recursion stack: a re-entry here is a genuine cycle.
    InProgress,
    /// Resolved to a class; reuse it for any later reference to this shape.
    Done(GeometryClass),
}

/// The recursive worker. `cache` memoizes each shape's class so a repeated DAG
/// reference (`union(a, a)`) returns the same class; an `InProgress` marker makes a
/// genuine cycle terminate (=> `Freeform` on a true back-edge).
fn classify_inner(design: &Design, shape: ShapeId, cache: &mut [Memo]) -> GeometryClass {
    let Some(s) = design.shapes.get(shape.0) else {
        // A dangling id is not provably anything: conservative Freeform.
        return GeometryClass::Freeform;
    };
    // Reuse a resolved class for a repeated reference; a back-edge to an in-progress
    // shape is a genuine cycle => conservative Freeform.
    match cache.get(shape.0).copied() {
        Some(Memo::Done(class)) => return class,
        Some(Memo::InProgress) => return GeometryClass::Freeform,
        // Unvisited, or an out-of-range index (treated as a cycle/unknown below).
        Some(Memo::Unvisited) => {}
        None => return GeometryClass::Freeform,
    }
    if let Some(slot) = cache.get_mut(shape.0) {
        *slot = Memo::InProgress;
    }

    let class = match &s.kind {
        // A datum axis is not geometry — it never reaches here as a deliverable, but
        // when descended (e.g. as a cylinder's axis input) it is ignored by the
        // caller; classifying it alone is conservatively Freeform (it has no solid).
        ShapeKind::Axis => GeometryClass::Freeform,

        // A cylinder is the canonical full solid of revolution about +Z.
        ShapeKind::Cylinder { .. } => GeometryClass::Axisymmetric { full_revolution: true },

        // A gear blank is PRISMATIC: the teeth need hobbing/milling — a gear is NOT
        // turning-capable, so we do not call it axisymmetric. A HELICAL gear (a
        // non-zero helix angle => a twisted tooth extrude) is Freeform.
        ShapeKind::Gear { helix_angle, .. } => {
            if helix_angle.value.abs() <= TOL {
                GeometryClass::Prismatic
            } else {
                GeometryClass::Freeform
            }
        }

        // A revolve is a solid of revolution IFF it is a FULL turn (≈ 2π) AND the
        // profile is VALID AND lies strictly off (or on) the +Z axis. A PARTIAL
        // revolve (a sector) is NOT a solid of revolution, not turnable => Freeform.
        // An INVALID profile (the kernel build path rejects it — geom.rs E0431) is not
        // provably any clean class => Freeform. A profile that STRADDLES the +Z axis
        // (min_u < 0) is not a provable solid of revolution (the kernel rejects it —
        // geom.rs E0433) => Freeform, NOT Axisymmetric.
        ShapeKind::Revolve { profile, angle } => {
            if profile.validate().is_err() {
                GeometryClass::Freeform
            } else if (angle.value - 2.0 * PI).abs() <= TOL && profile.min_u() >= -TOL {
                GeometryClass::Axisymmetric { full_revolution: true }
            } else {
                GeometryClass::Freeform
            }
        }

        // An extrude is classified by its PROFILE + twist:
        //  - a non-zero twist makes a twisted prism => Freeform;
        //  - a CIRCLE profile is a cylinder reached via the XY path => Axisymmetric;
        //  - a polygon/arc profile is Prismatic IF it has no concave arc tighter than
        //    the (process-independent here) classification check, else Freeform. We
        //    keep a normal polygonal/arc prism Prismatic at classify time; the
        //    sub-tool-radius reach FAIL is a per-PROCESS verdict (M10.d), not a class.
        ShapeKind::Extrude { profile, twist, .. } => {
            if profile.validate().is_err() {
                // An invalid profile (negative-radius circle, degenerate path — the
                // kernel build path rejects it, geom.rs E0431) is not provably any
                // clean class => Freeform.
                GeometryClass::Freeform
            } else if twist.value.abs() > TOL {
                GeometryClass::Freeform
            } else {
                match profile {
                    Sketch::Circle { .. } => {
                        GeometryClass::Axisymmetric { full_revolution: true }
                    }
                    Sketch::Path { .. } => {
                        // A polygon/arc prism is Prismatic. (Splines do not disqualify
                        // the PRISMATIC class — a spline-walled prism is still a
                        // constant-section prism; reach over it is what is
                        // Indeterminate per-process, not the class.)
                        GeometryClass::Prismatic
                    }
                }
            }
        }

        // A loft skins changing sections => Freeform.
        ShapeKind::Loft { .. } => GeometryClass::Freeform,

        // A packaging pocket is a complex printed cavity (a block with a
        // clearance-grown box cut out, plus an optional frustum lead-in) => Freeform.
        ShapeKind::Pocket { .. } => GeometryClass::Freeform,

        // A bore descends its blank (inputs[0]). A coaxial bore (the only bore the
        // kernel builds today — bore_hole always lowers coaxial with global Z)
        // PRESERVES the blank's class: a bored cylinder stays Axisymmetric.
        ShapeKind::BoreHole { .. } => match s.inputs.first() {
            Some(&blank) => classify_inner(design, blank, cache),
            None => GeometryClass::Freeform,
        },

        // A union recurses over its inputs:
        //  - Axisymmetric ONLY IF every input is Axisymmetric (all axisymmetric
        //    primitives are +Z today, so a union of them is coaxial);
        //  - else Prismatic if every input is Prismatic-or-Axisymmetric;
        //  - else Freeform.
        ShapeKind::Union => {
            let mut all_axisymmetric = true;
            let mut all_prismatic_or_axisymmetric = true;
            let mut any_input = false;
            for &input in &s.inputs {
                // An Axis input is a datum, not a solid: ignore it.
                if matches!(
                    design.shapes.get(input.0).map(|x| &x.kind),
                    Some(ShapeKind::Axis)
                ) {
                    continue;
                }
                any_input = true;
                match classify_inner(design, input, cache) {
                    GeometryClass::Axisymmetric { full_revolution: true } => {}
                    GeometryClass::Axisymmetric { full_revolution: false } => {
                        // A partial-revolution member is not a clean +Z solid of
                        // revolution: it is not axisymmetric and not prismatic.
                        all_axisymmetric = false;
                        all_prismatic_or_axisymmetric = false;
                    }
                    GeometryClass::Prismatic => {
                        all_axisymmetric = false;
                    }
                    GeometryClass::Freeform => {
                        all_axisymmetric = false;
                        all_prismatic_or_axisymmetric = false;
                    }
                }
            }
            if !any_input {
                GeometryClass::Freeform
            } else if all_axisymmetric {
                GeometryClass::Axisymmetric { full_revolution: true }
            } else if all_prismatic_or_axisymmetric {
                GeometryClass::Prismatic
            } else {
                GeometryClass::Freeform
            }
        }

        // An opaque/fallback stub is not provably anything => Freeform.
        ShapeKind::Opaque => GeometryClass::Freeform,
    };

    // Memoize the resolved class so a later DAG re-reference to this shape returns the
    // same class (rather than the false-fail a shared-visited array produced).
    if let Some(slot) = cache.get_mut(shape.0) {
        *slot = Memo::Done(class);
    }
    class
}

// ---------------------------------------------------------------------------
// M10.c — per-process verdict + the M10.d/e helpers
// ---------------------------------------------------------------------------

/// Analyze every emitted deliverable, producing one [`PartReport`] each, in
/// deliverable INDEX order (deterministic). A deliverable with no underlying solid
/// (a purchased standard part) or no resolved process is reported as Indeterminate
/// with an explanatory note — never silently dropped, never a fabricated pass.
pub fn analyze(design: &Design, emits: &[EmittedPart]) -> Vec<PartReport> {
    emits.iter().map(|e| report(design, e)).collect()
}

/// Build the [`PartReport`] for ONE emitted deliverable.
pub fn report(design: &Design, emit: &EmittedPart) -> PartReport {
    // A purchased part / a deliverable with no solid: classify Freeform (no shape)
    // and report it as a non-verdict note (never a fabricated pass/fail).
    let Some(shape) = emit.shape else {
        return PartReport {
            name: emit.name.clone(),
            class: GeometryClass::Freeform,
            process: emit.process.clone().unwrap_or_else(|| "(none)".to_string()),
            verdict: Verdict::Indeterminate,
            reasons: vec![Reason::new(
                "this deliverable has no fabrication geometry (a purchased standard part \
                 has no manufacturing process to analyze)",
                emit.span,
            )],
            span: emit.span,
        };
    };

    let class = classify(design, shape);
    let span = shape_span(design, shape, emit.span);

    // Resolve the process ident to a built-in process. A purchased / unknown process
    // is Indeterminate (we have no rules for it) — never a fabricated pass.
    let Some(process_ident) = emit.process.clone() else {
        return PartReport {
            name: emit.name.clone(),
            class,
            process: "(none)".to_string(),
            verdict: Verdict::Indeterminate,
            reasons: vec![Reason::new(
                "no fabrication process is set for this deliverable (set `process <ident>;` in \
                 main, or `part.process = <ident>;`) — manufacturability is indeterminate",
                span,
            )],
            span,
        };
    };
    let Some(process) = BuiltinProcess::from_ident(&process_ident) else {
        return PartReport {
            name: emit.name.clone(),
            class,
            process: process_ident.clone(),
            verdict: Verdict::Indeterminate,
            reasons: vec![Reason::new(
                format!(
                    "`{process_ident}` is not a built-in fabrication process \
                     (fdm/sla/cnc_mill/turning/casting); manufacturability is indeterminate"
                ),
                span,
            )],
            span,
        };
    };

    let (verdict, reasons) = verdict_for(design, shape, class, process, span);
    PartReport {
        name: emit.name.clone(),
        class,
        process: process_ident,
        verdict,
        reasons,
        span,
    }
}

/// The per-process verdict + its reasons for a classified shape.
fn verdict_for(
    design: &Design,
    shape: ShapeId,
    class: GeometryClass,
    process: BuiltinProcess,
    span: Span,
) -> (Verdict, Vec<Reason>) {
    match process {
        // Additive prints anything: Manufacturable for ANY class, with a soft note.
        BuiltinProcess::Fdm | BuiltinProcess::Sla => {
            let note = format!(
                "{} (additive) prints any geometry; the {} class is buildable layer-by-layer \
                 (overhang/support is a slicer concern, not a feasibility one)",
                process.ident(),
                class.tag()
            );
            (Verdict::Manufacturable, vec![Reason::new(note, span)])
        }

        BuiltinProcess::Turning => verdict_turning(design, shape, class, span),
        BuiltinProcess::CncMill => verdict_cnc_mill(design, shape, class, process, span),
        BuiltinProcess::Casting => verdict_casting(design, shape, class, span),
    }
}

/// turning — Manufacturable IFF Axisymmetric{full} AND turning-chuckable.
fn verdict_turning(
    design: &Design,
    shape: ShapeId,
    class: GeometryClass,
    span: Span,
) -> (Verdict, Vec<Reason>) {
    match class {
        GeometryClass::Axisymmetric { full_revolution: true } => {
            // The class is right; now check chuckability from the dims.
            match turning_chuckable(design, shape) {
                Chuckable::Yes { od, grip } => {
                    let note = format!(
                        "turning — grippable OD {}mm over {}mm (grip length >= {}·OD) \
                         [chuckability is a dims approximation, not a fixture sim]",
                        format_value(od),
                        format_value(grip),
                        format_value(TURNING_GRIP_RATIO)
                    );
                    (Verdict::Manufacturable, vec![Reason::new(note, span)])
                }
                Chuckable::TooShort { od, grip } => {
                    let r = Reason::new(
                        format!(
                            "turning not chuckable — the cylindrical OD {}mm has a grip length of \
                             only {}mm (need >= {}·OD = {}mm) (E0501)",
                            format_value(od),
                            format_value(grip),
                            format_value(TURNING_GRIP_RATIO),
                            format_value(TURNING_GRIP_RATIO * od)
                        ),
                        span,
                    )
                    .with_fix(
                        "lengthen the part to a grip length >= 0.5·OD, add a sacrificial grip stub, \
                         or use fdm/sla",
                    );
                    (Verdict::NotManufacturable, vec![r])
                }
                Chuckable::Unknown => {
                    let r = Reason::new(
                        "turning chuckability could not be read from the part's dimensions \
                         (no clean cylindrical OD / axial length) — left indeterminate, not \
                         silently passed",
                        span,
                    );
                    (Verdict::Indeterminate, vec![r])
                }
            }
        }
        // Any non-full-revolution class cannot be turned: a confident E0500.
        other => {
            let r = Reason::new(
                format!(
                    "turning requires a full solid of revolution; this part is {} (E0500)",
                    other.tag()
                ),
                span,
            )
            .with_fix(
                "use fdm/sla, or route(turning, cnc_mill) if it has prismatic features",
            );
            (Verdict::NotManufacturable, vec![r])
        }
    }
}

/// cnc_mill — Manufacturable IFF (Prismatic OR Axisymmetric) AND mill-chuckable AND
/// the tool-reach pre-check does not FAIL. Freeform => E0502. A sub-tool-radius
/// authored fillet => E0503. A true 3D reach / enclosed void => Indeterminate.
fn verdict_cnc_mill(
    design: &Design,
    shape: ShapeId,
    class: GeometryClass,
    process: BuiltinProcess,
    span: Span,
) -> (Verdict, Vec<Reason>) {
    // (1) A freeform part is not millable with a 3-axis prismatic process: E0502.
    if class == GeometryClass::Freeform {
        let r = Reason::new(
            "cnc_mill cannot machine a freeform part on a 3-axis prismatic process (E0502)",
            span,
        )
        .with_fix("use fdm/sla, or split it into prismatic/turned features");
        return (Verdict::NotManufacturable, vec![r]);
    }

    let tool_radius = process_length_param(process, "tool_radius").unwrap_or(1.0);
    let mut reasons = Vec::new();
    let mut indeterminate = false;

    // (2) The tool-reach pre-check over an authored prism profile (M10.d), computed
    // ONCE. It is a FAIL (E0503), a soft Indeterminate (a spline / 3D-reach
    // question), or a clean pass with nothing to report.
    match tool_reach(design, shape, class, tool_radius) {
        Reach::FailConcave { radius } => {
            let r = Reason::new(
                format!(
                    "concave radius {}mm at a fillet < tool radius {}mm (E0503) \
                     [sketch-profile pre-check: authored arcs only, not boolean concavities]",
                    fmt_len(radius),
                    format_value(tool_radius)
                ),
                span,
            )
            .with_fix(format!(
                "increase the fillet radius to >= {}mm, or use fdm/sla",
                format_value(tool_radius)
            ));
            return (Verdict::NotManufacturable, vec![r]);
        }
        Reach::Indeterminate { detail } => {
            indeterminate = true;
            reasons.push(Reason::new(
                format!("cnc_mill tool-reach is indeterminate — {detail}"),
                span,
            ));
        }
        Reach::Ok => {}
    }

    // (3) Mill chuckability (M10.e). A Prismatic Extrude ALWAYS has a planar XY base
    // by construction (we say so — not a fixture sim). A pure cylinder milled is a
    // WARNING (clamp on the OD in a collet / needs a flat), NOT a fail.
    match class {
        GeometryClass::Prismatic => {
            reasons.push(Reason::new(
                "cnc_mill — a prismatic part has a planar XY base to clamp on by construction \
                 (mill-chuckable; this is a by-construction fact, not a fixture simulation)",
                span,
            ));
        }
        GeometryClass::Axisymmetric { .. } => {
            reasons.push(Reason::new(
                "cnc_mill — an axisymmetric (round) part has no flat to clamp: hold it on the OD \
                 in a collet or machine a flat first (WARNING, not a fail)",
                span,
            ));
        }
        GeometryClass::Freeform => {
            // Already returned above; kept exhaustive for the completeness guard.
        }
    }

    // If the reach was indeterminate, the verdict is Indeterminate (a soft fail,
    // never a fabricated pass); otherwise Manufacturable.
    if indeterminate {
        (Verdict::Indeterminate, reasons)
    } else {
        // Prepend the headline pass reason.
        let mut out = vec![Reason::new(
            format!("cnc_mill — a {} part is millable on a 3-axis prismatic process", class.tag()),
            span,
        )];
        out.extend(reasons);
        (Verdict::Manufacturable, out)
    }
}

/// casting — Indeterminate for any Extrude/Union (vertical extrude walls have 0°
/// draft, unprovable statically — E0505); a Revolve gets a best-effort
/// re-entrant-undercut check via min_u monotonicity, else Indeterminate. We NEVER
/// fabricate a casting PASS.
fn verdict_casting(
    design: &Design,
    shape: ShapeId,
    _class: GeometryClass,
    span: Span,
) -> (Verdict, Vec<Reason>) {
    let kind = design.shapes.get(shape.0).map(|s| &s.kind);
    match kind {
        Some(ShapeKind::Revolve { profile, angle }) if (angle.value - 2.0 * PI).abs() <= TOL => {
            // A full revolve: best-effort re-entrant undercut check. A profile whose
            // radius (u) is monotonic in height (v) has no re-entrant pocket that
            // would trap the mold; a non-monotonic profile MIGHT — we cannot prove
            // the draft statically, so it stays Indeterminate.
            if profile_radius_is_monotonic(profile) {
                let r = Reason::new(
                    "casting — the revolved profile's radius is monotonic in height (no re-entrant \
                     undercut detected by the static min_u check) BUT cast draft cannot be verified \
                     statically (E0505); model draft explicitly or 3D-print [best-effort \
                     undercut check only]",
                    span,
                )
                .with_fix("model draft angles explicitly on the profile, or use fdm/sla");
                (Verdict::Indeterminate, vec![r])
            } else {
                let r = Reason::new(
                    "casting — the revolved profile is non-monotonic in radius: a possible \
                     re-entrant undercut, and cast draft cannot be verified statically (E0505)",
                    span,
                )
                .with_fix("remove the undercut / model draft explicitly, or use fdm/sla");
                (Verdict::Indeterminate, vec![r])
            }
        }
        _ => {
            // Any Extrude/Union (and any other body): vertical walls have 0° draft,
            // unprovable statically. Indeterminate, never a fabricated PASS.
            let r = Reason::new(
                "casting draft cannot be verified statically; vertical extrude walls have 0deg \
                 draft — model draft explicitly or 3D-print (E0505)",
                span,
            )
            .with_fix("model draft angles explicitly, or use fdm/sla");
            (Verdict::Indeterminate, vec![r])
        }
    }
}

// ---------------------------------------------------------------------------
// M11.b — multi-step manufacturing routing (process plans)
// ---------------------------------------------------------------------------
//
// A part may declare an ORDERED process plan (`route(turning, cnc_mill)`):
// turn the axisymmetric core, then mill the prismatic feature. `route_report`
// answers, HONESTLY and statically: do the steps, in order, COVER the part's
// top-level construction members?
//
// HONEST scope (adversarial + Codex: do NOT rubber-stamp). The IR has ONE opaque
// construction graph per part — no core-vs-features split — so the only thing we
// can PROVE is decomposition by the part's TOP-LEVEL UNION members (exactly what
// `classify` descends): a Union's inputs are the candidate features; a non-union
// is a single member. We classify each member and ask whether the steps, in order,
// cover them. A part the steps cannot each prove a member for (a single freeform
// body, or members no step can cover) is INDETERMINATE — never a fabricated pass.

/// One step of a verified routing: the process, what it PRODUCES (the member /
/// feature it makes), its per-step verdict, and a localized reason.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteStep {
    /// The 1-based step index in the routing (for the numbered report).
    pub index: usize,
    /// The built-in process ident for this step (e.g. `"turning"`).
    pub process: String,
    /// A human description of what this step PRODUCES / clamps on (e.g.
    /// "produce axisymmetric core (OD 20mm, chuck on OD)").
    pub made: String,
    /// This step's verdict (Manufacturable if it covers a member; NotManufacturable
    /// if no member of its class remains — E0521; Indeterminate if undecidable).
    pub verdict: Verdict,
    /// A localized reason for this step's verdict.
    pub reason: Reason,
}

/// The full routing report for ONE routed deliverable: its steps (in order) + an
/// overall verdict. Determinism: steps are emitted in routing order.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteReport {
    /// The deliverable's name.
    pub name: String,
    /// The ordered routing steps (process idents), as declared.
    pub steps: Vec<String>,
    /// The per-step routing analysis, in routing order.
    pub step_reports: Vec<RouteStep>,
    /// The overall verdict: Manufacturable iff EVERY member is covered by some step
    /// AND no step failed; NotManufacturable iff a step could not be produced
    /// (E0521); Indeterminate iff the part is not decomposable into the steps from
    /// its construction graph (a soft fail, never a fabricated pass).
    pub verdict: Verdict,
    /// The source span of the deliverable / its disqualifying builder.
    pub span: Span,
}

/// Whether a routing step's process COVERS a member of the given class.
///
///  - `turning` covers an `Axisymmetric{full}` member (it grips the OD);
///  - `cnc_mill` covers a `Prismatic` member (it clamps a flat);
///  - additive (`fdm`/`sla`) covers ANY member (it prints layer-by-layer);
///  - `casting` covers nothing we can prove statically (cast draft is unprovable).
fn step_covers(process: BuiltinProcess, class: GeometryClass) -> bool {
    match process {
        BuiltinProcess::Turning => {
            matches!(class, GeometryClass::Axisymmetric { full_revolution: true })
        }
        BuiltinProcess::CncMill => matches!(class, GeometryClass::Prismatic),
        BuiltinProcess::Fdm | BuiltinProcess::Sla => true,
        BuiltinProcess::Casting => false,
    }
}

/// The per-PROCESS verdict for ONE routing member, running the SAME dims/reach checks
/// the single-process path runs — so a routing step does NOT rubber-stamp a member by
/// CLASS alone (the [`step_covers`] coverage test) while bypassing the per-process
/// feasibility checks. A turning step still enforces chuckability (E0501 on a too-short
/// grip); a milling step still enforces tool-reach (E0503 on a sub-tool-radius fillet);
/// additive is unconditionally Manufacturable. Delegates to the SAME
/// [`verdict_turning`]/[`verdict_cnc_mill`] primitives the single-process verdict uses
/// (one source of truth), so the two paths can never disagree on a member.
fn feature_verdict(
    design: &Design,
    process: BuiltinProcess,
    member_shape: ShapeId,
    class: GeometryClass,
    span: Span,
) -> (Verdict, Vec<Reason>) {
    match process {
        // Additive prints any member layer-by-layer: unconditionally Manufacturable.
        BuiltinProcess::Fdm | BuiltinProcess::Sla => (Verdict::Manufacturable, Vec::new()),
        // Turning => the same chuckability check (E0501 on TooShort) as the single
        // path.
        BuiltinProcess::Turning => verdict_turning(design, member_shape, class, span),
        // CncMill => the same tool-reach (E0503 on FailConcave) + chuckability checks.
        BuiltinProcess::CncMill => {
            verdict_cnc_mill(design, member_shape, class, process, span)
        }
        // Casting covers nothing we can prove statically; `step_covers` never picks it,
        // so this is only reached defensively => Indeterminate, never a fabricated pass.
        BuiltinProcess::Casting => (
            Verdict::Indeterminate,
            vec![Reason::new(
                "casting cannot be statically proven to cover any member (cast draft is \
                 unprovable without a kernel measurement)",
                span,
            )],
        ),
    }
}

/// The TOP-LEVEL construction members of a shape, each classified — the candidate
/// features a routing must cover. A `Union`'s non-`Axis` inputs are the members
/// (its top-level features); any other body is a SINGLE member (itself). This reads
/// the construction graph exactly as `classify` descends, but stops at the top
/// level so a routing can name a member per step.
fn route_members(design: &Design, shape: ShapeId) -> Vec<(ShapeId, GeometryClass)> {
    match design.shapes.get(shape.0).map(|s| &s.kind) {
        Some(ShapeKind::Union) => {
            let inputs = design
                .shapes
                .get(shape.0)
                .map(|s| s.inputs.clone())
                .unwrap_or_default();
            let mut members = Vec::new();
            for input in inputs {
                // A datum axis input is not a solid member: skip it.
                if matches!(
                    design.shapes.get(input.0).map(|x| &x.kind),
                    Some(ShapeKind::Axis)
                ) {
                    continue;
                }
                members.push((input, classify(design, input)));
            }
            if members.is_empty() {
                vec![(shape, classify(design, shape))]
            } else {
                members
            }
        }
        // A non-union (or a dangling id) is a single monolithic member: itself.
        _ => vec![(shape, classify(design, shape))],
    }
}

/// A short human description of what a step PRODUCES for a covered member, naming
/// the datum it clamps on. `turned_od` is the largest cylindrical OD read so far
/// (the turned core's OD), so a milling step can say it clamps on the turned OD.
fn made_description(
    process: BuiltinProcess,
    class: GeometryClass,
    od: Option<f64>,
    turned_od: Option<f64>,
) -> String {
    match process {
        BuiltinProcess::Turning => match od {
            Some(od) => format!(
                "produce axisymmetric core (OD {}mm, chuck on OD)",
                format_value(od)
            ),
            None => "produce axisymmetric core (chuck on OD)".to_string(),
        },
        BuiltinProcess::CncMill => match (class, turned_od) {
            (GeometryClass::Prismatic, Some(t)) => format!(
                "mill the prismatic feature (clamp on the turned OD {}mm)",
                format_value(t)
            ),
            (GeometryClass::Prismatic, None) => {
                "mill the prismatic feature (clamp on the planar XY base)".to_string()
            }
            _ => "mill the feature".to_string(),
        },
        BuiltinProcess::Fdm | BuiltinProcess::Sla => {
            format!("print the {} feature additively", class.tag())
        }
        BuiltinProcess::Casting => "cast the feature".to_string(),
    }
}

/// Build the [`RouteReport`] for ONE routed deliverable: validate the routing, then
/// check whether the steps, in order, cover the part's top-level members.
///
/// The routing is **Manufacturable** iff every member is covered by some step in
/// order (a `turning` step grips an axisymmetric member's OD; a `cnc_mill` step
/// clamps a prismatic member, on the turned OD if a turning step preceded it). A
/// step that finds NO member of its class to produce is **NotManufacturable**
/// (E0521). A part not decomposable into the steps from its construction graph (a
/// single freeform body, or members no step covers) is **Indeterminate** — never a
/// fabricated pass.
pub fn route_report(
    design: &Design,
    name: &str,
    shape: Option<ShapeId>,
    steps: &[String],
    fallback_span: Span,
) -> RouteReport {
    let span = match shape {
        Some(s) => shape_span(design, s, fallback_span),
        None => fallback_span,
    };

    // (1) Validate the routing is non-empty (E0520) and each step a real process.
    if steps.is_empty() {
        return RouteReport {
            name: name.to_string(),
            steps: steps.to_vec(),
            step_reports: vec![],
            verdict: Verdict::NotManufacturable,
            span,
        };
    }
    for (i, step) in steps.iter().enumerate() {
        if BuiltinProcess::from_ident(step).is_none() {
            let reason = Reason::new(
                format!(
                    "step {} `{}` is not a built-in fabrication process \
                     (fdm/sla/cnc_mill/turning/casting) (E0521)",
                    i + 1,
                    step
                ),
                span,
            );
            let step_report = RouteStep {
                index: i + 1,
                process: step.clone(),
                made: "(invalid process)".to_string(),
                verdict: Verdict::NotManufacturable,
                reason,
            };
            return RouteReport {
                name: name.to_string(),
                steps: steps.to_vec(),
                step_reports: vec![step_report],
                verdict: Verdict::NotManufacturable,
                span,
            };
        }
    }

    // A routed deliverable with no fabrication geometry (a purchased part): nothing
    // to decompose => Indeterminate, never a fabricated pass.
    let Some(shape) = shape else {
        let step_reports = steps
            .iter()
            .enumerate()
            .map(|(i, step)| RouteStep {
                index: i + 1,
                process: step.clone(),
                made: "(no geometry)".to_string(),
                verdict: Verdict::Indeterminate,
                reason: Reason::new(
                    "this routed deliverable has no fabrication geometry to decompose \
                     (a purchased standard part) — routing is indeterminate",
                    span,
                ),
            })
            .collect();
        return RouteReport {
            name: name.to_string(),
            steps: steps.to_vec(),
            step_reports,
            verdict: Verdict::Indeterminate,
            span,
        };
    };

    // (2) Decompose the part into its top-level construction members + classes.
    let members = route_members(design, shape);
    // A FREEFORM member is the undecidable case: turning/milling cannot PROVE a
    // decomposition of a freeform body from the construction graph, so a routing
    // that leaves a freeform member unmade is INDETERMINATE (never a confident
    // fail, never a fabricated pass). A part with only KNOWN-class members
    // (axisymmetric/prismatic) is decidable: a mis-ordered / incomplete route over
    // it is a confident E0521. (An additive fdm/sla step covers a freeform member,
    // so `has_undecidable` only counts freeform members no step in the route can
    // make.)
    let route_has_additive = steps
        .iter()
        .filter_map(|s| BuiltinProcess::from_ident(s))
        .any(|p| matches!(p, BuiltinProcess::Fdm | BuiltinProcess::Sla));
    let has_undecidable = members
        .iter()
        .any(|(_, class)| matches!(class, GeometryClass::Freeform) && !route_has_additive);

    // Track which members are still uncovered (by index into `members`).
    let mut covered = vec![false; members.len()];
    // The largest cylindrical OD turned so far (for the "clamp on the turned OD"
    // message), and a step-by-step routing.
    let mut turned_od: Option<f64> = None;
    let mut step_reports: Vec<RouteStep> = Vec::with_capacity(steps.len());
    // The verdict for a step that produces nothing / a member left uncovered:
    // Indeterminate when the part has an undecidable (freeform) member the route
    // cannot decompose, else a confident hard E0521.
    let uncovered_verdict = if has_undecidable {
        Verdict::Indeterminate
    } else {
        Verdict::NotManufacturable
    };
    let mut overall = Verdict::Manufacturable;

    for (i, step) in steps.iter().enumerate() {
        // Each step is a validated process by now.
        let process = BuiltinProcess::from_ident(step).expect("validated above");
        // Find the first still-uncovered member this step can produce.
        let pick = members
            .iter()
            .enumerate()
            .find(|(mi, (_, class))| !covered[*mi] && step_covers(process, *class));

        match pick {
            Some((mi, (mshape, class))) => {
                // Mark the member covered in ALL cases (including a hard per-process
                // fail), so a later step of the same class does NOT re-pick it and mask
                // the failure with a fabricated pass.
                covered[mi] = true;
                let od = od_and_length(design, *mshape, &mut vec![false; design.shapes.len()])
                    .map(|(od, _)| od);
                if process == BuiltinProcess::Turning {
                    // The turned core's OD becomes the datum a later milling step
                    // clamps on. Keep the largest OD turned so far.
                    if let Some(od) = od {
                        turned_od = Some(match turned_od {
                            Some(t) if t >= od => t,
                            _ => od,
                        });
                    }
                }
                // Run the SAME per-process feasibility checks the single-process path
                // runs (chuckability E0501 / tool-reach E0503), so a routing step
                // never rubber-stamps a member by class alone.
                let (member_verdict, member_reasons) =
                    feature_verdict(design, process, *mshape, *class, span);
                let made = made_description(process, *class, od, turned_od);
                match member_verdict {
                    Verdict::Manufacturable => {
                        let reason = Reason::new(
                            format!(
                                "step {}: {} — {} ({} member covered)",
                                i + 1,
                                step,
                                made,
                                class.tag()
                            ),
                            span,
                        );
                        step_reports.push(RouteStep {
                            index: i + 1,
                            process: step.clone(),
                            made,
                            verdict: Verdict::Manufacturable,
                            reason,
                        });
                    }
                    // A hard per-process fail (E05xx): the step covers this member's
                    // class but cannot actually make it. Carry the hard verdict + its
                    // E05xx reason; the member stays covered so no later step masks it.
                    Verdict::NotManufacturable => {
                        let reason = member_reasons.into_iter().next().unwrap_or_else(|| {
                            Reason::new(
                                format!(
                                    "step {} `{}` cannot make the {} member it covers",
                                    i + 1,
                                    step,
                                    class.tag()
                                ),
                                span,
                            )
                        });
                        step_reports.push(RouteStep {
                            index: i + 1,
                            process: step.clone(),
                            made: format!("{made} (NOT manufacturable)"),
                            verdict: Verdict::NotManufacturable,
                            reason,
                        });
                        overall = worse_verdict(overall, Verdict::NotManufacturable);
                    }
                    // An undecidable member feasibility (e.g. a kernel-measured reach):
                    // an Indeterminate step, never a fabricated pass.
                    Verdict::Indeterminate => {
                        let reason = member_reasons.into_iter().next().unwrap_or_else(|| {
                            Reason::new(
                                format!(
                                    "step {} `{}` feasibility for the {} member is indeterminate",
                                    i + 1,
                                    step,
                                    class.tag()
                                ),
                                span,
                            )
                        });
                        step_reports.push(RouteStep {
                            index: i + 1,
                            process: step.clone(),
                            made: format!("{made} (indeterminate)"),
                            verdict: Verdict::Indeterminate,
                            reason,
                        });
                        overall = worse_verdict(overall, Verdict::Indeterminate);
                    }
                }
            }
            None => {
                // This step found NO member of its class to produce. On a part with a
                // freeform member the route cannot prove (uncovered_verdict ==
                // Indeterminate), this is the honest "not decomposable" soft fail; on
                // a part of known-class members it is a confident E0521 (this process
                // cannot make any remaining feature of this part).
                let class_hint = match process {
                    BuiltinProcess::Turning => "no full axisymmetric (turnable) member",
                    BuiltinProcess::CncMill => "no prismatic (millable) member",
                    BuiltinProcess::Casting => "casting cannot be statically proven for any member",
                    BuiltinProcess::Fdm | BuiltinProcess::Sla => "no member remains to print",
                };
                let reason = if uncovered_verdict == Verdict::Indeterminate {
                    Reason::new(
                        format!(
                            "step {} `{}` cannot be verified: this part is not decomposable \
                             into [{}] from its construction graph ({}) — indeterminate \
                             [D0520 soft fail, never a fabricated pass]",
                            i + 1,
                            step,
                            steps.join(" -> "),
                            class_hint
                        ),
                        span,
                    )
                    .with_fix("model the part as a coaxial union of provable features, or use fdm/sla")
                } else {
                    Reason::new(
                        format!(
                            "step {} `{}` cannot be produced for this part's class: {} (E0521)",
                            i + 1,
                            step,
                            class_hint
                        ),
                        span,
                    )
                    .with_fix("reorder the route so each step has a member to make, or use fdm/sla")
                };
                step_reports.push(RouteStep {
                    index: i + 1,
                    process: step.clone(),
                    made: "(nothing to produce)".to_string(),
                    verdict: uncovered_verdict,
                    reason,
                });
                overall = worse_verdict(overall, uncovered_verdict);
            }
        }
    }

    // (3) After all steps: any member STILL uncovered means the route does not make
    // every feature. A freeform uncovered member is Indeterminate (undecomposable);
    // a known-class uncovered member is a confident E0521. Append one explanatory
    // pseudo-step carrying the honest message.
    let uncovered: Vec<&str> = members
        .iter()
        .enumerate()
        .filter(|(mi, _)| !covered[*mi])
        .map(|(_, (_, class))| class.tag())
        .collect();
    if !uncovered.is_empty() {
        let steps_str = steps.join(" -> ");
        let (verdict, text) = if uncovered_verdict == Verdict::Indeterminate {
            (
                Verdict::Indeterminate,
                format!(
                    "route({}) cannot be verified: this part is not decomposable into [{}] from \
                     its construction graph ({} uncovered member(s): {}) [D0520 soft fail — \
                     never a fabricated pass]",
                    steps_str,
                    steps_str,
                    uncovered.len(),
                    uncovered.join(", ")
                ),
            )
        } else {
            (
                Verdict::NotManufacturable,
                format!(
                    "route({}) does not make every feature: {} known-class member(s) left \
                     uncovered ({}) (E0521)",
                    steps_str,
                    uncovered.len(),
                    uncovered.join(", ")
                ),
            )
        };
        step_reports.push(RouteStep {
            index: steps.len() + 1,
            process: "(verify)".to_string(),
            made: "(uncovered features)".to_string(),
            verdict,
            reason: Reason::new(text, span),
        });
        overall = worse_verdict(overall, verdict);
    }

    RouteReport {
        name: name.to_string(),
        steps: steps.to_vec(),
        step_reports,
        verdict: overall,
        span,
    }
}

/// Combine two verdicts into the WORSE (more-failing) of the two for an overall
/// routing verdict: a hard `NotManufacturable` dominates an `Indeterminate`, which
/// dominates `Manufacturable`. Deterministic and order-independent.
fn worse_verdict(a: Verdict, b: Verdict) -> Verdict {
    fn rank(v: Verdict) -> u8 {
        match v {
            Verdict::Manufacturable => 0,
            Verdict::Indeterminate => 1,
            Verdict::NotManufacturable => 2,
        }
    }
    if rank(a) >= rank(b) {
        a
    } else {
        b
    }
}

// ---------------------------------------------------------------------------
// M10.d — tool-reach (the sketch-level min-concave-radius pre-check)
// ---------------------------------------------------------------------------

/// The result of the tool-reach pre-check.
enum Reach {
    /// No concave arc tighter than the tool radius (nothing to report).
    Ok,
    /// A concave authored fillet is tighter than the tool radius: cnc_mill FAIL.
    FailConcave { radius: f64 },
    /// The reach cannot be cheaply decided statically (a spline profile, a true 3D
    /// undercut / enclosed void): Indeterminate — never a fabricated pass.
    Indeterminate { detail: String },
}

/// The CONSERVATIVE SKETCH-LEVEL tool-reach pre-check. For a PRISMATIC Extrude, walk
/// the profile's authored `PathSeg::Arc`s and find the smallest CONCAVE arc radius
/// (an arc bulging INTO the material on the CCW-canonical loop). If it is `<`
/// `tool_radius` => FAIL. A spline profile => Indeterminate (min curvature not
/// cheaply provable). An Axisymmetric part milled has no sketch profile to walk and
/// is a true-3D-reach question => Indeterminate. This catches AUTHORED-ARC fillets
/// only — boolean-interaction concavities are out of scope (Indeterminate).
fn tool_reach(design: &Design, shape: ShapeId, class: GeometryClass, tool_radius: f64) -> Reach {
    // An axisymmetric part milled is a true-3D / OD-turning question, not a sketch
    // profile we can walk: Indeterminate (requires kernel analysis).
    if matches!(class, GeometryClass::Axisymmetric { .. }) {
        return Reach::Indeterminate {
            detail: "a round (axisymmetric) part has no authored 2D profile to pre-check; \
                     its true 3D tool reach requires kernel analysis"
                .to_string(),
        };
    }

    // Find the prism's profile. Only a Prismatic Extrude carries one we can walk; a
    // union of prisms has no single profile => its boolean-interaction concavities
    // are out of scope (Indeterminate).
    let Some(s) = design.shapes.get(shape.0) else {
        return Reach::Indeterminate {
            detail: "the part's geometry could not be resolved".to_string(),
        };
    };
    let profile = match &s.kind {
        ShapeKind::Extrude { profile, .. } => profile,
        // A union (or any other prismatic-classified body that is not a single
        // extrude) has no single authored profile: its concavities can form by
        // boolean interaction, which this sketch pre-check cannot see => Indeterminate.
        _ => {
            return Reach::Indeterminate {
                detail: "this prism has no single authored 2D profile (its concavities may form \
                         by boolean interaction of features) — requires kernel analysis"
                    .to_string(),
            };
        }
    };

    match profile {
        // A circle never reaches here (a circle extrude classifies Axisymmetric).
        Sketch::Circle { .. } => Reach::Ok,
        Sketch::Path { start, segments } => {
            // A spline anywhere in the profile: its minimum curvature is not cheaply
            // provable statically => Indeterminate for reach.
            if segments.iter().any(|seg| matches!(seg, PathSeg::Spline { .. })) {
                return Reach::Indeterminate {
                    detail: "the profile has a spline segment whose minimum curvature is not \
                             cheaply provable statically"
                        .to_string(),
                };
            }
            match smallest_concave_radius(*start, segments) {
                Some(radius) if radius < tool_radius - TOL => Reach::FailConcave { radius },
                _ => Reach::Ok,
            }
        }
    }
}

/// The smallest CONCAVE arc radius in a CCW-canonical path loop, or `None` if the
/// loop has no concave arc. CONCAVE = the arc bulges INTO the material — for a
/// CCW-canonical outer loop (positive signed area, which `assemble` enforces), an arc
/// that turns CLOCKWISE (a negative/CW sweep) is a concave fillet (a notch into the
/// solid); a CCW-turning arc is a convex rounding of an outside corner (the tool
/// reaches it fine). Determined by the arc's signed sweep through its `mid`,
/// mirroring [`crate::sketch`]'s own `arc_sweep`. Public-in-crate so the test module
/// can pin its sign convention.
fn smallest_concave_radius(start: Point2, segments: &[PathSeg]) -> Option<f64> {
    let mut cur = start;
    let mut best: Option<f64> = None;
    for seg in segments {
        match seg {
            PathSeg::Line(p) => cur = *p,
            PathSeg::Arc { mid, end } => {
                if let Some((center, radius)) = circle_through(cur, *mid, *end) {
                    // Signed sweep through `mid`: negative (CW) on a CCW-canonical
                    // loop is a CONCAVE notch into the material.
                    let a0 = (cur.y - center.y).atan2(cur.x - center.x);
                    let a1 = (mid.y - center.y).atan2(mid.x - center.x);
                    let a2 = (end.y - center.y).atan2(end.x - center.x);
                    let sweep = signed_arc_sweep(a0, a1, a2);
                    if sweep < 0.0 && radius.is_finite() && radius > 0.0 {
                        best = Some(match best {
                            Some(b) if b <= radius => b,
                            _ => radius,
                        });
                    }
                }
                cur = *end;
            }
            PathSeg::Spline { through } => {
                // Splines are handled (Indeterminate) by the caller; advance the
                // cursor defensively in case this is ever reached directly.
                if let Some(p) = through.last() {
                    cur = *p;
                }
            }
        }
    }
    best
}

/// The signed sweep angle from `a0` to `a2` that passes through `a1`, in `(-2π, 2π)`.
/// A mirror of [`crate::sketch`]'s private `arc_sweep`, kept here so the tool-reach
/// concavity sign is read with the SAME convention the tessellator uses (positive =
/// CCW, negative = CW).
fn signed_arc_sweep(a0: f64, a1: f64, a2: f64) -> f64 {
    let norm = |x: f64| {
        let mut v = x % (2.0 * PI);
        if v <= 0.0 {
            v += 2.0 * PI;
        }
        v
    };
    let ccw_total = norm(a2 - a0);
    let ccw_mid = norm(a1 - a0);
    if ccw_mid < ccw_total {
        ccw_total // CCW passes through mid
    } else {
        ccw_total - 2.0 * PI // CW instead
    }
}

// ---------------------------------------------------------------------------
// M10.e — chuckability (dims-based approximations, called out in text)
// ---------------------------------------------------------------------------

/// The turning chuckability outcome.
enum Chuckable {
    /// A grippable cylindrical OD with a long-enough grip length. Carries the OD and
    /// the grip (axial) length, both mm, for the reason text.
    Yes { od: f64, grip: f64 },
    /// A cylindrical OD that is too short to grip safely (`grip < ratio·OD`).
    TooShort { od: f64, grip: f64 },
    /// The OD / axial length could not be read from the part's dimensions.
    Unknown,
}

/// turning-chuckable (APPROX): the part has a cylindrical OD whose grip (axial)
/// length is `>= TURNING_GRIP_RATIO · OD`. The OD + axial length are read from the
/// dims: a cylinder's diameter/height, an extrude-circle's bounds, or a revolve's
/// bbox (OD = 2·max_u, L = the v-range). Descends a bore (the blank's OD/length) and
/// a union (the largest-OD axisymmetric member). Provable from dims; an unreadable
/// part is `Unknown` (=> Indeterminate), never a fabricated pass.
fn turning_chuckable(design: &Design, shape: ShapeId) -> Chuckable {
    match od_and_length(design, shape, &mut vec![false; design.shapes.len()]) {
        Some((od, length)) if od > TOL && length.is_finite() => {
            if length >= TURNING_GRIP_RATIO * od - TOL {
                Chuckable::Yes { od, grip: length }
            } else {
                Chuckable::TooShort { od, grip: length }
            }
        }
        _ => Chuckable::Unknown,
    }
}

/// Read `(OD, axial_length)` (mm) for an axisymmetric body, descending construction
/// history. Returns the largest-OD axisymmetric member for a union. `None` if no
/// clean cylindrical OD / axial length can be read. Visited-guarded against cycles.
fn od_and_length(design: &Design, shape: ShapeId, visited: &mut [bool]) -> Option<(f64, f64)> {
    let s = design.shapes.get(shape.0)?;
    if visited.get(shape.0).copied().unwrap_or(true) {
        return None;
    }
    if let Some(slot) = visited.get_mut(shape.0) {
        *slot = true;
    }
    match &s.kind {
        ShapeKind::Cylinder { diameter, height } => Some((diameter.value, height.value)),
        ShapeKind::Extrude { profile, height, twist } => {
            // Only a circle extrude (a cylinder) has a clean OD; a twisted one is not
            // turnable. The OD is the circle's bounding diameter; the length is the
            // extrude height.
            if twist.value.abs() > TOL {
                return None;
            }
            match profile {
                Sketch::Circle { radius, .. } => Some((2.0 * radius.abs(), height.value)),
                Sketch::Path { .. } => None,
            }
        }
        ShapeKind::Revolve { profile, angle } => {
            if (angle.value - 2.0 * PI).abs() > TOL {
                return None;
            }
            // An invalid or axis-straddling profile is not a provable solid of
            // revolution (it is classified Freeform and the kernel rejects it): no
            // clean turnable OD/length to read (mirrors FIX 1's min_u guard).
            if profile.validate().is_err() || profile.min_u() < -TOL {
                return None;
            }
            // OD = 2·max_u (the largest radius). The GRIP length is NOT the profile's
            // full height — a short fat collar on a thin stem would read a long grip
            // and fabricate a turning PASS. It is the AXIAL (v) extent of the band at
            // (or within TOL of) the max radius: the section a chuck actually grips on
            // the largest OD.
            let pts: Vec<Point2> = profile
                .tessellate()
                .into_iter()
                .filter(|p| p.is_finite())
                .collect();
            let max_u = pts.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
            let od = 2.0 * max_u.max(0.0);
            // The v-extent of the points on the max-OD band.
            let mut band_lo = f64::INFINITY;
            let mut band_hi = f64::NEG_INFINITY;
            for p in &pts {
                if (p.x - max_u).abs() <= TOL {
                    band_lo = band_lo.min(p.y);
                    band_hi = band_hi.max(p.y);
                }
            }
            let length = band_hi - band_lo;
            if od > TOL && length.is_finite() && length >= 0.0 {
                Some((od, length))
            } else {
                None
            }
        }
        ShapeKind::BoreHole { .. } => {
            // A bore keeps the blank's OD + length.
            let blank = *s.inputs.first()?;
            od_and_length(design, blank, visited)
        }
        ShapeKind::Union => {
            // The grippable OD of a coaxial union is its largest-OD member; its grip
            // length is that member's axial length (the section a chuck holds).
            let mut best: Option<(f64, f64)> = None;
            for &input in &s.inputs {
                if let Some((od, len)) = od_and_length(design, input, visited) {
                    best = Some(match best {
                        Some((bo, bl)) if bo >= od => (bo, bl),
                        _ => (od, len),
                    });
                }
            }
            best
        }
        ShapeKind::Gear { .. }
        | ShapeKind::Loft { .. }
        | ShapeKind::Pocket { .. }
        | ShapeKind::Axis
        | ShapeKind::Opaque => None,
    }
}

// ---------------------------------------------------------------------------
// shared helpers
// ---------------------------------------------------------------------------

/// Whether a revolved profile's RADIUS (u) is monotonic in HEIGHT (v) — a
/// best-effort static re-entrant-undercut proxy for casting. We sample the profile's
/// tessellated loop sorted by height and check the radius never reverses direction
/// beyond a tolerance. A monotonic radius cannot trap the mold; a non-monotonic one
/// MIGHT (so the verdict stays Indeterminate either way — this only flavors the
/// reason text). Finite-guarded; never `partial_cmp().unwrap()`.
fn profile_radius_is_monotonic(profile: &Sketch) -> bool {
    let mut pts: Vec<Point2> = profile.tessellate().into_iter().filter(|p| p.is_finite()).collect();
    if pts.len() < 3 {
        return true;
    }
    // Sort by height (v = y), then by radius (u = x), with a finite-validated total
    // order (never a bare partial_cmp().unwrap()).
    pts.sort_by(|a, b| {
        a.y.total_cmp(&b.y).then(a.x.total_cmp(&b.x))
    });
    // Track the radius trend; a reversal beyond tolerance breaks monotonicity.
    let mut direction: i32 = 0; // 0 = unknown, +1 = increasing, -1 = decreasing
    let mut prev = pts[0].x;
    for p in &pts[1..] {
        let d = p.x - prev;
        if d.abs() <= TOL {
            // flat in radius: no change
        } else if d > 0.0 {
            if direction < 0 {
                return false;
            }
            direction = 1;
        } else {
            if direction > 0 {
                return false;
            }
            direction = -1;
        }
        prev = p.x;
    }
    true
}

/// A built-in process's length parameter (mm) by key, or `None`. Reads
/// [`BuiltinProcess::params`] (a `Length` `Quantity`).
fn process_length_param(process: BuiltinProcess, key: &str) -> Option<f64> {
    process.params().get(key).map(|q| q.value)
}

/// The source span of a shape (the builder call that produced it), or the supplied
/// `fallback` (the emit span) when the shape id is out of range.
fn shape_span(design: &Design, shape: ShapeId, fallback: Span) -> Span {
    design.shapes.get(shape.0).map(|s| s.span).unwrap_or(fallback)
}

/// Render a length magnitude (mm) for a report: an integral value prints without a
/// trailing ".0"; a measured radius derived from authored-arc 3-point math is rounded
/// to 4 significant figures for DISPLAY ONLY (an authored 0.5mm fillet reads as
/// `0.5`, not `0.4984…`), so the report is clean. The VERDICT used the full-precision
/// value; this rounding never decides a pass/fail. Deterministic, locale-independent.
fn fmt_len(v: f64) -> String {
    if !v.is_finite() || v.fract() == 0.0 {
        return format_value(v);
    }
    let rounded = round_sig(v, 4);
    format_value(if rounded == 0.0 { 0.0 } else { rounded })
}

/// Round `v` to `sig` significant decimal figures (deterministic). Display-only,
/// mirroring the discharge engine's `round_sig`; never used to decide a verdict.
fn round_sig(v: f64, sig: i32) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let d = (sig - 1) - v.abs().log10().floor() as i32;
    let factor = 10f64.powi(d);
    (v * factor).round() / factor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom_stub::{bore_hole, cylinder, datum_z, extrude, gear, loft, revolve, union};
    use crate::ir::Quantity;
    use crate::sketch::{PathSeg, Point2, Sketch};
    use crate::units::Dimension;

    fn span() -> Span {
        Span::new(0, 0)
    }

    fn deg(d: f64) -> Quantity {
        Quantity::new(d.to_radians(), Dimension::Angle)
    }

    /// A simple CCW rectangle path (a prism profile, no fillets).
    fn rect_profile() -> Sketch {
        Sketch::path(
            Point2::new(0.0, 0.0),
            vec![
                PathSeg::Line(Point2::new(20.0, 0.0)),
                PathSeg::Line(Point2::new(20.0, 10.0)),
                PathSeg::Line(Point2::new(0.0, 10.0)),
            ],
        )
    }

    // ---- M10.b — classification per class --------------------------------

    #[test]
    fn cylinder_is_axisymmetric_full() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let c = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(30.0), ax, span());
        assert_eq!(classify(&d, c), GeometryClass::Axisymmetric { full_revolution: true });
    }

    #[test]
    fn extrude_circle_is_axisymmetric_full() {
        let mut d = Design::default();
        let e = extrude(
            &mut d,
            Sketch::circle(20.0),
            Quantity::mm(12.0),
            Quantity::rad(0.0),
            span(),
        );
        assert_eq!(classify(&d, e), GeometryClass::Axisymmetric { full_revolution: true });
    }

    #[test]
    fn full_revolve_is_axisymmetric_partial_revolve_is_freeform() {
        let mut d = Design::default();
        let profile = Sketch::path(
            Point2::new(5.0, 0.0),
            vec![
                PathSeg::Line(Point2::new(15.0, 0.0)),
                PathSeg::Line(Point2::new(15.0, 10.0)),
                PathSeg::Line(Point2::new(5.0, 10.0)),
            ],
        );
        let full = revolve(&mut d, profile.clone(), deg(360.0), span());
        assert_eq!(classify(&d, full), GeometryClass::Axisymmetric { full_revolution: true });
        let partial = revolve(&mut d, profile, deg(180.0), span());
        assert_eq!(classify(&d, partial), GeometryClass::Freeform);
    }

    #[test]
    fn extrude_rect_is_prismatic_twisted_is_freeform() {
        let mut d = Design::default();
        let prism = extrude(
            &mut d,
            rect_profile(),
            Quantity::mm(8.0),
            Quantity::rad(0.0),
            span(),
        );
        assert_eq!(classify(&d, prism), GeometryClass::Prismatic);
        let twisted = extrude(
            &mut d,
            rect_profile(),
            Quantity::mm(8.0),
            deg(30.0),
            span(),
        );
        assert_eq!(classify(&d, twisted), GeometryClass::Freeform);
    }

    #[test]
    fn loft_is_freeform() {
        let mut d = Design::default();
        let l = loft(
            &mut d,
            vec![
                (Sketch::circle(20.0), Quantity::mm(0.0)),
                (Sketch::circle(10.0), Quantity::mm(15.0)),
            ],
            span(),
        );
        assert_eq!(classify(&d, l), GeometryClass::Freeform);
    }

    #[test]
    fn bore_of_cylinder_stays_axisymmetric() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let blank = cylinder(&mut d, Quantity::mm(40.0), Quantity::mm(6.0), ax, span());
        let body = bore_hole(&mut d, blank, Quantity::mm(8.0), ax, span());
        assert_eq!(classify(&d, body), GeometryClass::Axisymmetric { full_revolution: true });
    }

    #[test]
    fn union_of_coaxial_cylinders_is_axisymmetric() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let a = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(10.0), ax, span());
        let b = cylinder(&mut d, Quantity::mm(10.0), Quantity::mm(20.0), ax, span());
        let u = union(&mut d, &[a, b], span());
        assert_eq!(classify(&d, u), GeometryClass::Axisymmetric { full_revolution: true });
    }

    #[test]
    fn union_cylinder_and_prism_is_prismatic() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(10.0), ax, span());
        let prism = extrude(
            &mut d,
            rect_profile(),
            Quantity::mm(8.0),
            Quantity::rad(0.0),
            span(),
        );
        let u = union(&mut d, &[cyl, prism], span());
        // A cylinder + a prism: every input is prismatic-or-axisymmetric => Prismatic.
        assert_eq!(classify(&d, u), GeometryClass::Prismatic);
    }

    #[test]
    fn union_with_a_freeform_member_is_freeform() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(10.0), ax, span());
        let l = loft(
            &mut d,
            vec![
                (Sketch::circle(20.0), Quantity::mm(0.0)),
                (Sketch::circle(10.0), Quantity::mm(15.0)),
            ],
            span(),
        );
        let u = union(&mut d, &[cyl, l], span());
        assert_eq!(classify(&d, u), GeometryClass::Freeform);
    }

    // ---- FIX 3 — repeated DAG references must classify consistently ------

    #[test]
    fn union_of_a_shape_with_itself_is_not_false_failed() {
        // `union(a, a)` where a = a cylinder: the second occurrence must classify the
        // SAME as the first (Axisymmetric), not Freeform from a shared visited array.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let a = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(30.0), ax, span());
        let u = union(&mut d, &[a, a], span());
        assert_eq!(
            classify(&d, u),
            GeometryClass::Axisymmetric { full_revolution: true },
            "a shape referenced twice must classify the same both times (memoized)"
        );
    }

    #[test]
    fn a_deeper_shared_subtree_union_classifies_consistently() {
        // A shared sub-union referenced twice: union(sub, sub) where sub itself is a
        // coaxial cylinder union. Both references must resolve Axisymmetric.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let a = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(10.0), ax, span());
        let b = cylinder(&mut d, Quantity::mm(10.0), Quantity::mm(20.0), ax, span());
        let sub = union(&mut d, &[a, b], span());
        let top = union(&mut d, &[sub, sub], span());
        assert_eq!(
            classify(&d, top),
            GeometryClass::Axisymmetric { full_revolution: true },
            "a shared subtree referenced twice must classify the same both times"
        );
    }

    // ---- FIX 1 — an invalid / axis-crossing profile is Freeform ----------

    #[test]
    fn extrude_of_a_negative_radius_circle_is_freeform_not_a_turning_pass() {
        // circle(-20mm) has a negative radius (validate() rejects it; the kernel build
        // path rejects it too). It must classify Freeform, NOT a fabricated
        // axisymmetric turning PASS.
        let mut d = Design::default();
        let e = extrude(
            &mut d,
            Sketch::circle(-20.0),
            Quantity::mm(12.0),
            Quantity::rad(0.0),
            span(),
        );
        assert_eq!(
            classify(&d, e),
            GeometryClass::Freeform,
            "a negative-radius circle profile is not provably any clean class"
        );
        // And as a turning deliverable it is NOT a fabricated PASS (E0500/E0502).
        let r = report(&d, &emit_for(e, "turning"));
        assert_ne!(r.verdict, Verdict::Manufacturable);
    }

    #[test]
    fn full_revolve_straddling_the_axis_is_freeform_not_turnable() {
        // A profile starting at u = -10 (straddles the +Z axis) revolved a full 360°:
        // the kernel rejects it (E0433) and it is NOT a provable solid of revolution
        // => Freeform, so a `turning` verdict is NOT Manufacturable (E0500/E0502).
        use crate::sketch::{assemble, SegmentValue};
        let mut d = Design::default();
        let profile = assemble(&[
            SegmentValue::Start(Point2::new(-10.0, 0.0)),
            SegmentValue::Line(Point2::new(10.0, 0.0)),
            SegmentValue::Line(Point2::new(10.0, 10.0)),
            SegmentValue::Line(Point2::new(-10.0, 10.0)),
        ])
        .expect("the axis-straddling profile assembles");
        let rev = revolve(&mut d, profile, deg(360.0), span());
        assert_eq!(
            classify(&d, rev),
            GeometryClass::Freeform,
            "an axis-crossing revolve is not a provable solid of revolution"
        );
        let r = report(&d, &emit_for(rev, "turning"));
        assert_ne!(
            r.verdict,
            Verdict::Manufacturable,
            "an axis-crossing revolve must not fabricate a turning PASS"
        );
        assert!(
            r.reasons[0].text.contains("E0500") || r.reasons[0].text.contains("E0502"),
            "got: {}",
            r.reasons[0].text
        );
    }

    #[test]
    fn spur_gear_is_prismatic_helical_is_freeform() {
        let mut d = Design::default();
        let spur = gear(
            &mut d,
            Quantity::mm(2.0),
            Quantity::count(17.0),
            deg(20.0),
            Quantity::mm(6.0),
            deg(0.0),
            span(),
        );
        assert_eq!(classify(&d, spur), GeometryClass::Prismatic, "a gear blank mills; it is NOT turning-capable");
        let helical = gear(
            &mut d,
            Quantity::mm(2.0),
            Quantity::count(17.0),
            deg(20.0),
            Quantity::mm(6.0),
            deg(15.0),
            span(),
        );
        assert_eq!(classify(&d, helical), GeometryClass::Freeform);
    }

    // ---- M10.c — per-process verdicts ------------------------------------

    /// Build a single-emit driver input for a shape with a process ident.
    fn emit_for(shape: ShapeId, process: &str) -> EmittedPart {
        EmittedPart {
            name: "part".to_string(),
            shape: Some(shape),
            process: Some(process.to_string()),
            plan: None,
            span: span(),
        }
    }

    #[test]
    fn fdm_accepts_every_class() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(30.0), ax, span());
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let l = loft(
            &mut d,
            vec![(Sketch::circle(20.0), Quantity::mm(0.0)), (Sketch::circle(10.0), Quantity::mm(15.0))],
            span(),
        );
        for shape in [cyl, prism, l] {
            let r = report(&d, &emit_for(shape, "fdm"));
            assert_eq!(r.verdict, Verdict::Manufacturable, "fdm prints anything: {:?}", r.reasons);
            let r = report(&d, &emit_for(shape, "sla"));
            assert_eq!(r.verdict, Verdict::Manufacturable, "sla prints anything: {:?}", r.reasons);
        }
    }

    #[test]
    fn turning_rejects_prismatic_with_e0500() {
        let mut d = Design::default();
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let r = report(&d, &emit_for(prism, "turning"));
        assert_eq!(r.verdict, Verdict::NotManufacturable);
        assert!(r.reasons[0].text.contains("E0500"), "got: {}", r.reasons[0].text);
        assert!(r.reasons[0].fix.is_some(), "a NOT verdict must carry a fix");
    }

    #[test]
    fn turning_accepts_a_chuckable_cylinder() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        // OD 20mm over 30mm height: grip length 30 >= 0.5*20 = 10 => chuckable.
        let cyl = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(30.0), ax, span());
        let r = report(&d, &emit_for(cyl, "turning"));
        assert_eq!(r.verdict, Verdict::Manufacturable, "got: {:?}", r.reasons);
        assert!(r.reasons[0].text.contains("OD 20mm"), "names the OD: {}", r.reasons[0].text);
    }

    #[test]
    fn turning_rejects_a_short_od_part_with_e0501() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        // OD 40mm over 6mm: grip length 6 < 0.5*40 = 20 => too short to grip.
        let cyl = cylinder(&mut d, Quantity::mm(40.0), Quantity::mm(6.0), ax, span());
        let r = report(&d, &emit_for(cyl, "turning"));
        assert_eq!(r.verdict, Verdict::NotManufacturable);
        assert!(r.reasons[0].text.contains("E0501"), "got: {}", r.reasons[0].text);
    }

    #[test]
    fn cnc_mill_rejects_freeform_with_e0502() {
        let mut d = Design::default();
        let l = loft(
            &mut d,
            vec![(Sketch::circle(20.0), Quantity::mm(0.0)), (Sketch::circle(10.0), Quantity::mm(15.0))],
            span(),
        );
        let r = report(&d, &emit_for(l, "cnc_mill"));
        assert_eq!(r.verdict, Verdict::NotManufacturable);
        assert!(r.reasons[0].text.contains("E0502"), "got: {}", r.reasons[0].text);
    }

    #[test]
    fn cnc_mill_flags_a_sub_tool_radius_fillet_with_e0503() {
        // An L-shaped bracket whose INNER (re-entrant) corner carries a tight CONCAVE
        // fillet of radius 0.5mm << the cnc_mill tool radius (1.0mm). Built through
        // `assemble` (production canonicalization to CCW), so the concave arc is read
        // exactly as a real profile is. The L's inner corner at (8,8) is rounded by a
        // small arc that turns CW on the CCW loop — a concave notch a 1mm-radius
        // cutter cannot reach.
        use crate::sketch::{assemble, SegmentValue};
        let mut d = Design::default();
        let profile = assemble(&[
            SegmentValue::Start(Point2::new(0.0, 0.0)),
            SegmentValue::Line(Point2::new(20.0, 0.0)),
            SegmentValue::Line(Point2::new(20.0, 8.0)),
            SegmentValue::Line(Point2::new(8.5, 8.0)),
            // The concave inner fillet (radius 0.5): arc from (8.5,8) via the inside
            // point toward the corner to (8,8.5).
            SegmentValue::Arc {
                mid: Point2::new(8.146446609406727, 8.146446609406727),
                end: Point2::new(8.0, 8.5),
            },
            SegmentValue::Line(Point2::new(8.0, 20.0)),
            SegmentValue::Line(Point2::new(0.0, 20.0)),
        ])
        .expect("the L profile assembles");
        let e = extrude(&mut d, profile, Quantity::mm(8.0), Quantity::rad(0.0), span());
        let r = report(&d, &emit_for(e, "cnc_mill"));
        assert_eq!(
            r.verdict,
            Verdict::NotManufacturable,
            "a 0.5mm concave fillet < 1.0mm tool radius must fail: {:?}",
            r.reasons
        );
        assert!(r.reasons[0].text.contains("E0503"), "got: {}", r.reasons[0].text);
        assert!(r.reasons[0].fix.is_some());
    }

    #[test]
    fn cnc_mill_accepts_a_plain_prism() {
        let mut d = Design::default();
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let r = report(&d, &emit_for(prism, "cnc_mill"));
        assert_eq!(r.verdict, Verdict::Manufacturable, "got: {:?}", r.reasons);
    }

    #[test]
    fn casting_on_an_extrude_is_indeterminate_e0505() {
        let mut d = Design::default();
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let r = report(&d, &emit_for(prism, "casting"));
        assert_eq!(r.verdict, Verdict::Indeterminate, "casting draft is unprovable statically");
        assert!(r.reasons[0].text.contains("E0505"), "got: {}", r.reasons[0].text);
        // NEVER a fabricated PASS.
        assert_ne!(r.verdict, Verdict::Manufacturable);
    }

    #[test]
    fn casting_on_a_full_revolve_is_indeterminate_never_pass() {
        let mut d = Design::default();
        let profile = Sketch::path(
            Point2::new(5.0, 0.0),
            vec![
                PathSeg::Line(Point2::new(15.0, 0.0)),
                PathSeg::Line(Point2::new(15.0, 10.0)),
                PathSeg::Line(Point2::new(5.0, 10.0)),
            ],
        );
        let rev = revolve(&mut d, profile, deg(360.0), span());
        let r = report(&d, &emit_for(rev, "casting"));
        assert_eq!(r.verdict, Verdict::Indeterminate);
        assert_ne!(r.verdict, Verdict::Manufacturable, "casting never fabricates a PASS");
    }

    #[test]
    fn cnc_mill_spline_profile_reach_is_indeterminate() {
        // A prism with a spline-walled profile: reach (min curvature) is not cheaply
        // provable => Indeterminate, never a fabricated pass.
        let mut d = Design::default();
        let profile = Sketch::path(
            Point2::new(0.0, 0.0),
            vec![
                PathSeg::Line(Point2::new(20.0, 0.0)),
                PathSeg::Spline { through: vec![Point2::new(22.0, 10.0), Point2::new(20.0, 20.0)] },
                PathSeg::Line(Point2::new(0.0, 20.0)),
            ],
        );
        let e = extrude(&mut d, profile, Quantity::mm(8.0), Quantity::rad(0.0), span());
        let r = report(&d, &emit_for(e, "cnc_mill"));
        assert_eq!(r.verdict, Verdict::Indeterminate, "got: {:?}", r.reasons);
        assert_ne!(r.verdict, Verdict::Manufacturable);
    }

    #[test]
    fn a_purchased_part_with_no_shape_is_indeterminate_not_a_pass() {
        let d = Design::default();
        let e = EmittedPart {
            name: "screw".to_string(),
            shape: None,
            process: Some("purchased".to_string()),
            plan: None,
            span: span(),
        };
        let r = report(&d, &e);
        assert_eq!(r.verdict, Verdict::Indeterminate);
        assert_ne!(r.verdict, Verdict::Manufacturable);
    }

    // ---- determinism ------------------------------------------------------

    #[test]
    fn analyze_reports_in_deliverable_index_order_deterministically() {
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(20.0), Quantity::mm(30.0), ax, span());
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let emits = vec![
            EmittedPart { name: "bushing".to_string(), shape: Some(cyl), process: Some("turning".to_string()), plan: None, span: span() },
            EmittedPart { name: "bracket".to_string(), shape: Some(prism), process: Some("cnc_mill".to_string()), plan: None, span: span() },
        ];
        let r1 = analyze(&d, &emits);
        let r2 = analyze(&d, &emits);
        assert_eq!(r1, r2, "the report must be reproducible");
        // Index order preserved: bushing first, bracket second.
        assert_eq!(r1[0].name, "bushing");
        assert_eq!(r1[1].name, "bracket");
    }

    // ---- M11 — multi-step manufacturing routing --------------------------

    /// A union of a coaxial cylinder + a prismatic boss — the canonical part with a
    /// turnable core AND a millable feature.
    fn cylinder_plus_prism(d: &mut Design) -> ShapeId {
        let ax = datum_z(d, span());
        let cyl = cylinder(d, Quantity::mm(20.0), Quantity::mm(60.0), ax, span());
        let prism = extrude(d, rect_profile(), Quantity::mm(10.0), Quantity::rad(0.0), span());
        union(d, &[cyl, prism], span())
    }

    #[test]
    fn route_turn_then_mill_on_a_cylinder_prism_union_is_manufacturable() {
        let mut d = Design::default();
        let u = cylinder_plus_prism(&mut d);
        let rr = route_report(
            &d,
            "shaft",
            Some(u),
            &["turning".to_string(), "cnc_mill".to_string()],
            span(),
        );
        assert_eq!(rr.verdict, Verdict::Manufacturable, "got: {:?}", rr.step_reports);
        // Two real steps, both OK; no trailing undecomposable pseudo-step.
        assert_eq!(rr.step_reports.len(), 2);
        assert_eq!(rr.step_reports[0].process, "turning");
        assert_eq!(rr.step_reports[0].verdict, Verdict::Manufacturable);
        assert!(
            rr.step_reports[0].made.contains("axisymmetric core"),
            "turning makes the core: {}",
            rr.step_reports[0].made
        );
        assert_eq!(rr.step_reports[1].process, "cnc_mill");
        assert_eq!(rr.step_reports[1].verdict, Verdict::Manufacturable);
        assert!(
            rr.step_reports[1].made.contains("turned OD"),
            "milling clamps on the turned OD: {}",
            rr.step_reports[1].made
        );
    }

    #[test]
    fn route_on_a_freeform_part_is_indeterminate_not_a_pass() {
        // A single freeform body (a loft) is not decomposable into a turnable core +
        // a prismatic feature: INDETERMINATE, never a fabricated pass.
        let mut d = Design::default();
        let l = loft(
            &mut d,
            vec![
                (Sketch::circle(20.0), Quantity::mm(0.0)),
                (Sketch::circle(10.0), Quantity::mm(15.0)),
            ],
            span(),
        );
        let rr = route_report(
            &d,
            "blob",
            Some(l),
            &["turning".to_string(), "cnc_mill".to_string()],
            span(),
        );
        assert_eq!(rr.verdict, Verdict::Indeterminate);
        assert_ne!(rr.verdict, Verdict::Manufacturable, "never rubber-stamp a freeform route");
        // The honest undecomposable message is present.
        let note = rr
            .step_reports
            .iter()
            .find(|s| s.verdict == Verdict::Indeterminate)
            .expect("an undecomposable note");
        assert!(
            note.reason.text.contains("not decomposable"),
            "got: {}",
            note.reason.text
        );
    }

    #[test]
    fn route_mill_then_turn_on_a_prism_fails_first_turning_step_e0521() {
        // A bare prism has NO axisymmetric member: cnc_mill covers it, then turning
        // has nothing to make => E0521 on the turning step.
        let mut d = Design::default();
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let rr = route_report(
            &d,
            "plate",
            Some(prism),
            &["cnc_mill".to_string(), "turning".to_string()],
            span(),
        );
        assert_eq!(rr.verdict, Verdict::NotManufacturable);
        // Step 1 (cnc_mill) covers the prism; step 2 (turning) fails E0521.
        assert_eq!(rr.step_reports[0].verdict, Verdict::Manufacturable);
        assert_eq!(rr.step_reports[1].verdict, Verdict::NotManufacturable);
        assert!(
            rr.step_reports[1].reason.text.contains("E0521"),
            "got: {}",
            rr.step_reports[1].reason.text
        );
    }

    #[test]
    fn route_turn_on_a_pure_prism_fails_turning_step_e0521() {
        // turning as the FIRST step on a part with no axisymmetric member fails E0521
        // directly (the first failing step is reported).
        let mut d = Design::default();
        let prism = extrude(&mut d, rect_profile(), Quantity::mm(8.0), Quantity::rad(0.0), span());
        let rr = route_report(&d, "plate", Some(prism), &["turning".to_string()], span());
        assert_eq!(rr.verdict, Verdict::NotManufacturable);
        assert!(rr.step_reports[0].reason.text.contains("E0521"), "got: {}", rr.step_reports[0].reason.text);
    }

    #[test]
    fn empty_route_is_not_manufacturable_e0520_guarded() {
        // An empty route is rejected at the source (the route(...) builtin emits
        // E0520); route_report defensively returns a non-pass for an empty step list.
        let mut d = Design::default();
        let u = cylinder_plus_prism(&mut d);
        let rr = route_report(&d, "shaft", Some(u), &[], span());
        assert_ne!(rr.verdict, Verdict::Manufacturable);
        assert!(rr.step_reports.is_empty());
    }

    #[test]
    fn route_with_an_invalid_process_step_is_not_manufacturable_e0521() {
        let mut d = Design::default();
        let u = cylinder_plus_prism(&mut d);
        let rr = route_report(
            &d,
            "shaft",
            Some(u),
            &["turning".to_string(), "not_a_process".to_string()],
            span(),
        );
        assert_eq!(rr.verdict, Verdict::NotManufacturable);
        assert!(rr.step_reports[0].reason.text.contains("E0521"), "got: {}", rr.step_reports[0].reason.text);
    }

    #[test]
    fn route_report_is_deterministic() {
        let mut d = Design::default();
        let u = cylinder_plus_prism(&mut d);
        let steps = ["turning".to_string(), "cnc_mill".to_string()];
        let r1 = route_report(&d, "shaft", Some(u), &steps, span());
        let r2 = route_report(&d, "shaft", Some(u), &steps, span());
        assert_eq!(r1, r2, "the routing report must be reproducible");
    }

    // ---- FIX 2 — route_report runs the per-process dims/reach checks ------

    #[test]
    fn route_cnc_mill_on_a_sub_tool_radius_fillet_fails_e0503() {
        // A prismatic bracket whose member CLASS (Prismatic) is covered by cnc_mill,
        // but whose 0.5mm concave fillet < the 1mm tool radius is a hard E0503. The
        // routing must NOT rubber-stamp it Manufacturable by class alone.
        use crate::sketch::{assemble, SegmentValue};
        let mut d = Design::default();
        let profile = assemble(&[
            SegmentValue::Start(Point2::new(0.0, 0.0)),
            SegmentValue::Line(Point2::new(20.0, 0.0)),
            SegmentValue::Line(Point2::new(20.0, 8.0)),
            SegmentValue::Line(Point2::new(8.5, 8.0)),
            SegmentValue::Arc {
                mid: Point2::new(8.146446609406727, 8.146446609406727),
                end: Point2::new(8.0, 8.5),
            },
            SegmentValue::Line(Point2::new(8.0, 20.0)),
            SegmentValue::Line(Point2::new(0.0, 20.0)),
        ])
        .expect("the L profile assembles");
        let e = extrude(&mut d, profile, Quantity::mm(8.0), Quantity::rad(0.0), span());
        let rr = route_report(&d, "bracket", Some(e), &["cnc_mill".to_string()], span());
        assert_eq!(
            rr.verdict,
            Verdict::NotManufacturable,
            "a routed cnc_mill step must enforce tool-reach, not rubber-stamp: {:?}",
            rr.step_reports
        );
        assert!(
            rr.step_reports[0].verdict == Verdict::NotManufacturable
                && rr.step_reports[0].reason.text.contains("E0503"),
            "got: {} / {}",
            rr.step_reports[0].verdict.tag(),
            rr.step_reports[0].reason.text
        );
    }

    #[test]
    fn route_turning_on_a_short_grip_cylinder_fails_e0501() {
        // OD 40mm over 6mm: the member CLASS (Axisymmetric) is covered by turning, but
        // the grip 6 < 0.5*40 = 20 is too short — a hard E0501. The routing must run
        // the same chuckability check the single-process path runs.
        let mut d = Design::default();
        let ax = datum_z(&mut d, span());
        let cyl = cylinder(&mut d, Quantity::mm(40.0), Quantity::mm(6.0), ax, span());
        let rr = route_report(&d, "stub", Some(cyl), &["turning".to_string()], span());
        assert_eq!(
            rr.verdict,
            Verdict::NotManufacturable,
            "a routed turning step must enforce chuckability: {:?}",
            rr.step_reports
        );
        assert!(
            rr.step_reports[0].verdict == Verdict::NotManufacturable
                && rr.step_reports[0].reason.text.contains("E0501"),
            "got: {} / {}",
            rr.step_reports[0].verdict.tag(),
            rr.step_reports[0].reason.text
        );
    }

    // ---- FIX 6 — turning grip length is the max-OD band, not full height -

    #[test]
    fn revolve_with_a_short_fat_collar_on_a_thin_stem_is_not_chuckable_e0501() {
        // A stepped revolve: a thin stem (r5, v 0..40) with a short FAT collar
        // (r20, v 18..22). The max OD is 40mm but its grip band is only 4mm tall —
        // far below 0.5*40 = 20mm. The grip must read the COLLAR's 4mm axial extent,
        // not the profile's full 40mm height (which would fabricate a turning PASS).
        let mut d = Design::default();
        let profile = Sketch::path(
            Point2::new(0.0, 0.0),
            vec![
                PathSeg::Line(Point2::new(5.0, 0.0)),
                PathSeg::Line(Point2::new(5.0, 18.0)),
                PathSeg::Line(Point2::new(20.0, 18.0)),
                PathSeg::Line(Point2::new(20.0, 22.0)),
                PathSeg::Line(Point2::new(5.0, 22.0)),
                PathSeg::Line(Point2::new(5.0, 40.0)),
                PathSeg::Line(Point2::new(0.0, 40.0)),
            ],
        );
        let rev = revolve(&mut d, profile, deg(360.0), span());
        // It is still a full solid of revolution (Axisymmetric)...
        assert_eq!(
            classify(&d, rev),
            GeometryClass::Axisymmetric { full_revolution: true }
        );
        // ...but turning is NOT manufacturable: the max-OD (40mm) grip band is 4mm.
        let r = report(&d, &emit_for(rev, "turning"));
        assert_eq!(
            r.verdict,
            Verdict::NotManufacturable,
            "a short fat collar must not fabricate a turning PASS: {:?}",
            r.reasons
        );
        assert!(r.reasons[0].text.contains("E0501"), "got: {}", r.reasons[0].text);
    }
}
