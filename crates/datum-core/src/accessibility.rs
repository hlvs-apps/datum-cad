//! Milestone 4 — FASTENER / TOOL ACCESSIBILITY against the solved positions.
//!
//! A fastener you cannot reach with a tool is a fastener you cannot fit. After the
//! connector-derived [`crate::assembly::solve`] has placed every sub-part, this
//! module asks, for each BOLTED connector (one carrying a norm screw): can a tool
//! — a hex key, a socket, a driver — reach the fastener HEAD along the fastener
//! AXIS, from OUTSIDE the assembly, WITHOUT hitting another part?
//!
//! ## The model is a deliberate engineering APPROXIMATION
//!
//! Real tool access is a swept-volume motion-planning problem (an articulated tool,
//! a curved approach, a ratchet arc). We approximate it CONSERVATIVELY with a
//! straight-axis TOOL CLEARANCE volume:
//!
//!  - a CYLINDER whose diameter is `>=` the screw HEAD diameter (the tool body must
//!    clear the head it engages) — actually the max of the head diameter and the
//!    hex-key ACROSS-CORNERS span, with a small radial working margin, so the
//!    clearance is never SMALLER than the obstruction the head itself presents;
//!  - swept along the fastener AXIS (here `+Z`, the shared assembly axis the bolted
//!    stack is built on) from the HEAD FACE OUTWARD (away from the joint) by a
//!    WORKING LENGTH: the screw length plus a fixed tool STICK-OUT
//!    ([`TOOL_STICKOUT_MM`]), so the volume covers both the head's own height and
//!    the room a tool/hand needs behind it.
//!
//! That clearance cylinder is then intersected ([`crate::geom::GeometryBackend::common_volume`])
//! against every OTHER part in its SOLVED position (never the fastener itself, never
//! the two parts the joint clamps — the head bears on one and the screw passes
//! through them by design). A POSITIVE common volume means a part sits in the tool's
//! path => the fastener is OBSTRUCTED (we name the blocking part). Zero overlap =>
//! REACHABLE.
//!
//! The approximation is CONSERVATIVE in the safe direction: a too-wide / too-long
//! straight cylinder can only ever report MORE obstruction than a clever real tool
//! would hit, so it never FALSE-PASSES an inaccessible fastener. It can over-report
//! (flag a fastener a tilted tool could in fact reach) — the acceptable direction.
//!
//! ## Modelled assumptions and known blind spots
//!
//!  - AXIS / SWEEP DIRECTION. A LOCATED bolt's tool cylinder stands on its mate frame's
//!    axis, from the face its head bears on. For a bolt without a position it is built on
//!    the GLOBAL `+Z` axis (`X = Y = 0`) and the head face is read as the `+Z` top of the
//!    clamped stack: exact only while the fastener sits on that axis and the clamped members
//!    are placed by a PURE `+Z` TRANSLATION. The precondition is ENFORCED, not merely
//!    assumed: a clamped member with a rotated or non-finite solved placement degrades
//!    that fastener to [`Status::Indeterminate`] (never a silent `+Z`-only pass).
//!  - SEAT SELF-OBSTRUCTION. Both clamped members are wholly excluded from this scan
//!    (the head bears on one and the screw passes through both by design). A feature of
//!    theirs over the screw head (a roof, a flange) is found by the mounting order, which
//!    sweeps a located bolt past its own parts too; for a bolt without a position it is not
//!    modelled.
//!
//! ## The Pass / Fail / Indeterminate lattice (no false pass without a kernel)
//!
//! Like the M2 discharge engine and the assembly-collision check, every verdict is
//! a [`Status`]. The clearance/part overlap is a real kernel measurement, so:
//!
//!  - a measured overlap at/below the [`crate::assembly_collision::PRESS_FIT_ALLOWANCE`]
//!    (boolean fuzz / a tangent touch) is REACHABLE ([`Status::Pass`]);
//!  - a measured overlap comfortably above it is OBSTRUCTED ([`Status::Fail`]);
//!  - a near-boundary measurement, or a BACKEND ERROR (the dependency-free
//!    [`crate::geom::StubBackend`] has no kernel to measure with), is
//!    [`Status::Indeterminate`] — a soft fail, NEVER a silent pass. So `datum-core`
//!    exercises the logic with no OCCT (every fastener Indeterminate), and the
//!    real-kernel REACHABLE/OBSTRUCTED tests live in `datum-occt`.
//!
//! ## The finished machine, and the moment a bolt goes in
//!
//! The scan sees the FINISHED machine. A bolt is put in before that, so its verdict is read by
//! the mounting order ([`AccessibilityReport::judge_in_order`]): the insertion search
//! ([`crate::insertion`]) takes every bolt out with the parts there are then, its tool room
//! ([`ToolRoom`]) and its own two parts included. A part that covers a bolt later is a warning
//! (`W0369`), a bolt that can never go in an obstruction.
//!
//! ## Determinism
//!
//! Fasteners are checked in connector source order; for each, the OTHER parts are
//! scanned in member order; the FIRST blocking part (lowest member index) names the
//! obstruction. Everything is a `Vec`, never a `HashMap`. Finiteness is validated
//! before any coordinate reaches the kernel (a NaN/Inf can FAULT OCCT).
//!
//! ## Bounding-box prefilter (perf)
//!
//! A tool/part boolean per fastener per member is `O(F·N)` kernel booleans. With
//! [`PairFilter::BoundingBox`] (the default) each member's conservative box is measured
//! once and each tool volume's box once per fastener; a member whose box is provably
//! apart from the tool's (the collision prefilter's test and
//! [`crate::assembly_collision::PREFILTER_MARGIN_MM`]) is clear without a boolean — two
//! solids in disjoint boxes share no volume. An unmeasurable box never skips anything.
//! The one difference from [`PairFilter::Exhaustive`] (the reference) is the collision
//! prefilter's: a provably-apart member whose boolean would FAIL TO MEASURE is clear
//! rather than indeterminate.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{box_separation, member_box, PairFilter, PRESS_FIT_ALLOWANCE};
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, Handle, Placements,
};
use crate::ir::{Design, ShapeId, StandardPart};

/// The fixed tool STICK-OUT (mm) added beyond the screw length when sweeping the
/// tool-clearance cylinder outward from the head. It models the room a tool body /
/// a hand needs BEHIND the head (a hex key's long arm, a socket + extension, the
/// driver shaft). A conservative working allowance — larger only ever over-reports
/// obstruction (the safe direction), never under-reports.
pub const TOOL_STICKOUT_MM: f64 = 25.0;

/// The radial working MARGIN (mm) added to the tool-clearance cylinder's RADIUS
/// beyond the bare head/key span. A real tool body is a touch larger than the
/// feature it engages (a socket wall, a driver collar). Small and conservative: it
/// only widens the clearance, so it never under-reports an obstruction.
pub const TOOL_RADIAL_MARGIN_MM: f64 = 1.0;

/// The hex-key ACROSS-CORNERS factor (a regular hexagon's corner-to-corner span is
/// `2/√3` of its flat-to-flat / key size). A hex key's diagonal is the widest part
/// of the tool engaging the socket; we use it as a floor on the tool diameter so a
/// small-headed screw driven by a relatively large key is still modeled with a tool
/// at least as wide as the key's swept corner span. Mirrors
/// [`crate::norms::ACROSS_CORNERS_FACTOR`].
const KEY_ACROSS_CORNERS_FACTOR: f64 = 1.154_700_538_379_251_5;

/// Whether a fastener's head is REACHABLE by a tool, or OBSTRUCTED by a named part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reach {
    /// A tool can reach the fastener head along its axis from outside: no other part
    /// sits in the tool-clearance volume.
    Reachable,
    /// Another part sits in the tool-clearance volume: the named member blocks the
    /// tool. (`member` is the blocking sub-part's member index.)
    Obstructed { blocker: usize },
}

impl Reach {
    /// A short, stable label for reports.
    pub fn label(self) -> &'static str {
        match self {
            Reach::Reachable => "REACHABLE",
            Reach::Obstructed { .. } => "OBSTRUCTED",
        }
    }
}

/// How the part over a bolt's head in the finished machine came to be there
/// ([`AccessibilityReport::judge_in_order`]).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Cover {
    /// It goes in after the bolt.
    Later,
    /// It was in: the bolt's parts were joined on the bench, and went in with it.
    Joined,
    /// It was in: the bolt's parts stood aside, or the parts are put together in another pose.
    Moved,
    /// It is never mounted: geometry the machine stands in.
    Around,
}

/// The accessibility result for ONE fastener (one bolted connector).
#[derive(Clone, Debug, PartialEq)]
pub struct FastenerAccess {
    /// The index into [`Design::connectors`] of the bolted connector this fastener
    /// joins.
    pub connector: usize,
    /// The standard-part index of the screw (into [`Design::standard_parts`]).
    pub fastener: usize,
    /// The two members the bolted joint clamps (the head bears on one; the screw
    /// passes through both). Excluded from the obstruction scan. `(min, max)`.
    pub joined: (usize, usize),
    /// The lattice verdict.
    pub status: Status,
    /// REACHABLE, or OBSTRUCTED by which member. Meaningful when `status` is `Pass`
    /// (Reachable) or `Fail` (Obstructed); for `Indeterminate` it is the best guess
    /// (Reachable — no confident obstruction found), but the status governs.
    pub reach: Reach,
    /// A human-readable detail line.
    pub detail: String,
}

impl FastenerAccess {
    /// The stable HEADLINE tag for this fastener's report line, driven by the
    /// lattice `status` (NOT by [`Reach`], which has no `Indeterminate` variant):
    /// `REACHABLE` for a confident pass, `OBSTRUCTED` for a confident fail, and
    /// `INDETERMINATE` when the verdict could not be confidently decided (no
    /// kernel / a near-boundary measurement). Using the status here keeps the
    /// headline from contradicting the detail (an indeterminate fastener must not
    /// be headlined `REACHABLE`).
    pub fn tag(&self) -> &'static str {
        match self.status {
            Status::Pass => "REACHABLE",
            Status::Fail => "OBSTRUCTED",
            Status::Indeterminate => "INDETERMINATE",
        }
    }
}

/// The full fastener-accessibility report over every fastener, in connector source
/// order (deterministic).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct AccessibilityReport {
    /// Per-fastener results, in connector source order.
    pub fasteners: Vec<FastenerAccess>,
}

impl AccessibilityReport {
    /// Whether any fastener is a confident OBSTRUCTED FAIL. The CLI exits nonzero
    /// iff this holds (an indeterminate fastener is a soft fail, like collision).
    pub fn has_obstruction(&self) -> bool {
        self.fasteners.iter().any(|f| f.status == Status::Fail)
    }

    /// How many fasteners could not be confidently decided (backend error /
    /// near-boundary).
    pub fn indeterminate(&self) -> usize {
        self.fasteners
            .iter()
            .filter(|f| f.status == Status::Indeterminate)
            .count()
    }

    /// How many fasteners are confidently REACHABLE.
    pub fn reachable(&self) -> usize {
        self.fasteners
            .iter()
            .filter(|f| f.status == Status::Pass)
            .count()
    }

    /// How many fasteners are confidently OBSTRUCTED.
    pub fn obstructed(&self) -> usize {
        self.fasteners
            .iter()
            .filter(|f| f.status == Status::Fail)
            .count()
    }

    /// Read the report of the FINISHED machine by the mounting `order`: what counts is whether
    /// a bolt goes in when it is its turn. One the order puts in is reachable, whatever comes
    /// later; one that is why there is no order is obstructed, by its own two parts too. An
    /// order that says nothing of a bolt leaves its verdict as it was. Returns a `W0369` for
    /// the bolts a later part covers: it can be put in, but not loosened with that part on.
    pub fn judge_in_order(
        &mut self,
        design: &Design,
        graph: &AssemblyGraph,
        order: &crate::insertion::InsertionOrder,
    ) -> Vec<crate::diag::Diagnostic> {
        let names = crate::assembly::member_display_names(design, graph);
        let part = |m: usize| crate::assembly::member_in_words(&names, m);
        // (bolt, the part over it, how that part came to be there, where)
        let mut covered: Vec<(String, usize, Cover, Vec<crate::span::Span>)> = Vec::new();
        for f in &mut self.fasteners {
            let screw = design
                .standard_parts
                .get(f.fastener)
                .map_or_else(|| "bolt".to_string(), |p| p.designation.clone());
            if let Some(stuck) = order
                .stuck_hardware
                .iter()
                .find(|s| s.connector == f.connector)
            {
                let known = matches!(f.reach, Reach::Obstructed { .. }) && f.status == Status::Fail;
                if order.has_no_order() && !known {
                    f.status = Status::Fail;
                    if let Some(blocker) = stuck.blocker {
                        f.reach = Reach::Obstructed { blocker };
                    }
                    f.detail = format!("{}: OBSTRUCTED", stuck.why);
                } else if !known {
                    f.status = Status::Indeterminate;
                    f.detail = stuck.why.clone();
                }
                continue;
            }
            // (Put together as another emitted pose, the bolts are steps of that one's order.)
            let elsewhere = order
                .mounting_pose
                .as_ref()
                .is_some_and(|p| p.emitted.is_some());
            // (One into a reference goes in where the machine stands in the end.)
            let (a, b) = f.joined;
            let referenced = [a, b].iter().any(|&m| {
                let part = graph.parts.get(m);
                m != 0 && part.is_some_and(|p| design.is_environment(p.shape))
            });
            if referenced && order.mounting_pose.is_some() {
                continue;
            }
            let step = order.hardware.iter().find(|s| s.connector == f.connector);
            let goes_in = elsewhere || step.is_some();
            if !order.is_ordered() || !goes_in || f.status == Status::Pass {
                continue;
            }
            let later = match (f.status, f.reach) {
                (Status::Fail, Reach::Obstructed { blocker }) => Some(blocker),
                _ => None,
            };
            f.status = Status::Pass;
            f.reach = Reach::Reachable;
            f.detail = match later {
                Some(blocker) => {
                    let span = design
                        .connectors
                        .get(f.connector)
                        .map_or(crate::span::Span::new(0, 0), |c| c.span);
                    // (A bolt of another pose's order went in once its two parts were.)
                    let place = |m| order.order.iter().position(|&x| x == m);
                    let after = step.map_or_else(
                        || 1 + place(f.joined.0).max(place(f.joined.1)).unwrap_or(0),
                        |s| s.after,
                    );
                    let cover = match place(blocker) {
                        None => Cover::Around,
                        Some(at) if at >= after => Cover::Later,
                        Some(_) if step.is_some_and(|s| s.bench) => Cover::Joined,
                        Some(_) => Cover::Moved,
                    };
                    match covered.iter_mut().find(|(s, b, c, _)| {
                        (s.as_str(), *b, *c) == (screw.as_str(), blocker, cover)
                    }) {
                        Some((.., spans)) => spans.push(span),
                        None => covered.push((screw.clone(), blocker, cover, vec![span])),
                    }
                    let then = match cover {
                        Cover::Later => "later",
                        Cover::Joined | Cover::Moved | Cover::Around => "in its final place",
                    };
                    format!(
                        "a tool reaches the `{screw}` fastener head when it goes in; {} covers it \
                         {then}: REACHABLE",
                        part(blocker)
                    )
                }
                None => format!(
                    "a tool reaches the `{screw}` fastener head when it goes in (whether a later \
                     part covers it could not be measured): REACHABLE"
                ),
            };
        }
        covered
            .into_iter()
            .map(|(screw, blocker, cover, spans)| {
                let (bolts, them) = match spans.len() {
                    1 => (format!("bolt `{screw}` is"), "it"),
                    n => (format!("{n} bolts `{screw}` are"), "them"),
                };
                let by = part(blocker);
                let why = match cover {
                    Cover::Later => format!(
                        "the {bolts} covered by {by}, which goes in later: you can put {them} \
                         in, but to loosen {them} you have to take {by} off first"
                    ),
                    Cover::Joined => format!(
                        "the {bolts} covered by {by} in the finished machine: you can put {them} \
                         in while the parts are put together on their own, but to loosen {them} \
                         you have to take those parts out again first"
                    ),
                    Cover::Moved => format!(
                        "the {bolts} covered by {by} in the finished machine: you can put \
                         {them} in before the parts are moved to their final place, but to loosen \
                         {them} you have to move them back first"
                    ),
                    Cover::Around => format!(
                        "the {bolts} covered by {by}, which stands around the machine and is not \
                         mounted: you can put {them} in before the machine is set up there, but \
                         not loosen {them} there"
                    ),
                };
                let warning = crate::diag::Diagnostic::warning(why, spans[0]).with_code("W0369");
                spans.iter().skip(1).fold(warning, |w, &span| {
                    let same = format!("covered by {by} too");
                    w.with_label(crate::diag::Label::new(span, same))
                })
            })
            .collect()
    }
}

/// CHECK FASTENER / TOOL ACCESSIBILITY in the SOLVED positions.
///
/// For each BOLTED connector carrying a norm screw, builds a conservative
/// tool-clearance cylinder swept along the fastener axis (`+Z`) outward from the
/// head, then measures its [`GeometryBackend::common_volume`] against every OTHER
/// sub-part (excluding the two the joint clamps) in its solved position. A positive
/// overlap => OBSTRUCTED (naming the lowest-indexed blocking member); zero => REACHABLE.
///
/// Lowers the design ONCE with [`crate::geom::lower_with_placements`] (the SOLVED transforms),
/// reusing the same placed handles the assembly-collision check measures. Generic
/// over any [`GeometryBackend`]; with the dependency-free [`crate::geom::StubBackend`]
/// every overlap measurement is a backend error => every fastener `Indeterminate`
/// (never a silent pass). Deterministic.
///
/// Members whose boxes are provably apart from a tool volume skip the boolean
/// ([`PairFilter::BoundingBox`]; see the module docs).
pub fn check_accessibility(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
) -> AccessibilityReport {
    check_accessibility_with(design, graph, solved, backend, PairFilter::BoundingBox)
}

/// [`check_accessibility`] with an explicit [`PairFilter`]: `BoundingBox` (the default
/// prefilter) or `Exhaustive` (a boolean for every tool/member pair — the reference).
pub fn check_accessibility_with(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    filter: PairFilter,
) -> AccessibilityReport {
    // The bolted fasteners to check, in connector source order: (edge member a,
    // member b, connector index, fastener index). A connector that is not bolted, or
    // whose edge endpoints are out of range, contributes no fastener.
    let fasteners = bolted_fasteners(design, graph);
    if fasteners.is_empty() {
        return AccessibilityReport::default();
    }

    // Build the assembly once, capturing each member's placed handle (same lowering
    // the collision check uses, so geometry and positions agree by construction).
    let (placements, untraced) = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => (l.placements, l.untraced),
        Err(diags) => {
            // The geometry could not be built: every fastener is indeterminate
            // (never a silent pass), attributing the lowering failure.
            let detail = diags
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".to_string());
            return AccessibilityReport {
                fasteners: fasteners
                    .iter()
                    .map(|f| FastenerAccess {
                        connector: f.connector,
                        fastener: f.fastener,
                        joined: (f.a.min(f.b), f.a.max(f.b)),
                        status: Status::Indeterminate,
                        reach: Reach::Reachable,
                        detail: detail.clone(),
                    })
                    .collect(),
            };
        }
    };

    // Each member's conservative box, measured ONCE (`None` — unmeasurable, or the
    // exhaustive reference — never skips a boolean).
    let boxes: Vec<Option<BBox>> = match filter {
        PairFilter::Exhaustive => vec![None; graph.parts.len()],
        PairFilter::BoundingBox => graph
            .parts
            .iter()
            .map(|p| member_handle(&placements, p.shape).and_then(|h| member_box(backend, h)))
            .collect(),
    };
    let mut out = Vec::with_capacity(fasteners.len());
    for f in &fasteners {
        out.push(check_one_fastener(
            design,
            graph,
            solved,
            &placements,
            &boxes,
            f,
            backend,
        ));
    }
    // A screwed part the view could not turn (W0771) was scanned at its modeled angle only:
    // a tool clear of it there is not clear of it at every angle.
    for f in out.iter_mut().filter(|f| f.status == Status::Pass) {
        let scanned: Vec<usize> = untraced
            .iter()
            .map(|u| u.member)
            .filter(|&m| m != f.joined.0 && m != f.joined.1)
            .collect();
        if let Some(note) = crate::mechanism::untraced_note(&untraced, &scanned) {
            f.status = Status::Indeterminate;
            f.detail = format!(
                "{}; but {note}: not proven clear at every angle, left indeterminate",
                f.detail
            );
        }
    }
    AccessibilityReport { fasteners: out }
}

/// One bolted fastener to check, resolved from a graph edge.
struct BoltedFastener {
    /// First clamped member (the edge's `a`).
    a: usize,
    /// Second clamped member (the edge's `b`).
    b: usize,
    /// The connector index (into [`Design::connectors`]).
    connector: usize,
    /// The standard-part index of the screw.
    fastener: usize,
}

/// Collect the bolted fasteners to check, in connector source order. Each is a
/// graph EDGE whose connector is [`crate::ir::ConnectorKind::Bolted`] with a fastener that
/// resolves to a real standard part. Deterministic (edge list order, which is
/// connector source order).
///
/// NOTE: a bolted connector whose two interfaces resolve to the SAME member (a
/// self-loop, e.g. `bolt(a.inner, a.left, s)`) is not an edge — it lands in
/// [`AssemblyGraph::dangling`] during graph construction — so it is never accessibility
/// checked. A self-bolting screw is nonsensical (it clamps a part to itself), so this
/// is benign; it is recorded here so the coverage gap is explicit.
fn bolted_fasteners(design: &Design, graph: &AssemblyGraph) -> Vec<BoltedFastener> {
    let n = graph.parts.len();
    let mut out = Vec::new();
    for e in &graph.edges {
        if e.a >= n || e.b >= n {
            continue;
        }
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        if let Some(fastener) = conn.fastener() {
            // Only check a fastener that resolves to a real standard part.
            if design.standard_parts.get(fastener).is_some() {
                out.push(BoltedFastener {
                    a: e.a,
                    b: e.b,
                    connector: e.connector,
                    fastener,
                });
            }
        }
    }
    out
}

/// Check ONE bolted fastener: build its tool-clearance cylinder and scan every other
/// part for an obstruction. The fastener axis is the shared assembly axis (`+Z`); the
/// tool approaches from OUTSIDE, sweeping outward (+Z) from the head face.
fn check_one_fastener(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    boxes: &[Option<BBox>],
    f: &BoltedFastener,
    backend: &mut impl GeometryBackend,
) -> FastenerAccess {
    let joined = (f.a.min(f.b), f.a.max(f.b));
    let Some(part) = design.standard_parts.get(f.fastener) else {
        return indeterminate_fastener(
            f,
            joined,
            "the bolted connector's fastener is not a resolvable standard part",
        );
    };
    let solids = [f.a, f.b].map(|m| {
        let part = graph.parts.get(m);
        part.and_then(|p| member_handle(placements, p.shape))
    });
    let tool = tool_room(
        design,
        graph,
        solved,
        f.connector,
        (f.a, f.b),
        solids,
        backend,
    )
    .and_then(|room| room.build(backend, room.diameter));
    match tool {
        Ok(tool) => scan_tool_volume(graph, placements, boxes, f, joined, part, tool, backend),
        Err(why) => indeterminate_fastener(f, joined, &why),
    }
}

/// The room a tool needs over a bolt's head: a cylinder on the bolt's axis, from the plane
/// the head bears on OUTWARD.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ToolRoom {
    /// The centre of the bearing plane, and the unit direction the tool comes from.
    pub origin: [f64; 3],
    pub axis: [f64; 3],
    pub length: f64,
    /// The conservative diameter against other parts ([`tool_clearance_dims`]).
    pub diameter: f64,
}

impl ToolRoom {
    /// The cylinder of `diameter` over the room's length.
    pub(crate) fn build(
        &self,
        backend: &mut impl GeometryBackend,
        diameter: f64,
    ) -> Result<Handle, String> {
        build_tool_volume(backend, diameter, self.length, self.origin, self.axis)
    }
}

/// The [`ToolRoom`] of the bolt of connector `connector` between members `a` and `b`
/// (`solids`: their placed solids). `Err`: why it is not known (an indeterminate verdict).
///
/// A LOCATED bolt carries its own axis: the tool comes in along the mate frame's `+Z` (the
/// screw head bears on the second operand, which lies on the `+Z` side of the mating plane).
/// Its room starts under the head, or at the mating plane when the bearing face cannot be
/// measured, and ends the screw's length, the washer and the stick-out beyond the mating
/// plane. Any other bolt sits on the `+Z` stack axis with its head on top of the stack, or in its
/// seat there ([`crate::stacked_bolt::head_over`]).
pub(crate) fn tool_room(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    connector: usize,
    (a, b): (usize, usize),
    solids: [Option<Handle>; 2],
    backend: &mut impl GeometryBackend,
) -> Result<ToolRoom, String> {
    let conn = design
        .connectors
        .get(connector)
        .ok_or("the bolt's connector is missing")?;
    let part = conn
        .fastener()
        .and_then(|i| design.standard_parts.get(i))
        .ok_or("the bolted connector's fastener is not a resolvable standard part")?;
    // The tool-clearance cylinder geometry (diameter + working length), all read
    // from the M3 norm screw data. A missing/degenerate dimension leaves the
    // fastener indeterminate rather than building a bad solid.
    let dims = || {
        tool_clearance_dims(part)
            .ok_or("the fastener carries no usable head/length dimensions; cannot model a tool")
    };
    // A washer raises the head along its seat axis.
    let washer = conn.washer_thickness(design);
    if crate::assembly::connector_is_located(design, conn) {
        let w = crate::assembly::world_interface_frame(design, graph, solved, conn.a, a)
            .ok_or("the located bolt's mate frame could not be derived; left indeterminate")?;
        let (diameter, length) = dims()?;
        let under_head = solids[1]
            .and_then(|h| {
                crate::bearing::bearing_face(design, conn, &w, (solids[0], h), backend).ok()
            })
            .map_or(0.0, |z| z + washer);
        let axis = w.z_axis();
        return Ok(ToolRoom {
            origin: std::array::from_fn(|k| w.trans[k] + axis[k] * under_head),
            axis,
            length: (length + washer - under_head).max(TOOL_STICKOUT_MM),
            diameter,
        });
    }

    // SOUNDNESS GUARD: the tool-clearance cylinder is built on the global `+Z` axis
    // and the head face is read as the `+Z` top of the clamped stack. This is only
    // valid when the clamped members are placed by a PURE `+Z` TRANSLATION (which the
    // connector solver always does today). If a future solver ever rotated a clamped
    // member, the `+Z` tool axis would point the wrong way and could FALSE-PASS a
    // genuinely covered head; degrade to `Indeterminate` (a soft fail) instead.
    let turned = [a, b]
        .into_iter()
        .filter_map(|m| solved.placement(m))
        .any(|tf| !(tf.is_finite() && tf.rotation_is_identity()));
    if turned {
        return Err(
            "a clamped member has a non-pure-translation solved placement (a rotation or a \
             non-finite transform); the +Z tool axis is not sound — left indeterminate, not \
             silently passed"
                .into(),
        );
    }
    let (diameter, length) = dims()?;
    // Where the head FACE sits along +Z: the topmost extent of the two clamped
    // members in their solved positions. The screw passes up through the stack and
    // its head bears on the top face, so the tool reaches DOWN onto that face from
    // above; we sweep the clearance cylinder from the head face OUTWARD (+Z).
    let top = head_face_z(design, graph, solved, a, b)
        .ok_or("could not derive the fastener head position from the solved assembly")?;
    let stack = ((graph, solved), conn, ([a, b], solids));
    let seat = crate::stacked_bolt::head_over(design, stack, top, backend);
    Ok(ToolRoom {
        origin: [0.0, 0.0, seat + washer],
        axis: [0.0, 0.0, 1.0],
        length: length + (top - seat).max(0.0),
        diameter,
    })
}

/// Scan every member except the two the joint clamps for an overlap with the tool
/// clearance volume `tool`; the first confident overlap names the blocker. A member
/// whose box (`boxes`, `None` = unknown) is provably apart from the tool's box is clear
/// without a boolean.
#[allow(clippy::too_many_arguments)]
fn scan_tool_volume(
    graph: &AssemblyGraph,
    placements: &Placements,
    boxes: &[Option<BBox>],
    f: &BoltedFastener,
    joined: (usize, usize),
    part: &StandardPart,
    tool: Handle,
    backend: &mut impl GeometryBackend,
) -> FastenerAccess {
    // Scan every OTHER member (not the two the joint clamps) in member order; the
    // FIRST positive overlap (lowest member index) names the blocker. Determinism:
    // a plain ascending member loop, never a HashMap.
    let mut indeterminate_detail: Option<String> = None;
    // The tool's box, only when some member box is known (else nothing can be skipped).
    let tool_box = if boxes.iter().any(Option::is_some) {
        member_box(backend, tool)
    } else {
        None
    };
    for (other, member) in graph.parts.iter().enumerate() {
        if other == joined.0 || other == joined.1 {
            continue;
        }
        let shape = member.shape;
        let Some(other_handle) = member_handle(placements, shape) else {
            // This member did not lower to a measurable handle: we cannot rule it
            // out as a blocker, so record an indeterminate note (never a silent
            // pass) and keep scanning for a CONFIRMED obstruction.
            indeterminate_detail.get_or_insert_with(|| {
                format!(
                    "could not resolve part #{other} to built geometry; \
                     its obstruction is indeterminate"
                )
            });
            continue;
        };
        if let (Some(t), Some(Some(o))) = (tool_box.as_ref(), boxes.get(other)) {
            if box_separation(t, o).is_some() {
                // Provably apart: no shared volume, this member is clear.
                continue;
            }
        }
        match backend.common_volume(tool, other_handle) {
            Ok(v) => match decide_overlap(v) {
                Status::Fail => {
                    return FastenerAccess {
                        connector: f.connector,
                        fastener: f.fastener,
                        joined,
                        status: Status::Fail,
                        reach: Reach::Obstructed { blocker: other },
                        detail: format!(
                            "tool clearance for the fastener at the `{}` joint is blocked by \
                             part #{other} (tool/part common volume {}mm³ > the {}mm³ allowance): \
                             OBSTRUCTED",
                            part.designation,
                            crate::ir::format_value(round6(v)),
                            crate::ir::format_value(PRESS_FIT_ALLOWANCE)
                        ),
                    };
                }
                Status::Indeterminate => {
                    indeterminate_detail.get_or_insert_with(|| {
                        format!(
                            "tool/part overlap with part #{other} is within the determinism band \
                             of the {}mm³ allowance; cannot confidently decide",
                            crate::ir::format_value(PRESS_FIT_ALLOWANCE)
                        )
                    });
                }
                Status::Pass => { /* this part is clear; keep scanning */ }
            },
            Err(e) => {
                // No kernel (the stub) / a kernel error: we cannot prove this part
                // clear, so the fastener cannot be a confident PASS. Record the
                // first such note and keep scanning for a CONFIRMED obstruction.
                indeterminate_detail.get_or_insert_with(|| {
                    format!(
                        "could not measure tool/part overlap with part #{other}: {}; \
                         left indeterminate, not silently passed",
                        e.message
                    )
                });
            }
        }
    }

    // No confirmed obstruction. If any part could not be confidently measured, the
    // fastener is INDETERMINATE (never a silent pass); otherwise it is REACHABLE.
    if let Some(detail) = indeterminate_detail {
        FastenerAccess {
            connector: f.connector,
            fastener: f.fastener,
            joined,
            status: Status::Indeterminate,
            reach: Reach::Reachable,
            detail,
        }
    } else {
        FastenerAccess {
            connector: f.connector,
            fastener: f.fastener,
            joined,
            status: Status::Pass,
            reach: Reach::Reachable,
            detail: format!(
                "a tool can reach the `{}` fastener head along its axis with no part in the \
                 clearance volume: REACHABLE",
                part.designation
            ),
        }
    }
}

/// Build a [`FastenerAccess`] for the INDETERMINATE case (a soft fail, never a
/// silent pass): we could not confidently decide reachability.
fn indeterminate_fastener(
    f: &BoltedFastener,
    joined: (usize, usize),
    detail: &str,
) -> FastenerAccess {
    FastenerAccess {
        connector: f.connector,
        fastener: f.fastener,
        joined,
        status: Status::Indeterminate,
        reach: Reach::Reachable,
        detail: detail.to_string(),
    }
}

/// The tool-clearance cylinder's `(diameter_mm, length_mm)` for a screw, from the M3
/// norm dimensions: the diameter is the CONSERVATIVE max of the head diameter and
/// the hex-key across-corners span (plus a radial margin), so the tool body is never
/// modeled SMALLER than the head it must clear; the length is the screw length plus
/// the fixed tool stick-out. `None` if the part carries no usable head dimension (a
/// non-screw standard part, or one with no head data).
fn tool_clearance_dims(part: &StandardPart) -> Option<(f64, f64)> {
    let head_d = part.dimensions.get("head_diameter").map(|q| q.value);
    let key = part.dimensions.get("key_size").map(|q| q.value);
    // The widest tool span: the head diameter, or the key's across-corners diagonal
    // when no head is recorded. At least one must be present for a screw.
    let base = match (head_d, key) {
        (Some(h), Some(k)) => h.max(k * KEY_ACROSS_CORNERS_FACTOR),
        (Some(h), None) => h,
        (None, Some(k)) => k * KEY_ACROSS_CORNERS_FACTOR,
        (None, None) => return None,
    };
    if !(base.is_finite() && base > 0.0) {
        return None;
    }
    let diameter = base + 2.0 * TOOL_RADIAL_MARGIN_MM;
    // Length: the screw length (so the tool clears the head's own stack height and
    // the room above) plus the fixed stick-out. Fall back to just the stick-out if
    // no length is recorded (still a positive, conservative working length).
    let length = part
        .dimensions
        .get("length")
        .map(|q| q.value)
        .unwrap_or(0.0)
        + TOOL_STICKOUT_MM;
    if !(diameter.is_finite() && diameter > 0.0 && length.is_finite() && length > 0.0) {
        return None;
    }
    Some((diameter, length))
}

/// The `+Z` height of the head FACE the tool bears on: the topmost `+Z` extent of
/// the two clamped members in their SOLVED positions. The bolted stack is built
/// along `+Z` (the second member sits on top of the first by its height), the screw
/// passes up through both, and its head bears on the top face — so the tool reaches
/// down onto the topmost face from above, and the clearance volume sweeps OUTWARD
/// (+Z) from there. `None` if neither member has a solved position.
fn head_face_z(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    a: usize,
    b: usize,
) -> Option<f64> {
    let top_a = member_top_z(design, graph, solved, a);
    let top_b = member_top_z(design, graph, solved, b);
    match (top_a, top_b) {
        (Some(x), Some(y)) => Some(x.max(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

/// The `+Z` coordinate of a member's TOP face in its solved position: its solved
/// translation along `+Z` plus its own axial height (read from the IR). The current
/// surface only produces pure-translation placements, so the solved `+Z` translation
/// is the member's base `Z`. `None` if the member is unsolved.
fn member_top_z(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    member: usize,
) -> Option<f64> {
    let tf: Transform = solved.placement(member)?;
    let base_z = tf.trans[2];
    let height = graph
        .parts
        .get(member)
        .and_then(|p| crate::history::shape_height(design, p.shape))
        .unwrap_or(0.0);
    Some(base_z + height)
}

/// Build a tool-clearance cylinder: `diameter` × `length`, its base at `origin`, its axis
/// along the unit `axis` — the working volume over the head. Built on `+Z`, turned onto
/// `axis`, then moved to the origin. An error string (→ indeterminate) on a non-finite input
/// (a NaN/Inf can FAULT OCCT) or a kernel failure — never a panic.
fn build_tool_volume(
    backend: &mut impl GeometryBackend,
    diameter: f64,
    length: f64,
    origin: [f64; 3],
    axis: [f64; 3],
) -> Result<Handle, String> {
    if ![diameter, length]
        .iter()
        .chain(&origin)
        .chain(&axis)
        .all(|v| v.is_finite())
    {
        return Err(
            "a non-finite tool-clearance dimension; cannot build the clearance volume".into(),
        );
    }
    let cyl = backend
        .cylinder(diameter, length)
        .map_err(|e| format!("could not build the tool-clearance cylinder: {}", e.message))?;
    let (ax, ay, az, angle) = crate::insertion::align_z_to(axis);
    let turned = if angle.abs() > 1e-12 {
        backend.rotate(cyl, ax, ay, az, angle).map_err(|e| {
            format!(
                "could not orient the tool-clearance cylinder: {}",
                e.message
            )
        })?
    } else {
        cyl
    };
    if origin == [0.0; 3] {
        return Ok(turned);
    }
    backend
        .translate(turned, origin[0], origin[1], origin[2])
        .map_err(|e| {
            format!(
                "could not position the tool-clearance cylinder: {}",
                e.message
            )
        })
}

/// The placed handle of a member's geometry, by the [`ShapeId`] it was built from.
/// A thin wrapper over [`placement_of`] (same resolution the collision check uses).
fn member_handle(placements: &Placements, shape: ShapeId) -> Option<Handle> {
    placement_of(placements, shape)
}

/// Decide a [`Status`] for a measured tool/part common volume against the press-fit
/// allowance, with the near-boundary determinism band — the SAME discipline the
/// assembly-collision check uses, so a tangent touch / boolean fuzz is not a false
/// obstruction and a knife-edge value is not confidently called.
///
///  - `<= allowance − eps`          => PASS (the part is clear of the tool);
///  - within `eps` of the allowance => INDETERMINATE (knife-edge);
///  - `> allowance + eps`           => FAIL (the part obstructs the tool).
///
/// A non-finite measurement is always INDETERMINATE.
fn decide_overlap(measured: f64) -> Status {
    if !measured.is_finite() {
        return Status::Indeterminate;
    }
    let eps = NEAR_BOUNDARY_EPSILON;
    if (measured - PRESS_FIT_ALLOWANCE).abs() <= eps {
        return Status::Indeterminate;
    }
    if measured <= PRESS_FIT_ALLOWANCE {
        Status::Pass
    } else {
        Status::Fail
    }
}

/// Round to 6 significant figures for display (never for the verdict). Mirrors the
/// collision check's display rounding.
fn round6(v: f64) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let d = 5 - v.abs().log10().floor() as i32;
    let factor = 10f64.powi(d);
    (v * factor).round() / factor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph, solve};
    use crate::geom::{GeometryBackend, GeometryResult, StubBackend};
    use crate::pipeline::compile;

    fn design_of(src: &str) -> Design {
        let result = compile(src);
        assert!(
            result.accepted(),
            "front end rejected the program: {:?}",
            result.diagnostics
        );
        result.design.expect("a compiled program yields an IR")
    }

    /// Two bolted plates — the canonical accessible fastener case. Two separated
    /// bolts; nothing sits above the head, so a tool reaches it.
    const BOLTED: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { emit bolted(); }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(40.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            provide(body.left,  Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn bolted() -> Solid {
            let a = plate();
            let b = plate();
            let s1 = cap_screw(M8, 40);
            let s2 = cap_screw(M8, 40);
            bolt(a.inner, b.inner, s1);
            bolt(a.left,  b.left,  s2);
            return union(a, b);
        }
    "#;

    /// Two bolted plates PLUS a third (un-bolted) `cover` solid. The cover is NOT
    /// one of the two members the joint clamps, so it IS scanned for obstruction —
    /// the shape used to exercise the blocked / indeterminate paths (a 2-member
    /// bolted assembly excludes both members and so scans nothing).
    const BOLTED_3: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { emit blocked(); }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(40.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            provide(body.left,  Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn cover() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 6.0mm, axis);
        }
        fn blocked() -> Solid {
            let a = plate();
            let b = plate();
            let c = cover();
            let s1 = cap_screw(M8, 40);
            let s2 = cap_screw(M8, 40);
            bolt(a.inner, b.inner, s1);
            bolt(a.left,  b.left,  s2);
            return union(a, b, c);
        }
    "#;

    /// A gear pair: no bolted connectors at all — nothing to check.
    const GEAR_PAIR: &str = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() { emit gear_pair(); }
        fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(module * teeth, 6.0mm, axis);
            provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
            return blank;
        }
        fn gear_pair(module: Length = 2.0mm, pa: Angle = 20deg) -> Solid {
            let g1 = gear(module, 17, pa);
            let g2 = gear(module, 31, pa);
            connect(mesh(g1), mesh(g2));
            return union(g1, g2);
        }
    "#;

    /// A scriptable backend: the real lowering path runs (so placements + handles
    /// are built exactly as in production), but `common_volume` returns a SCRIPTED
    /// value so the accessibility DECISION logic is exercised without OCCT. Mirrors
    /// the collision check's `FakeBackend`.
    struct FakeBackend {
        inner: StubBackend,
        common_volume: f64,
        /// Scripted `measure_bbox`: `None` = unmeasurable (the stub); `Some(true)` =
        /// every handle its own unit box `1000 * id` mm along X (all pairwise apart);
        /// `Some(false)` = every handle the same unit box (all overlapping).
        apart_boxes: Option<bool>,
        /// The booleans actually run.
        booleans: usize,
    }
    impl FakeBackend {
        fn with_common_volume(v: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                common_volume: v,
                apart_boxes: None,
                booleans: 0,
            }
        }
        fn with_boxes(v: f64, apart: bool) -> Self {
            FakeBackend {
                apart_boxes: Some(apart),
                ..FakeBackend::with_common_volume(v)
            }
        }
    }
    impl GeometryBackend for FakeBackend {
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
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            self.booleans += 1;
            Ok(self.common_volume)
        }
        fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
            let x = match self.apart_boxes {
                None => return self.inner.measure_bbox(h),
                Some(true) => 1000.0 * h.0 as f64,
                Some(false) => 0.0,
            };
            Ok(BBox {
                min: [x, 0.0, 0.0],
                max: [x + 1.0, 1.0, 1.0],
            })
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

    /// Run the full accessibility pipeline on `src` with `backend`.
    fn access(src: &str, backend: &mut impl GeometryBackend) -> AccessibilityReport {
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        check_accessibility(&d, &g, &s, backend)
    }

    // ---- tool-clearance modeling ------------------------------------------

    #[test]
    fn tool_clearance_is_at_least_the_head_diameter() {
        // An M8x40 cap screw: head diameter 13mm. The tool cylinder must be at least
        // that wide (it clears the head) — actually wider by the radial margin.
        let screw = crate::standard::cap_screw("M8x40", crate::span::Span::new(0, 0))
            .expect("M8x40 builds");
        let (diameter, length) = tool_clearance_dims(&screw).expect("a screw has tool dims");
        assert!(
            diameter >= 13.0,
            "tool clearance ({diameter}) must clear the 13mm head"
        );
        // And it includes the radial margin on both sides.
        assert!((diameter - (13.0 + 2.0 * TOOL_RADIAL_MARGIN_MM)).abs() < 1e-9);
        // The length is the screw length (40) plus the stick-out.
        assert!((length - (40.0 + TOOL_STICKOUT_MM)).abs() < 1e-9);
    }

    // ---- the lattice: clear vs blocked ------------------------------------

    #[test]
    fn a_clear_fastener_is_reachable() {
        // Nothing sits in the tool path: every tool/part overlap is 0 => the two
        // bolted fasteners are REACHABLE (Pass).
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = access(BOLTED, &mut b);
        assert_eq!(report.fasteners.len(), 2, "two bolted fasteners");
        for fastener in &report.fasteners {
            assert_eq!(
                fastener.status,
                Status::Pass,
                "a clear fastener is reachable: {}",
                fastener.detail
            );
            assert_eq!(fastener.reach, Reach::Reachable);
        }
        assert!(!report.has_obstruction());
        assert_eq!(report.reachable(), 2);
    }

    #[test]
    fn a_blocked_fastener_is_obstructed_and_names_the_blocker() {
        // A part sits in the tool path: a large tool/part overlap => OBSTRUCTED
        // (Fail). The two clamped plates are excluded from the scan, so a 3-member
        // assembly (two plates + a third `cover`) is used: the cover IS scanned and,
        // with a positive scripted overlap, is reported as the obstruction.
        // A large overlap with the (third) cover part => the fastener is OBSTRUCTED.
        let mut b = FakeBackend::with_common_volume(500.0);
        let report = access(BOLTED_3, &mut b);
        assert_eq!(report.fasteners.len(), 2, "two bolted fasteners");
        assert!(report.has_obstruction(), "a part blocks the tool path");
        for fastener in &report.fasteners {
            assert_eq!(fastener.status, Status::Fail, "{}", fastener.detail);
            // The blocker is the third member (#2), never one of the clamped plates.
            match fastener.reach {
                Reach::Obstructed { blocker } => {
                    assert_eq!(blocker, 2, "the cover (member #2) blocks the tool");
                    assert_ne!(blocker, fastener.joined.0);
                    assert_ne!(blocker, fastener.joined.1);
                }
                Reach::Reachable => panic!("expected an obstruction"),
            }
        }
        assert_eq!(report.obstructed(), 2);
    }

    // Value: protects=the warning about a covered bolt says how the covering part came to be there,
    // and so how to get at the bolt again; fails_when=every part that is not in before the bolt
    // counts as one that "goes in later" (a `reference` the machine stands in is told to be taken
    // off), or a group's bolts are said to be moved; why_new=both were; seam=orders written by hand;
    // no_claim=that the search finds them.
    #[test]
    fn the_warning_for_a_covered_bolt_says_what_covers_it_and_when() {
        let d = design_of(BOLTED_3);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let finished = check_accessibility(&d, &g, &s, &mut FakeBackend::with_common_volume(500.0));
        for (members, after, bench, said) in [
            (vec![0, 1, 2], 2, false, "which goes in later"),
            (vec![0, 1], 2, false, "stands around the machine"),
            (vec![0, 2, 1], 3, false, "moved to their final place"),
            (vec![2, 0, 1], 3, true, "put together on their own"),
        ] {
            let hardware = finished
                .fasteners
                .iter()
                .map(|f| crate::insertion::HardwareStep {
                    connector: f.connector,
                    kind: crate::insertion::HardwareKind::Bolt {
                        screw: f.fastener,
                        washer: None,
                    },
                    members: [f.joined.0, f.joined.1],
                    after,
                    bench,
                    displaced: 0,
                    legs: vec![([0.0, 0.0, 1.0], 100.0)],
                    engaged: 0.0,
                    turning: 0.0,
                    path: None,
                })
                .collect();
            let order = crate::insertion::InsertionOrder {
                outcome: crate::insertion::OrderOutcome::Ordered,
                order: members,
                hardware,
                ..Default::default()
            };
            let mut report = finished.clone();
            let warnings = report.judge_in_order(&d, &g, &order);
            assert_eq!(report.reachable(), 2, "{report:#?}");
            assert_eq!(warnings.len(), 1, "{warnings:#?}");
            assert!(warnings[0].message.contains(said), "{warnings:#?}");
        }
        // One an order nobody could settle has not brought in: neither reachable nor obstructed.
        let stuck = &finished.fasteners[0];
        let order = crate::insertion::InsertionOrder {
            outcome: crate::insertion::OrderOutcome::Indeterminate,
            stuck_hardware: vec![crate::insertion::StuckHardware {
                connector: stuck.connector,
                kind: crate::insertion::HardwareKind::Bolt {
                    screw: stuck.fastener,
                    washer: None,
                },
                blocker: None,
                why: "its way could not be measured".into(),
            }],
            ..Default::default()
        };
        let mut open = check_accessibility(&d, &g, &s, &mut FakeBackend::with_common_volume(0.0));
        assert_eq!(open.reachable(), 2, "{open:#?}");
        open.judge_in_order(&d, &g, &order);
        assert_eq!(open.fasteners[0].status, Status::Indeterminate, "{open:#?}");
        assert_eq!(open.fasteners[0].detail, "its way could not be measured");
        assert_eq!((open.reachable(), open.obstructed()), (1, 0));
    }

    #[test]
    fn the_clamped_plates_never_block_their_own_fastener() {
        // Even with a HUGE scripted overlap, the two plates the joint clamps are
        // EXCLUDED from the scan (the head bears on one; the screw passes through
        // both). With no third part, there is nothing left to obstruct => REACHABLE.
        let mut b = FakeBackend::with_common_volume(99999.0);
        let report = access(BOLTED, &mut b);
        for fastener in &report.fasteners {
            assert_eq!(
                fastener.status,
                Status::Pass,
                "the clamped plates must not obstruct their own fastener: {}",
                fastener.detail
            );
        }
        assert!(!report.has_obstruction());
    }

    // ---- determinism / no-fastener / no-false-pass ------------------------

    #[test]
    fn a_design_with_no_fasteners_has_an_empty_report() {
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = access(GEAR_PAIR, &mut b);
        assert!(
            report.fasteners.is_empty(),
            "a gear pair has no bolted fasteners to check"
        );
        assert!(!report.has_obstruction());
    }

    #[test]
    fn stub_backend_makes_a_scanned_fastener_indeterminate_not_a_silent_pass() {
        // No kernel => common_volume errors. With a part to SCAN (the 3-member
        // assembly's cover), the stub cannot prove it clear, so every fastener is
        // Indeterminate, never a silent REACHABLE. datum-core proves the logic with
        // NO OCCT.
        let mut b = StubBackend::new();
        let report = access(BOLTED_3, &mut b);
        assert_eq!(report.fasteners.len(), 2);
        for fastener in &report.fasteners {
            assert_eq!(
                fastener.status,
                Status::Indeterminate,
                "without a kernel a scanned fastener cannot be confidently reachable: {}",
                fastener.detail
            );
        }
        assert!(
            !report.has_obstruction(),
            "indeterminate is a soft, not hard, fail"
        );
        assert_eq!(report.indeterminate(), 2);
    }

    #[test]
    fn a_fastener_with_nothing_else_to_scan_is_reachable_even_without_a_kernel() {
        // The boundary case the conservative model gets RIGHT: a 2-member bolted
        // assembly clamps both its members, so there is NO third part the tool could
        // hit. With nothing to scan, no kernel measurement is needed — the fastener
        // is genuinely REACHABLE even on the dependency-free stub. This is NOT a
        // false pass: emptiness of the scan IS the proof, not an un-measured guess.
        let mut b = StubBackend::new();
        let report = access(BOLTED, &mut b);
        assert_eq!(report.fasteners.len(), 2);
        for fastener in &report.fasteners {
            assert_eq!(
                fastener.status,
                Status::Pass,
                "a fastener with no other part in its path is reachable: {}",
                fastener.detail
            );
        }
        assert!(!report.has_obstruction());
    }

    #[test]
    fn near_allowance_overlap_is_indeterminate() {
        // A 3-member assembly so the third part (the cover) is actually scanned; a
        // tool/part overlap exactly at the allowance is within the determinism band
        // => INDETERMINATE, not a confident obstruction or a confident pass.
        let mut b = FakeBackend::with_common_volume(PRESS_FIT_ALLOWANCE);
        let report = access(BOLTED_3, &mut b);
        assert!(!report.fasteners.is_empty());
        for fastener in &report.fasteners {
            assert_eq!(
                fastener.status,
                Status::Indeterminate,
                "{}",
                fastener.detail
            );
        }
    }

    #[test]
    fn report_is_deterministic() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut b1 = FakeBackend::with_common_volume(0.0);
        let mut b2 = FakeBackend::with_common_volume(0.0);
        let r1 = check_accessibility(&d, &g, &s, &mut b1);
        let r2 = check_accessibility(&d, &g, &s, &mut b2);
        assert_eq!(r1, r2, "accessibility is reproducible");
    }

    #[test]
    fn a_rotated_clamped_member_is_indeterminate_not_a_false_reachable() {
        // The +Z tool axis and the +Z head-face read are only sound for a pure
        // translation. If a (future) solver rotated a clamped member, the +Z tool
        // sweep would point the wrong way and could FALSE-PASS a covered head — so the
        // guard degrades that fastener to Indeterminate (a soft fail). We inject a
        // rotated clamped placement on the 3-member assembly (which otherwise reports
        // REACHABLE with an all-clear backend) and confirm it is no longer a confident
        // pass.
        let d = design_of(BOLTED_3);
        let g = build_graph(&d);
        let mut s = solve(&d, &g);
        // Rotate member 1 (a clamped plate) by 90° about Z.
        if let Some(slot) = s.placements.get_mut(1) {
            *slot = Some(crate::assembly::Transform {
                rot: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
                trans: [0.0, 0.0, 6.0],
            });
        }
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = check_accessibility(&d, &g, &s, &mut b);
        for f in &report.fasteners {
            assert_eq!(
                f.status,
                Status::Indeterminate,
                "a rotated clamped member must not yield a confident reachable: {}",
                f.detail
            );
        }
        assert!(!report.has_obstruction());
    }

    // ---- the bounding-box prefilter ------------------------------------------

    #[test]
    fn a_member_provably_apart_from_the_tool_skips_the_boolean() {
        // Every box apart: the cover cannot reach into the tool volume, so it is clear
        // with NO boolean — even though the scripted kernel would report an overlap
        // (a fake that contradicts its own boxes; the real kernel cannot).
        let d = design_of(BOLTED_3);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut apart = FakeBackend::with_boxes(500.0, true);
        let filtered = check_accessibility(&d, &g, &s, &mut apart);
        assert_eq!(apart.booleans, 0, "every apart member skipped");
        assert_eq!(filtered.reachable(), 2);
        // The exhaustive reference measures every pair (and believes the fake).
        let mut every = FakeBackend::with_boxes(500.0, true);
        let reference = check_accessibility_with(&d, &g, &s, &mut every, PairFilter::Exhaustive);
        assert_eq!((every.booleans, reference.obstructed()), (2, 2));
        // Overlapping boxes always take the exact path: the same verdicts.
        let mut close = FakeBackend::with_boxes(500.0, false);
        let near = check_accessibility(&d, &g, &s, &mut close);
        assert_eq!(close.booleans, 2);
        assert_eq!(near, reference, "boxes that touch never change a verdict");
        // Unmeasurable boxes never skip either.
        let mut blind = FakeBackend::with_common_volume(500.0);
        assert_eq!(check_accessibility(&d, &g, &s, &mut blind), reference);
        assert_eq!(blind.booleans, 2);
    }
}
