//! Milestone 4 — ASSEMBLY COLLISION against the solved positions.
//!
//! In the final SOLVED positions (from [`crate::assembly::solve`]), pairwise-measure
//! the [`crate::geom::GeometryBackend::common_volume`] of every pair of placed
//! sub-parts. A positive common volume beyond an intended press-fit allowance is a
//! [`Status::Fail`] (the parts interpenetrate); a near-boundary value is
//! [`Status::Indeterminate`] (the same determinism discipline as M2 — a knife-edge
//! kernel measurement cannot be confidently called).
//!
//! This REUSES the M2 machinery: it lowers the design with
//! [`crate::geom::lower_with_placements`] (which, in M4, applies the SOLVED
//! transforms), then measures common volume between placed handles. It is generic
//! over any [`GeometryBackend`]; with the dependency-free
//! [`crate::geom::StubBackend`] every measurement is a backend error => every pair
//! is `Indeterminate` (never a silent pass). datum-core therefore tests the logic
//! with no OCCT; the real-kernel collision tests live in `datum-occt`.
//!
//! A `panel_mount(hole, part, nut)`'s NUT is measured too: against every member
//! except the part it is threaded onto (see [`NutCollision`] for the decision).
//!
//! **Bounding-box prefilter (perf P1).** A boolean per pair is O(n²) kernel booleans
//! (~11 000 for a ~150-member chain). Before the exact check, every member's
//! CONSERVATIVE axis-aligned box ([`GeometryBackend::measure_bbox`], which encloses the
//! solid including its shape tolerances) is measured ONCE, and a pair whose boxes are
//! separated by more than [`PREFILTER_MARGIN_MM`] along some axis is decided without a
//! boolean: two solids inside disjoint boxes share no volume, so the common volume is
//! provably `0` and the verdict is a PASS. The filter only ever SKIPS a pair that
//! provably cannot collide — a box that cannot be measured (stub backend, kernel error,
//! non-finite or inverted corners), touching or near-touching boxes, and every coaxially
//! SEATED pair (whose verdict text is the seat's) all take the exact path.
//!
//! Relation to the exhaustive check ([`PairFilter::Exhaustive`], kept as the reference):
//! for every pair whose exact boolean MEASURES, the verdicts are identical (the boolean
//! of a provably-apart pair measures `0` → PASS). They differ only for a provably-apart
//! pair whose boolean would FAIL TO MEASURE (a kernel error): the exhaustive check calls
//! it INDETERMINATE, the prefilter a proven PASS. That is never less safe — disjoint
//! conservative boxes prove the zero overlap the boolean could not report — but it is a
//! difference, so neither the docs nor the tests claim the reports are identical.
//!
//! Determinism: pairs are measured in `(i, j)` member order with `i < j` (a `Vec`,
//! never a `HashMap`), so the report is reproducible. Finiteness is validated at
//! the lowering boundary before any coordinate reaches the kernel (a NaN/Inf
//! coordinate can SIGSEGV OCCT).

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::diag::{Diagnostic, Label};
use crate::discharge::{
    decided, nearer_end, shown_between, verdict_between, Status, NEAR_BOUNDARY_EPSILON,
};
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, ExactPair, GeometryBackend,
    GeometryResult, Handle, Placements,
};
use crate::ir::Design;
use crate::span::Span;
use crate::spring::SpringSiteId;
use crate::spring_pose::{self, ElementPose};

/// The intended press-fit allowance (mm³). A common volume at or below this is
/// treated as an INTENDED interference (a press fit / tangent-face boolean fuzz),
/// not a collision. Chosen above kernel boolean noise but below any meaningful
/// solid overlap. A value above it on the violating side is a collision FAIL; a
/// value within [`NEAR_BOUNDARY_EPSILON`] of it is INDETERMINATE.
pub const PRESS_FIT_ALLOWANCE: f64 = 1.0;

/// The separation margin (mm) of the bounding-box PREFILTER: a pair is decided without a
/// boolean only when its two conservative boxes are MORE than this far apart along some
/// axis.
///
/// It is at least as large as every length tolerance the collision verdict depends on:
/// the verdict itself is volumetric (a FAIL needs more than [`PRESS_FIT_ALLOWANCE`] of
/// shared volume, which disjoint boxes make impossible), the boxes already enclose each
/// solid's B-rep tolerances (`BRepBndLib::Add`), and the margin additionally swallows
/// boolean fuzz and kernel tolerances (OCCT's `Precision::Confusion` is 1e-7 mm; healed
/// or imported shapes carry up to ~1e-2 mm) with a wide factor to spare. It is still
/// far below any real part spacing, so far-apart pairs (the bulk of an n² chain) skip.
pub const PREFILTER_MARGIN_MM: f64 = 0.1;

/// Which member pairs get the exact `common_volume` boolean.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PairFilter {
    /// Skip a pair whose conservative bounding boxes are separated by more than
    /// [`PREFILTER_MARGIN_MM`] (the common volume is provably zero, so the verdict is a
    /// PASS without a boolean), and a pair whose solids a kernel distance above zero proves
    /// apart (the same proof, exact). The default; what `datum assembly` runs.
    #[default]
    BoundingBox,
    /// Boolean EVERY pair (the pre-prefilter behaviour) — the reference the prefilter's
    /// verdicts are tested against.
    Exhaustive,
}

/// One pairwise collision result between two placed sub-parts.
#[derive(Clone, Debug, PartialEq)]
pub struct PairCollision {
    /// The first sub-part member index (`i < j`).
    pub a: usize,
    /// The second sub-part member index.
    pub b: usize,
    /// The measured common volume (mm³), when a measurement was obtained. Where only a range is known,
    /// the end of it nearer to the allowance.
    pub measured: Option<f64>,
    /// The lattice verdict for this pair.
    pub status: Status,
    /// A human-readable detail line.
    pub detail: String,
}

/// A mounted hardware item measured against one assembly member.
#[derive(Clone, Debug, PartialEq)]
pub struct HardwareCollision {
    /// The mounting connector (index into [`Design::connectors`]).
    pub connector: usize,
    /// The member carrying this hardware.
    pub part: usize,
    /// The member measured against the hardware.
    pub member: usize,
    /// The measured common volume (mm³), when a measurement was obtained. Where only a range is known,
    /// the end of it nearer to the allowance.
    pub measured: Option<f64>,
    /// The lattice verdict.
    pub status: Status,
    /// A human-readable detail line.
    pub detail: String,
}

/// Collision result for a panel nut.
pub type NutCollision = HardwareCollision;

/// A washer against installed hardware at a different bolt station.
#[derive(Clone, Debug, PartialEq)]
pub struct BoltHardwareCollision {
    /// Connector carrying the washer.
    pub washer_connector: usize,
    /// Connector and kind of the other installed item.
    pub other_connector: usize,
    pub other_kind: crate::ir::StandardPartKind,
    /// Clamped members whose motion affects the two items.
    pub members: [usize; 2],
    pub measured: Option<f64>,
    pub status: Status,
    pub detail: String,
}

/// The full assembly-collision report over every measured pair, in `(i, j)` order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CollisionReport {
    /// Per-pair results, in deterministic `(i, j)` member order.
    pub pairs: Vec<PairCollision>,
    /// Every panel nut against every member except its own part (connector order,
    /// then member order). Counted in the tallies and the verdict like a pair.
    pub nuts: Vec<NutCollision>,
    /// Bearings, guides and collision checks for independent spring bodies.
    pub springs: SpringCollisionReport,
    /// Each head washer against every assembly member, including its seating face.
    pub washers: Vec<HardwareCollision>,
    /// Each washer against the screw and washer at every other bolt station, once per pair.
    pub bolt_hardware: Vec<BoltHardwareCollision>,
    /// The screwed parts the check view could not turn (`W0771`): measured at their
    /// modeled angle only, so none of their pairs / nuts passes (INDETERMINATE).
    pub untraced: Vec<crate::mechanism::UntracedTurn>,
    /// What imported assemblies left out (`W0448`): no pair here knows it.
    pub left_out: Vec<crate::diag::Diagnostic>,
}

impl CollisionReport {
    /// Every verdict: member pairs, then panel nuts.
    fn statuses(&self) -> impl Iterator<Item = Status> + '_ {
        let spring_status = self.springs.status();
        let unpaired = (spring_status != Status::Pass
            && !self.springs.pairs.iter().any(|p| p.status == spring_status))
        .then_some(spring_status);
        self.pairs
            .iter()
            .map(|p| p.status)
            .chain(self.nuts.iter().chain(&self.washers).map(|n| n.status))
            .chain(self.bolt_hardware.iter().map(|p| p.status))
            .chain(self.springs.pairs.iter().map(|p| p.status))
            .chain(unpaired)
    }

    /// Whether any pair is a confident collision FAIL. The CLI exits nonzero iff
    /// this holds (an indeterminate pair is a soft fail, like M2).
    pub fn has_collision(&self) -> bool {
        self.statuses().any(|s| s == Status::Fail)
    }

    /// How many pairs could not be confidently decided (backend error /
    /// near-boundary).
    pub fn indeterminate(&self) -> usize {
        self.statuses()
            .filter(|s| *s == Status::Indeterminate)
            .count()
    }

    /// How many pairs confidently passed (no meaningful overlap).
    pub fn passed(&self) -> usize {
        self.statuses().filter(|s| *s == Status::Pass).count()
    }

    /// How many pairs confidently failed (collision).
    pub fn failed(&self) -> usize {
        self.statuses().filter(|s| *s == Status::Fail).count()
    }
}

/// Measure pairwise assembly collision in the SOLVED positions.
///
/// Lowers `design` ONCE with [`crate::geom::lower_with_placements`] (which applies the solved
/// transforms in M4), then for every pair of distinct sub-parts measures the common
/// volume of their placed handles and decides PASS / FAIL / INDETERMINATE against
/// the [`PRESS_FIT_ALLOWANCE`] (with the [`NEAR_BOUNDARY_EPSILON`] determinism
/// band). A pair whose geometry could not be built or measured is `Indeterminate`,
/// never a silent pass. Generic over any [`GeometryBackend`].
///
/// Pairs whose bounding boxes are provably apart skip the boolean
/// ([`PairFilter::BoundingBox`]): their verdict equals the exhaustive check's
/// ([`check_collisions_with`]`(…, PairFilter::Exhaustive)`) whenever that boolean would
/// measure, and is a proven PASS where the boolean would have errored (INDETERMINATE
/// there) — see the module docs.
pub fn check_collisions(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> CollisionReport {
    check_collisions_with(design, graph, backend, PairFilter::BoundingBox)
}

/// [`check_collisions`] with an explicit [`PairFilter`]: `BoundingBox` (the default
/// prefilter) or `Exhaustive` (a boolean for every pair — the reference behaviour).
pub fn check_collisions_with(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    filter: PairFilter,
) -> CollisionReport {
    check_collisions_in_view(design, design, graph, backend, filter)
}

/// Check rigid collisions on the supplied analysis view. Springs measure
/// bearing, guides and occupied clearance on the original finished solids.
pub fn check_collisions_in_view(
    design: &Design,
    actual: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    filter: PairFilter,
) -> CollisionReport {
    // Build the assembly once, capturing each member's placed handle.
    let t_lower = std::time::Instant::now();
    let lowered = lower_with_placements_with_warnings(design, backend);
    crate::ride_assembly::note("  collision: the geometry", t_lower);
    let (mut placements, untraced, mut left_out) = match lowered {
        Ok(l) => (l.placements, l.untraced, l.warnings),
        Err(diags) => {
            // The geometry could not be built: report every pair as indeterminate
            // (never a silent pass), attributing the lowering failure.
            let detail = diags
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".to_string());
            let mut pairs = Vec::new();
            let n = graph.parts.len();
            for i in 0..n {
                for j in (i + 1)..n {
                    pairs.push(PairCollision {
                        a: i,
                        b: j,
                        measured: None,
                        status: Status::Indeterminate,
                        detail: detail.clone(),
                    });
                }
            }
            let nuts = unmeasured_nuts(design, graph, &detail);
            let (washers, bolt_hardware) =
                check_washers(design, graph, Err(&detail), &vec![None; n], backend);
            return CollisionReport {
                pairs,
                nuts,
                springs: check_spring_collisions_in_view(
                    design,
                    actual,
                    graph,
                    &Vec::new(),
                    backend,
                ),
                washers,
                bolt_hardware,
                untraced: Vec::new(),
                left_out: Vec::new(),
            };
        }
    };

    left_out.retain(|w| w.code.as_deref() == Some("W0448"));
    let t_step = crate::profile::Stamp::now();
    let relaxed = (!actual.printed_leaves.is_empty()).then(|| placements.clone());
    if relaxed.is_some() {
        let solved = crate::assembly::solve(design, graph);
        // Diagnostics for this split are emitted by the spring-pair check.
        let _ = spring_pose::printed::apply_working_members(
            design,
            graph,
            &solved,
            &mut placements,
            false,
            backend,
        );
    }

    crate::ride_assembly::note("  collision: printed leaves' working members", t_step);
    let n = graph.parts.len();
    let t_step = crate::profile::Stamp::now();
    // Each member's conservative box, measured ONCE (n box queries instead of n²
    // booleans). `None` — unmeasurable, or the exhaustive reference run — means the
    // member's pairs always take the exact path.
    let boxes: Vec<Option<BBox>> = match filter {
        PairFilter::Exhaustive => vec![None; n],
        PairFilter::BoundingBox => graph
            .parts
            .iter()
            .map(|p| placement_of(&placements, p.shape).and_then(|h| member_box(backend, h)))
            .collect(),
    };
    let coax = CoaxialPairs::new(design, graph);
    // Printed screws: a screw and its hole part may overlap only inside the thread zone, by
    // the screw's thread.
    let zones = screw_zones(design, graph, backend);
    crate::ride_assembly::note("  collision: boxes + screw zones", t_step);
    // The pairs the boxes leave to the exact path are judged on the collision MESHES first,
    // all at once and in parallel (pure queries): an apart pair, or a contact whose common
    // volume the meshes bound within the allowance, needs no kernel boolean
    // ([`plan_pair`]). The meshes come from the backend, in pair order.
    let judged = judge_on_meshes(
        graph,
        &placements,
        &boxes,
        &zones,
        &coax,
        filter == PairFilter::BoundingBox,
        backend,
    );
    // Every row in pair order: decided here, or left to the kernel — whose measurements are
    // then made all at once (`exact_pairs`: pure queries, which the backend may run in
    // parallel) and finished into their rows in the same order.
    let t_step = crate::profile::Stamp::now();
    let mut rows: Vec<PairRow> = Vec::new();
    let mut exact: Vec<(Handle, Handle, bool)> = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            if let Some((hole_m, screw_m, ex)) = zones
                .iter()
                .find(|(h, s, _)| (*h == i && *s == j) || (*h == j && *s == i))
            {
                // The screw without its thread region, cut now; its common volume with the
                // hole part joins the kernel's measurements below.
                match plan_screw_pair(
                    graph,
                    &placements,
                    i,
                    j,
                    *hole_m,
                    *screw_m,
                    ex.clone(),
                    backend,
                ) {
                    Err(row) => rows.push(PairRow::Done(row)),
                    Ok(plan) => {
                        exact.push((plan.outside, plan.hole, false));
                        rows.push(PairRow::Screw {
                            i,
                            j,
                            plan,
                            task: exact.len() - 1,
                        });
                    }
                }
                continue;
            }
            // A pair directly mated by a COAXIAL connector (shaft seated INTO a bore)
            // legitimately overlaps — that overlap IS the intended seat, not a
            // collision. We mark such pairs so the decision treats overlap as an
            // intended fit, never a false interference. Only coaxial seats overlap by
            // design: bolted/face-mate joints are placed flush (a +Z stack offset) and
            // a gear mesh's parts should be TANGENT, so a gear pair that overlaps
            // (colliding_gears) is still a real collision.
            let seated = coax.contains(i, j);
            // The prefilter: provably apart => PASS without a boolean. A seated pair
            // always takes the exact path (its verdict is the seat's, not the gap's).
            if !seated {
                if let Some(gap) = box_gap(&boxes[i], &boxes[j]) {
                    rows.push(PairRow::Done(PairCollision {
                        a: i,
                        b: j,
                        measured: Some(0.0),
                        status: Status::Pass,
                        detail: apart_detail(gap),
                    }));
                    continue;
                }
            }
            let prove_apart = filter == PairFilter::BoundingBox;
            match plan_pair(
                graph,
                &placements,
                i,
                j,
                seated,
                prove_apart,
                judged.get(&(i, j)).copied(),
                backend,
            ) {
                PairPlan::Done(row) => rows.push(PairRow::Done(row)),
                PairPlan::Exact {
                    hi,
                    hj,
                    apart_first,
                } => {
                    rows.push(PairRow::Exact {
                        i,
                        j,
                        seated,
                        task: exact.len(),
                    });
                    exact.push((hi, hj, apart_first));
                }
            }
        }
    }
    crate::ride_assembly::note(
        "  collision: the pair plans (screw pairs, unjudged meshes)",
        t_step,
    );
    let t_exact = crate::profile::Stamp::now();
    let measured = backend.exact_pairs(&exact, APART_EPS);
    crate::ride_assembly::note(
        &format!("  collision: {} pairs measured by the kernel", exact.len()),
        t_exact,
    );
    let mut pairs = Vec::with_capacity(rows.len());
    for row in rows {
        pairs.push(match row {
            PairRow::Done(p) => p,
            PairRow::Screw { i, j, plan, task } => {
                // `exact_pairs` answers every task in order; a missing answer is unmeasured.
                let cv = measured
                    .get(task)
                    .and_then(|m| m.common.clone())
                    .unwrap_or_else(|| {
                        Err(crate::geom::GeometryError::new(
                            "the kernel returned no measurement",
                        ))
                    });
                finish_screw_pair(i, j, plan, cv, backend)
            }
            PairRow::Exact { i, j, seated, task } => {
                // `exact_pairs` answers every task in order; a missing answer (a backend
                // breaking that contract) is unmeasured, never a pass.
                finish_pair(i, j, seated, measured.get(task).cloned())
            }
        });
    }
    let t_step = crate::profile::Stamp::now();
    let mut nuts = check_panel_nuts(design, graph, &placements, &boxes, backend);
    let (mut washers, mut bolt_hardware) =
        check_washers(design, graph, Ok(&placements), &boxes, backend);
    crate::ride_assembly::note("  collision: nuts + washers", t_step);
    // A screwed part the view could not turn stands at its modeled angle: clear there is
    // not clear at every angle (a FAIL stands — the part at that angle lies inside its turn
    // envelope, which would collide too).
    for (members, status, detail) in pairs
        .iter_mut()
        .map(|p| ([p.a, p.b], &mut p.status, &mut p.detail))
        .chain(
            nuts.iter_mut()
                .chain(&mut washers)
                .map(|n| ([n.part, n.member], &mut n.status, &mut n.detail)),
        )
        .chain(
            bolt_hardware
                .iter_mut()
                .map(|p| (p.members, &mut p.status, &mut p.detail)),
        )
    {
        if *status != Status::Pass {
            continue;
        }
        if let Some(note) = crate::mechanism::untraced_note(&untraced, &members) {
            *status = Status::Indeterminate;
            *detail = format!(
                "{detail}; but {note}: not proven clear at every angle, left indeterminate"
            );
        }
    }
    let t_step = crate::profile::Stamp::now();
    let springs = check_spring_collisions_in_view(
        design,
        actual,
        graph,
        relaxed.as_ref().unwrap_or(&placements),
        backend,
    );
    crate::ride_assembly::note("  collision: springs", t_step);
    CollisionReport {
        pairs,
        nuts,
        springs,
        washers,
        bolt_hardware,
        untraced,
        left_out,
    }
}

fn check_spring_collisions_in_view(
    design: &Design,
    actual: &Design,
    graph: &AssemblyGraph,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> SpringCollisionReport {
    if !springs_measured_on_finished(design, actual) {
        return check_spring_collisions(actual, graph, placements, backend);
    }
    measure_spring_collisions(actual, graph, backend)
}

/// Whether the collision check of the analysis view `design` measures the springs of
/// `actual` by the very call [`measure_spring_collisions`]`(actual, …)`.
pub fn springs_measured_on_finished(design: &Design, actual: &Design) -> bool {
    !(actual.spring_sites.is_empty() || !design.check_view || std::ptr::eq(design, actual))
}

/// Whether the spring report [`check_collisions_in_view`]`(design, actual, graph, …)` returns
/// is EXACTLY [`measure_spring_collisions`]`(actual, graph, …)` (the CLI's verdict cache then
/// reuses it for the spring checks of an emitted root): the very call
/// ([`springs_measured_on_finished`]), or — `design` an equal copy of `actual` (a design
/// without printed threads has no other check view) with springs and two parts —
/// [`check_spring_collisions`] on the placements of `design`'s own lowering, never modified
/// before (the relaxed leaves are applied to a copy), which are those of `actual`'s.
pub fn springs_as_measured(design: &Design, actual: &Design, graph: &AssemblyGraph) -> bool {
    springs_measured_on_finished(design, actual)
        || (!actual.spring_sites.is_empty()
            && graph.parts.len() >= 2
            && !design.check_view
            && design == actual)
}

/// Measure the build-pose spring pairs on the finished design. Spring-only
/// reports need these same bearing and clearance checks independently of the
/// rigid member-pair collision table.
pub fn measure_spring_collisions(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> SpringCollisionReport {
    if design.spring_sites.is_empty() || graph.parts.len() < 2 {
        return SpringCollisionReport::default();
    }
    let finished = lower_with_placements_with_warnings(design, backend)
        .map_or_else(|_| Vec::new(), |l| l.placements);
    check_spring_collisions(design, graph, &finished, backend)
}

/// Other body in a spring clearance check.
#[derive(Clone, Debug, PartialEq)]
pub enum SpringObstacle {
    Member(usize),
    Hardware(String),
    Spring(SpringSiteId),
}

/// The spring and its obstacle at the given pose.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringPair {
    pub site: SpringSiteId,
    pub obstacle: SpringObstacle,
    /// Exact overlap outside the verified bearing allowance, mm³.
    pub overlap: Option<f64>,
    /// Overlap with a guided coil's allowed active-turn bow, mm³.
    pub bow_overlap: Option<f64>,
    pub status: Status,
}

/// Clearance pairs and localized spring diagnostics, in site/member order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpringCollisionReport {
    pub poses: Vec<SpringPoseRow>,
    pub pairs: Vec<SpringPair>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Pose and local proofs for one physical spring, in application order.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringPoseRow {
    pub general: bool,
    pub site: SpringSiteId,
    pub length: f64,
    pub force: spring_pose::Effort,
    pub bearing: Status,
    pub guide: Option<Status>,
    pub clearance: Status,
    pub strength: Status,
    pub corrected_stress: f64,
    pub stress_limit: f64,
}

impl SpringCollisionReport {
    pub fn status(&self) -> Status {
        self.pairs
            .iter()
            .fold(spring_pose::status(&self.diagnostics), |st, p| {
                crate::joint::worst(st, p.status)
            })
    }
}

pub(crate) struct SpringHardware {
    pub name: String,
    pub connector: usize,
    pub span: Span,
    /// Which member carries this geometry when its pose is a rigid invariant.
    pub owner: Option<usize>,
    /// The two members it fastens: it is there only while both are.
    pub members: [usize; 2],
    /// Where a fastener stands when its parts are where the assembly was solved
    /// ([`crate::assembly_export::fastener_pose`]).
    pub pose: Option<crate::assembly::Transform>,
    pub handle: Result<Handle, String>,
}

/// The same hardware models and placement as the assembled STEP. Resolve each
/// independently so a missing nut cannot conceal a witnessed bolt collision.
pub(crate) fn spring_hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<SpringHardware> {
    let named = crate::assembly_export::hardware(design, graph, vec![]);
    let mut hardware = Vec::new();
    for fastener in named.fasteners {
        let Some(edge) = graph.edges.get(fastener.edge) else {
            continue;
        };
        let Some(connector) = design.connectors.get(edge.connector) else {
            continue;
        };
        let Some(part) = design.standard_parts.get(fastener.part) else {
            continue;
        };
        let solids = [edge.a, edge.b].map(|m| members.get(m).copied().flatten());
        let located = crate::assembly::connector_is_located(design, connector);
        let pose = crate::assembly_export::fastener_pose(
            design, graph, solved, edge, part, solids, backend,
        );
        let handle = pose.clone().and_then(|frame| {
            let h = crate::geom::lower_standard_part(part, backend).map_err(|e| e.message)?;
            crate::mechanism::place(backend, h, &frame).map_err(|e| e.message)
        });
        hardware.push(SpringHardware {
            name: fastener.name,
            connector: edge.connector,
            span: connector.span,
            owner: located.then_some(edge.a),
            members: [edge.a, edge.b],
            pose: pose.ok(),
            handle,
        });
    }
    for nut in named.nuts {
        let Some(connector) = design.connectors.get(nut.site.connector) else {
            continue;
        };
        let handle =
            crate::assembly_export::place_panel_nut(design, graph, solved, &nut.site, backend);
        hardware.push(SpringHardware {
            name: nut.name,
            connector: nut.site.connector,
            span: connector.span,
            owner: Some(nut.site.panel),
            members: [nut.site.panel, nut.site.part],
            pose: None,
            handle,
        });
    }
    hardware
}

fn check_spring_collisions(
    design: &Design,
    graph: &AssemblyGraph,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> SpringCollisionReport {
    if design.spring_sites.is_empty() || graph.parts.len() < 2 {
        return SpringCollisionReport::default();
    }
    let solved = crate::assembly::solve(design, graph);
    let members: Vec<_> = graph
        .parts
        .iter()
        .map(|p| placement_of(placements, p.shape))
        .collect();
    let poses = spring_pose::resolve_finished_poses(design, graph, &solved, &members, backend);
    if poses.elements.is_empty() && poses.general.is_empty() {
        return SpringCollisionReport {
            diagnostics: poses.diagnostics,
            ..Default::default()
        };
    }
    let mark = backend.arena_mark();
    let hardware = spring_hardware(design, graph, &solved, &members, backend);
    let mut out = spring_pairs_at(
        design,
        graph,
        &solved.placements,
        &poses,
        &members,
        &hardware,
        backend,
    );
    if let Err(e) = backend.arena_truncate(mark) {
        if let Some(pose) = poses.elements.first() {
            out.diagnostics
                .push(pose.diagnostic(design, e.message, "W0831"));
        }
    }
    out
}

/// What one [`spring_pairs_at`] evaluation needed of the members (see
/// [`spring_pairs_traced`]): the members whose own placement its proofs read, and the
/// spring-side boxes every other member's box was tested against. When `complete`, a member
/// that is not `referenced` and whose box [`decides`](Self::decides) — in the evaluated
/// configuration and in another — gets the same pair rows (no overlap, pass, no diagnostic)
/// from the box tests alone in both: the evaluation's verdict and diagnostics hold for the
/// other configuration as well, wherever that member is.
#[derive(Clone, Debug, Default)]
pub(crate) struct SpringReach {
    /// Every member's box as the evaluation measured it, in member order.
    pub boxes: Vec<Option<BBox>>,
    /// The spring-side boxes of the member tests, each with the box gap a member's box must
    /// exceed for the test to return at its box prefilter.
    pub guards: Vec<(Option<BBox>, f64)>,
    /// The members whose solids the springs' own proofs use (seats, guides, the owners of
    /// moved hardware) — never decided by boxes.
    pub referenced: Vec<usize>,
    /// `false`: some check read the members in another way (a compression spring's proofs,
    /// a printed leaf's rigid view, a wire spring's pin search): no member is decided by
    /// boxes alone.
    pub complete: bool,
}

impl SpringReach {
    /// Whether a member with this box is decided by the guards alone: every test of it
    /// returns at a box prefilter (overlap 0, pass, no diagnostic).
    pub(crate) fn decides(&self, member: Option<BBox>) -> bool {
        member.is_some()
            && self
                .guards
                .iter()
                .all(|(guard, gap)| box_gap(guard, &member).is_some_and(|g| g > *gap))
    }
}

pub(crate) fn spring_pairs_at(
    design: &Design,
    graph: &AssemblyGraph,
    frames: &[Option<crate::assembly::Transform>],
    poses: &spring_pose::PoseSet,
    members: &[Option<Handle>],
    hardware: &[SpringHardware],
    backend: &mut impl GeometryBackend,
) -> SpringCollisionReport {
    spring_pairs_traced(
        design, graph, frames, poses, members, hardware, backend, None,
    )
}

/// [`spring_pairs_at`], also recording what it needed of the members in `reach`
/// ([`SpringReach`]). The report is the same with or without `reach`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spring_pairs_traced(
    design: &Design,
    graph: &AssemblyGraph,
    frames: &[Option<crate::assembly::Transform>],
    poses: &spring_pose::PoseSet,
    members: &[Option<Handle>],
    hardware: &[SpringHardware],
    backend: &mut impl GeometryBackend,
    mut reach: Option<&mut SpringReach>,
) -> SpringCollisionReport {
    let mut out = SpringCollisionReport {
        diagnostics: poses.diagnostics.clone(),
        ..Default::default()
    };
    if let Some(r) = reach.as_deref_mut() {
        // A printed leaf's rigid view replaces its host member, and a compression spring's
        // proofs read members through its contact patches and bands: not traced.
        r.complete = design.printed_leaves.is_empty() && poses.elements.is_empty();
        r.referenced.extend(hardware.iter().filter_map(|h| h.owner));
    }
    let mut rigid = Vec::new();
    if !design.printed_leaves.is_empty() {
        match spring_pose::printed::leaf_views(design, frames, &poses.general, members, backend) {
            Ok(views) => {
                rigid = members.to_vec();
                for view in views {
                    if let Some(h) = rigid.get_mut(view.member) {
                        *h = Some(view.rigid);
                    }
                }
            }
            Err(d) => {
                out.diagnostics.push(d);
                return out;
            }
        }
    }
    let members = if rigid.is_empty() { members } else { &rigid };
    let names = crate::assembly::member_display_names(design, graph);
    let boxes: Vec<_> = members
        .iter()
        .map(|h| h.and_then(|h| member_box(backend, h)))
        .collect();
    if let Some(r) = reach.as_deref_mut() {
        r.boxes.clone_from(&boxes);
    }
    let measured: Vec<_> = poses
        .elements
        .iter()
        .map(|p| spring_pose::measure_pose(design, p, members, backend))
        .collect();
    let stock_bands: Vec<_> = poses
        .elements
        .iter()
        .zip(&measured)
        .map(|(p, m)| {
            m.body.map(|_| {
                let frame = &p.mount_frames[0];
                let envelope = p.stock_envelope();
                envelope
                    .build(backend, frame)
                    .map(|h| (h, envelope.bounds(frame)))
            })
        })
        .collect();
    let active_bands: Vec<_> = poses
        .elements
        .iter()
        .zip(&measured)
        .map(|(p, m)| {
            let guide = p.guide?;
            let fit = m.guide?;
            let (envelope, frame) = fit.active_envelope(p, guide);
            Some(
                envelope
                    .build(backend, &frame)
                    .map(|h| (h, envelope.bounds(&frame))),
            )
        })
        .collect();
    for (i, (pose, m)) in poses.elements.iter().zip(&measured).enumerate() {
        out.diagnostics.extend(m.diagnostics.iter().cloned());
        let failed = |code| {
            m.diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code))
        };
        out.poses.push(SpringPoseRow {
            general: false,
            site: pose.site,
            length: pose.length(),
            force: pose.effort,
            bearing: if m.bearings.iter().all(Option::is_some) {
                Status::Pass
            } else if failed("E0838") {
                Status::Fail
            } else {
                Status::Indeterminate
            },
            guide: pose.guide.map(|_| {
                if m.guide.is_some() {
                    Status::Pass
                } else if failed("E0837") {
                    Status::Fail
                } else {
                    Status::Indeterminate
                }
            }),
            clearance: if m.body.is_some() && measured.iter().all(|other| other.body.is_some()) {
                Status::Pass
            } else {
                Status::Indeterminate
            },
            strength: if pose.proof.corrected_stress > pose.proof.stress_limit {
                Status::Fail
            } else {
                Status::Pass
            },
            corrected_stress: pose.proof.corrected_stress,
            stress_limit: pose.proof.stress_limit,
        });
        let Some(body) = m.body else { continue };
        let bounds = member_box(backend, body);
        let band = active_bands.get(i).and_then(Option::as_ref);
        let mut probe = |obstacle,
                         name: &str,
                         span,
                         other,
                         other_box,
                         seat: Option<(usize, Handle)>,
                         other_band| {
            let overlap = stock_bands
                .get(i)
                .and_then(Option::as_ref)
                .ok_or_else(|| {
                    crate::geom::GeometryError::new("spring stock envelope is unavailable")
                })
                .and_then(|stock| {
                    let &(tube, tube_box) = stock.as_ref().map_err(Clone::clone)?;
                    let volume =
                        spring_overlap(backend, tube, Some(tube_box), other, other_box, None)?;
                    let Some((end, contact)) = seat.filter(|_| volume > SPRING_OVERLAP_EPS) else {
                        return Ok(volume);
                    };
                    // Inside the terminal slice the annulus overstates the ground
                    // pad. Keep the envelope verdict everywhere beyond that slice.
                    let mut interior = pose.stock_envelope();
                    let thickness = crate::spring::SEAT_LINEAR_TOLERANCE;
                    interior.length -= thickness;
                    let frame =
                        pose.mount_frames[0].compose(&crate::assembly::Transform::translation(
                            0.0,
                            0.0,
                            if end == 0 { thickness } else { 0.0 },
                        ));
                    let inner = interior.build(backend, &frame)?;
                    let interior_overlap = spring_overlap(
                        backend,
                        inner,
                        Some(interior.bounds(&frame)),
                        other,
                        other_box,
                        None,
                    )?;
                    if interior_overlap > SPRING_OVERLAP_EPS {
                        return Ok(interior_overlap);
                    }
                    spring_overlap(backend, body, bounds, other, other_box, Some(contact))
                });
            let bow = if overlap.as_ref().is_ok_and(|v| *v <= SPRING_OVERLAP_EPS) {
                let own_guide = pose
                    .guide
                    .is_some_and(|g| obstacle == SpringObstacle::Member(g.member));
                spring_bow_overlap(backend, band, other, other_box, other_band, (body, bounds))
                    .and_then(|v| {
                        if own_guide
                            && m.guide.is_some_and(|f| f.axis_drift > 1e-9)
                            && v.is_some_and(|v| v > SPRING_OVERLAP_EPS)
                        {
                            Err(crate::geom::GeometryError::new(
                                "could not separate the allowed bow from the tilted guide surface",
                            ))
                        } else {
                            Ok(v)
                        }
                    })
            } else {
                Ok(None)
            };
            record_spring_pair(&mut out, design, pose, obstacle, name, span, (overlap, bow));
        };
        for (j, (member, bound)) in members.iter().zip(&boxes).enumerate() {
            let seat = m
                .bearings
                .iter()
                .enumerate()
                .filter_map(|(end, contact)| Some((end, contact.as_ref()?)))
                .find(|(_, c)| c.patch.member == j)
                .map(|(end, p)| (end, p.allowance));
            let name = names.get(j).map_or("member", String::as_str);
            let span = graph
                .parts
                .get(j)
                .and_then(|p| design.shapes.get(p.shape.0))
                .map(|s| s.span);
            probe(
                SpringObstacle::Member(j),
                name,
                span,
                *member,
                *bound,
                seat,
                None,
            );
        }
        for h in hardware {
            probe(
                SpringObstacle::Hardware(h.name.clone()),
                &h.name,
                Some(h.span),
                h.handle.as_ref().ok().copied(),
                None,
                None,
                None,
            );
        }
        for (j, other) in poses.elements.iter().enumerate().skip(i + 1) {
            let span = design.spring_sites.get(other.site.0).map(|s| s.span);
            if let Some(stock) = stock_bands.get(j).and_then(Option::as_ref) {
                let (handle, bbox) = stock
                    .as_ref()
                    .map_or((None, None), |&(h, b)| (Some(h), Some(b)));
                probe(
                    SpringObstacle::Spring(other.site),
                    &format!("spring #{}", other.site.0),
                    span,
                    handle,
                    bbox,
                    None,
                    active_bands.get(j).and_then(Option::as_ref),
                );
            }
        }
    }
    let mut additional: Vec<_> = measured
        .iter()
        .zip(&poses.elements)
        .zip(&active_bands)
        .filter_map(|((m, p), band)| {
            m.body
                .map(|h| (p.site, h, band.clone(), WireClearance::default()))
        })
        .collect();
    // The general springs' solids first. A printed coil's kernel measurements then run as two
    // concurrent batches over every coil ([`spring_pose::printed::CoilBearings`]): its ground
    // ends, then its radial fit and guide together with its clearance overlaps
    // ([`OverlapPlan`]) — every answer exactly the serial call's, every verdict and
    // diagnostic read below in the same order as before. Any other kind is measured below
    // in its turn, call by call.
    let bodies: Vec<Result<Handle, Diagnostic>> = poses
        .general
        .iter()
        .map(|pose| pose.lower_world(design, backend))
        .collect();
    let items: Vec<_> = poses
        .general
        .iter()
        .zip(&bodies)
        .filter_map(|(pose, body)| Some((pose, *body.as_ref().ok()?)))
        .collect();
    let mut coils = spring_pose::printed::CoilBearings::start(design, &items, members, backend);
    // Each coil's overlaps in the order `measure` asks them below: every member, every
    // fastener, every spring before it (the elements' bodies, then the general ones).
    let mut earlier: Vec<Handle> = additional.iter().map(|a| a.1).collect();
    let mut planned: Vec<Option<(Option<BBox>, Vec<OverlapPlan>)>> = Vec::new();
    for (pose, body) in poses.general.iter().zip(&bodies) {
        let Ok(body) = *body else {
            planned.push(None);
            continue;
        };
        if matches!(pose.body, spring_pose::general::Body::PrintedCoil(_)) {
            let body_box = member_box(backend, body);
            let obstacles = members
                .iter()
                .zip(&boxes)
                .map(|(&other, &other_box)| (other, other_box))
                .chain(
                    hardware
                        .iter()
                        .map(|h| (h.handle.as_ref().ok().copied(), None)),
                )
                .chain(earlier.iter().map(|&other| (Some(other), None)));
            let mut plans = Vec::new();
            for (other, other_box) in obstacles {
                plans.push(OverlapPlan::new(
                    body,
                    body_box,
                    other,
                    other_box,
                    &mut coils.jobs,
                ));
            }
            planned.push(Some((body_box, plans)));
        } else {
            planned.push(None);
        }
        earlier.push(body);
    }
    let answers = crate::geom::measure_jobs(backend, &coils.jobs);
    let mut bearings = coils.finish(design, &answers, backend).into_iter();
    for ((pose, body), planned) in poses.general.iter().zip(bodies).zip(planned) {
        if let Some(r) = reach.as_deref_mut() {
            // The kinds whose proofs (`bearing` here, `finish` before) read only their
            // seats and guide. Any other (a wire spring's pin search scans every member)
            // leaves the trace incomplete.
            match &pose.body {
                spring_pose::general::Body::PrintedCoil(coil) => {
                    r.referenced.push(coil.guide.member);
                }
                spring_pose::general::Body::Strip(..)
                | spring_pose::general::Body::Flexure { .. }
                | spring_pose::general::Body::Ring { .. } => {}
                _ => r.complete = false,
            }
            r.referenced.extend([pose.members.a, pose.members.b]);
            r.referenced.extend(pose.members.guide);
        }
        let diagnostic = |message: String, code| pose.diagnostic(design, message, code);
        let mut row = SpringPoseRow {
            general: true,
            site: pose.site,
            length: pose.length,
            force: pose.effort,
            bearing: Status::Indeterminate,
            guide: None,
            clearance: Status::Indeterminate,
            strength: Status::Pass,
            corrected_stress: pose.stress.map_or(0.0, |s| s.0),
            stress_limit: pose.stress.map_or(0.0, |s| s.1),
        };
        match body {
            Err(d) => out.diagnostics.push(d),
            Ok(body) => {
                let bearing = match bearings.next().flatten() {
                    Some(batched) => batched,
                    None => pose.bearing(design, body, members, backend),
                };
                match bearing {
                    Ok(()) => row.bearing = Status::Pass,
                    Err(d) => {
                        row.bearing = if d.severity == crate::diag::Severity::Error {
                            Status::Fail
                        } else {
                            Status::Indeterminate
                        };
                        out.diagnostics.push(d);
                    }
                }
                let (body_box, mut prefetched) = match planned {
                    Some((body_box, plans)) => (body_box, Some(plans.into_iter())),
                    None => (member_box(backend, body), None),
                };
                let service = (pose.effort == spring_pose::Effort::GeometryOnly).then(|| {
                    pose.clearance_body(body, backend).and_then(|h| {
                        member_box(backend, h)
                            .map(|bounds| (h, bounds))
                            .ok_or_else(|| {
                                crate::geom::GeometryError::new(
                                    "service envelope bounds are unavailable",
                                )
                            })
                    })
                });
                let stock = WireClearance {
                    growth: pose.wire_growth(),
                    stock_body: matches!(pose.body, spring_pose::general::Body::Extension(_))
                        .then(|| pose.extension_stock_body(backend).ok())
                        .flatten(),
                };
                let pin_masks = if stock.stock_body.is_some() && row.bearing == Status::Pass {
                    pose.extension_stock_pin_masks(design, members, backend)
                        .ok()
                } else {
                    None
                };
                let empty_stock = WireClearance::default();
                if let Some(r) = reach.as_deref_mut() {
                    // Every member test below: the body's box prefilter, then (off the
                    // seats) the service band's, then the wire clearance's box gap beyond
                    // the stock growth (a member carries no stock of its own).
                    r.guards.push((body_box, stock.growth));
                    if let Some(Ok((_, bounds))) = &service {
                        r.guards.push((Some(*bounds), 0.0));
                    }
                }
                let mut measure = |obstacle,
                                   name: &str,
                                   span,
                                   other,
                                   other_box,
                                   seat,
                                   other_band: Option<&ActiveBand>,
                                   other_stock: &WireClearance| {
                    let exact = match prefetched.as_mut().and_then(Iterator::next) {
                        Some(plan) => plan.answer(&answers),
                        None => spring_overlap(backend, body, body_box, other, other_box, None),
                    };
                    let status = match &exact {
                        Ok(v) if *v > SPRING_OVERLAP_EPS => {
                            let mut d = diagnostic(
                                format!("working spring overlaps `{name}` by {v:.6} mm³"),
                                "E0839",
                            );
                            if let Some(span) = span {
                                d = d.with_label(Label::new(span, "obstacle"));
                            }
                            out.diagnostics.push(d);
                            Status::Fail
                        }
                        Ok(_) => {
                            // A finished gland has already bounded service
                            // swell against its own floor and lid.
                            let service = if seat { None } else { service.as_ref() };
                            let band = spring_bow_overlap(
                                backend,
                                service,
                                other,
                                other_box,
                                other_band,
                                (body, body_box),
                            );
                            match band {
                                Ok(v) if v.is_none_or(|v| v <= SPRING_OVERLAP_EPS) => {
                                    let member = if let SpringObstacle::Member(i) = obstacle {
                                        Some(i)
                                    } else {
                                        None
                                    };
                                    let end = member.and_then(|i| {
                                        let ends = [pose.members.a, pose.members.b];
                                        ends.into_iter().position(|m| i == m)
                                    });
                                    let mask =
                                        end.and_then(|i| pin_masks.and_then(|m| m.get(i).copied()));
                                    let result = wire_clearance(
                                            backend, pose, (body, body_box), (other, other_box),
                                            member, [stock, *other_stock], mask,
                                        ).and_then(|v| {
                                            if v > SPRING_OVERLAP_EPS {
                                                return Ok(v);
                                            }
                                            // Test both changes at once when a spring's guide or
                                            // seal service envelope faces stock-sized wire.
                                            let own_band = service
                                                .and_then(|band| band.as_ref().ok())
                                                .filter(|_| other_stock.growth > 0.0);
                                            let mate_band = other_band
                                                .and_then(|band| band.as_ref().ok())
                                                .filter(|_| stock.growth > 0.0);
                                            for (a, b, bounds) in own_band
                                                .map(|&(h, bbox)| ((h, Some(bbox)), (other, other_box), [empty_stock, *other_stock]))
                                                .into_iter()
                                                .chain(mate_band.map(|&(h, bbox)| ((body, body_box), (Some(h), Some(bbox)), [stock, empty_stock])))
                                            {
                                                if wire_clearance(backend, pose, a, b, None, bounds, None)? > SPRING_OVERLAP_EPS {
                                                    return Err(crate::geom::GeometryError::new("largest-stock wire enters the other spring's service envelope"));
                                                }
                                            }
                                            Ok(v)
                                        });
                                    match result {
                                        Ok(v) if v <= SPRING_OVERLAP_EPS => Status::Pass,
                                        Ok(v) => {
                                            let mut d = diagnostic(
                                                    format!("largest-stock wire overlaps `{name}` by {v:.6} mm³ outside its pin bearing"),
                                                    "E0839",
                                                );
                                            if let Some(span) = span {
                                                d = d.with_label(Label::new(span, "obstacle"));
                                            }
                                            out.diagnostics.push(d);
                                            Status::Fail
                                        }
                                        Err(e) => {
                                            out.diagnostics.push(diagnostic(
                                                    format!("largest-stock wire clearance against `{name}` is unmeasured: {}", e.message),
                                                    "W0831",
                                                ));
                                            Status::Indeterminate
                                        }
                                    }
                                }
                                Ok(Some(v)) => {
                                    out.diagnostics.push(diagnostic(
                                        format!("clearance envelope meets `{name}` by {v:.6} mm³"),
                                        "W0831",
                                    ));
                                    Status::Indeterminate
                                }
                                Ok(None) => Status::Pass,
                                Err(e) => {
                                    out.diagnostics.push(diagnostic(
                                        format!(
                                            "clearance envelope against `{name}` is unmeasured: {}",
                                            e.message
                                        ),
                                        "W0831",
                                    ));
                                    Status::Indeterminate
                                }
                            }
                        }
                        Err(e) => {
                            out.diagnostics.push(diagnostic(
                                format!("clearance against `{name}` is unmeasured: {}", e.message),
                                "W0831",
                            ));
                            Status::Indeterminate
                        }
                    };
                    out.pairs.push(SpringPair {
                        site: pose.site,
                        obstacle,
                        overlap: exact.ok(),
                        bow_overlap: None,
                        status,
                    });
                };
                for (i, (&other, &other_box)) in members.iter().zip(&boxes).enumerate() {
                    let name = names.get(i).map_or("member", String::as_str);
                    let span = graph
                        .parts
                        .get(i)
                        .and_then(|p| design.shapes.get(p.shape.0))
                        .map(|s| s.span);
                    measure(
                        SpringObstacle::Member(i),
                        name,
                        span,
                        other,
                        other_box,
                        i == pose.members.a || i == pose.members.b,
                        None,
                        &empty_stock,
                    );
                }
                for hw in hardware {
                    measure(
                        SpringObstacle::Hardware(hw.name.clone()),
                        &hw.name,
                        Some(hw.span),
                        hw.handle.as_ref().ok().copied(),
                        None,
                        false,
                        None,
                        &empty_stock,
                    );
                }
                for (id, other, band, other_stock) in &additional {
                    measure(
                        SpringObstacle::Spring(*id),
                        &format!("spring #{}", id.0),
                        None,
                        Some(*other),
                        None,
                        false,
                        band.as_ref(),
                        other_stock,
                    );
                }
                additional.push((pose.site, body, service, stock));
                row.clearance = Status::Pass;
            }
        }
        out.poses.push(row);
    }
    out.poses.sort_by_key(|r| r.site);
    let rows: std::collections::BTreeMap<_, _> = out
        .poses
        .iter_mut()
        .map(|r| (r.site, &mut r.clearance))
        .collect();
    let mut rows = rows;
    for pair in &out.pairs {
        let mut merge = |site| {
            if let Some(clearance) = rows.get_mut(&site) {
                **clearance = crate::joint::worst(**clearance, pair.status);
            }
        };
        merge(pair.site);
        if let SpringObstacle::Spring(site) = pair.obstacle {
            merge(site);
        }
    }
    out
}

#[derive(Clone, Copy, Default)]
struct WireClearance {
    growth: f64,
    stock_body: Option<Handle>,
}

/// A larger wire section lies within its radial increment of the nominal
/// section. When that distance is insufficient, measure the largest extension
/// sweep or use the torsion coil's individual section envelopes.
fn wire_clearance(
    backend: &mut impl GeometryBackend,
    pose: &spring_pose::GeneralPose,
    (body, body_box): (Handle, Option<BBox>),
    (other, other_box): (Option<Handle>, Option<BBox>),
    member: Option<usize>,
    [own, opposite]: [WireClearance; 2],
    pin_mask: Option<Handle>,
) -> GeometryResult<f64> {
    use crate::geom::GeometryError;
    let reach = own.growth + opposite.growth;
    if reach == 0.0 {
        return Ok(0.0);
    }
    let obstacle = other.ok_or_else(|| GeometryError::new("obstacle solid is unavailable"))?;
    if box_gap(&body_box, &other_box).is_some_and(|gap| gap > reach)
        || backend.distance(body, obstacle)? > reach
    {
        return Ok(0.0);
    }
    // A pin's already-verified bearing permits the stock wire to seat in
    // tolerance on that cylinder. Any other material on the pin owner must
    // clear the stock wire, including a wall on the same solid.
    let stock = |w: WireClearance, nominal| {
        if w.growth == 0.0 {
            Some(nominal)
        } else {
            w.stock_body
        }
    };
    if let (Some(a), Some(b)) = (stock(own, body), stock(opposite, obstacle)) {
        let overlap = spring_overlap(backend, a, None, Some(b), None, None)?;
        if overlap > SPRING_OVERLAP_EPS
            && matches!(pose.body, spring_pose::general::Body::Extension(_))
            && member.is_some_and(|m| [pose.members.a, pose.members.b].contains(&m))
        {
            let mask = pin_mask.ok_or_else(|| {
                GeometryError::new("the pin bearing could not be separated from stock-wire overlap")
            })?;
            if backend.common_volume(a, mask)? > SPRING_OVERLAP_EPS {
                let outside = backend.cut(a, mask)?;
                return spring_overlap(backend, outside, None, Some(b), None, None);
            }
        }
        return Ok(overlap);
    }
    if opposite.growth == 0.0
        && matches!(pose.body, spring_pose::general::Body::Torsion { .. })
        && pose.torsion_stock_clear(backend, obstacle, member)?
    {
        return Ok(0.0);
    }
    Err(GeometryError::new(
        "the nominal gap is smaller than the stock envelope",
    ))
}

type ActiveBand = GeometryResult<(Handle, BBox)>;

fn spring_bow_overlap(
    backend: &mut impl GeometryBackend,
    band: Option<&ActiveBand>,
    other: Option<Handle>,
    other_box: Option<BBox>,
    other_band: Option<&ActiveBand>,
    body: (Handle, Option<BBox>),
) -> GeometryResult<Option<f64>> {
    let mut bound: Option<f64> = None;
    if let Some(band) = band {
        let &(h, bbox) = band.as_ref().map_err(Clone::clone)?;
        bound = Some(spring_overlap(
            backend,
            h,
            Some(bbox),
            other,
            other_box,
            None,
        )?);
    }
    if let Some(band) = other_band {
        let &(h, bbox) = band.as_ref().map_err(Clone::clone)?;
        let v = spring_overlap(backend, h, Some(bbox), Some(body.0), body.1, None)?;
        bound = Some(bound.map_or(v, |x| x.max(v)));
    }
    if let (Some(Ok((h, a))), Some(Ok((k, b)))) = (band, other_band) {
        let v = spring_overlap(backend, *h, Some(*a), Some(*k), Some(*b), None)?;
        bound = Some(bound.map_or(v, |x| x.max(v)));
    }
    Ok(bound)
}

pub(crate) const SPRING_OVERLAP_EPS: f64 = 1e-6;

/// The same localized mask is used at the build pose and at motion witnesses.
fn spring_overlap(
    backend: &mut impl GeometryBackend,
    body: Handle,
    bounds: Option<BBox>,
    other: Option<Handle>,
    other_box: Option<BBox>,
    mask: Option<Handle>,
) -> GeometryResult<f64> {
    let other = match OverlapPlan::prefilter(bounds, other, other_box) {
        Ok(other) => other,
        Err(known) => return known,
    };
    let measured = checked_overlap(backend.common_volume(body, other))?;
    if let Some(mask) = mask.filter(|_| measured > SPRING_OVERLAP_EPS) {
        let outside = backend.cut(other, mask)?;
        return checked_overlap(backend.common_volume(body, outside));
    }
    Ok(measured)
}

/// A measured spring overlap, when it is one (finite, not negative).
fn checked_overlap(v: GeometryResult<f64>) -> GeometryResult<f64> {
    let v = v?;
    if v.is_finite() && v >= 0.0 {
        Ok(v)
    } else {
        Err(crate::geom::GeometryError::new(
            "invalid spring overlap measurement",
        ))
    }
}

/// [`spring_overlap`] without a mask, planned for a measurement batch: decided by its
/// prefilter, or the index of its common-volume job — the same value either way.
enum OverlapPlan {
    Known(GeometryResult<f64>),
    Job(usize),
}

impl OverlapPlan {
    /// [`spring_overlap`]'s answer before any kernel call: the obstacle to measure, or the
    /// answer itself (no obstacle solid, or the boxes proven apart).
    fn prefilter(
        bounds: Option<BBox>,
        other: Option<Handle>,
        other_box: Option<BBox>,
    ) -> Result<Handle, GeometryResult<f64>> {
        let other = other.ok_or_else(|| {
            Err(crate::geom::GeometryError::new(
                "obstacle solid is unavailable",
            ))
        })?;
        if box_gap(&bounds, &other_box).is_some() {
            return Err(Ok(0.0));
        }
        Ok(other)
    }

    /// The overlap of `body` (box `bounds`) with `other`, its common volume a job pushed onto
    /// `jobs` when the prefilter does not decide it.
    fn new(
        body: Handle,
        bounds: Option<BBox>,
        other: Option<Handle>,
        other_box: Option<BBox>,
        jobs: &mut Vec<crate::geom::MeasureJob>,
    ) -> Self {
        match Self::prefilter(bounds, other, other_box) {
            Err(known) => OverlapPlan::Known(known),
            Ok(other) => {
                jobs.push(crate::geom::MeasureJob::CommonVolume(body, other));
                OverlapPlan::Job(jobs.len() - 1)
            }
        }
    }

    /// The overlap, from the batch's `answers`.
    fn answer(self, answers: &[crate::geom::MeasureAnswer]) -> GeometryResult<f64> {
        match self {
            OverlapPlan::Known(known) => known,
            OverlapPlan::Job(i) => checked_overlap(match answers.get(i) {
                Some(crate::geom::MeasureAnswer::Value(v)) => v.clone(),
                _ => Err(crate::geom::GeometryError::new(
                    "a spring overlap was left unmeasured",
                )),
            }),
        }
    }
}

fn record_spring_pair(
    out: &mut SpringCollisionReport,
    design: &Design,
    pose: &ElementPose,
    obstacle: SpringObstacle,
    name: &str,
    span: Option<Span>,
    (overlap, bow): (GeometryResult<f64>, GeometryResult<Option<f64>>),
) {
    let overlap = match overlap {
        Ok(v) => Some(v),
        Err(e) => {
            out.diagnostics.push(pose.diagnostic(
                design,
                format!("clearance against `{name}` is unmeasured: {}", e.message),
                "W0831",
            ));
            None
        }
    };
    let mut status = match overlap {
        Some(v) if v > SPRING_OVERLAP_EPS => {
            let mut d = pose.diagnostic(
                design,
                format!("overlaps `{name}` by {v:.6} mm³ outside its bearing allowance"),
                "E0839",
            );
            if let Some(span) = span {
                d = d.with_label(Label::new(span, "obstacle"));
            }
            out.diagnostics.push(d);
            Status::Fail
        }
        Some(_) => Status::Pass,
        None => Status::Indeterminate,
    };
    let bow_overlap = match bow {
        Ok(Some(v)) if v > SPRING_OVERLAP_EPS => {
            status = Status::Fail;
            let mut d = pose.diagnostic(
                design,
                format!("allowed guide bow overlaps `{name}` by {v:.6} mm³"),
                "E0839",
            );
            if let Some(span) = span {
                d = d.with_label(Label::new(span, "obstacle"));
            }
            out.diagnostics.push(d);
            Some(v)
        }
        Ok(v) => v,
        Err(e) => {
            status = Status::Indeterminate;
            out.diagnostics.push(pose.diagnostic(
                design,
                format!(
                    "bow clearance against `{name}` is unmeasured: {}",
                    e.message
                ),
                "W0831",
            ));
            None
        }
    };
    out.pairs.push(SpringPair {
        site: pose.site,
        obstacle,
        overlap,
        bow_overlap,
        status,
    });
}

/// A member's conservative bounding box, or `None` when it cannot be trusted as an
/// enclosure: the backend cannot measure (the stub / a kernel error), or a corner is
/// non-finite, or the box is inverted (`min > max`). `None` never skips anything.
/// Shared with the insertion-order and accessibility prefilters.
pub(crate) fn member_box(backend: &mut impl GeometryBackend, h: Handle) -> Option<BBox> {
    trusted_box(&backend.measure_bbox(h).ok()?)
}

/// An already-measured box, when it can be trusted as an enclosure (every corner
/// finite, `min <= max`); `None` otherwise — the rule [`member_box`] applies.
pub(crate) fn trusted_box(b: &BBox) -> Option<BBox> {
    let sane = (0..3).all(|k| b.min[k].is_finite() && b.max[k].is_finite() && b.min[k] <= b.max[k]);
    sane.then_some(*b)
}

/// The PROOF that two boxes are apart: the largest axis separation between them, when
/// it exceeds [`PREFILTER_MARGIN_MM`] on some axis; `None` (take the exact path) when
/// either box is unknown or the boxes overlap, touch, or come within the margin.
fn box_gap(a: &Option<BBox>, b: &Option<BBox>) -> Option<f64> {
    box_separation(a.as_ref()?, b.as_ref()?)
}

/// [`box_gap`] on two known boxes: the largest axis separation when it exceeds
/// [`PREFILTER_MARGIN_MM`] (the boxes are PROVABLY apart), else `None`. The one
/// separation test every bounding-box prefilter (collision, insertion order,
/// accessibility) shares, so they all skip exactly the same provably-apart pairs.
pub(crate) fn box_separation(a: &BBox, b: &BBox) -> Option<f64> {
    let gap = (0..3)
        .map(|k| (a.min[k] - b.max[k]).max(b.min[k] - a.max[k]))
        .fold(f64::NEG_INFINITY, f64::max);
    (gap.is_finite() && gap > PREFILTER_MARGIN_MM).then_some(gap)
}

/// The detail line of a pair the prefilter decided (no boolean was run).
fn apart_detail(gap: f64) -> String {
    format!(
        "bounding boxes {}mm apart (prefilter margin {}mm): common volume provably 0mm³, \
         within the intended allowance ({}mm³): no collision",
        crate::ir::format_value(round6(gap)),
        crate::ir::format_value(PREFILTER_MARGIN_MM),
        crate::ir::format_value(PRESS_FIT_ALLOWANCE)
    )
}

/// Measure every PANEL NUT (`panel_mount(hole, part, nut)`) against every member in
/// the solved positions. The nut is placed exactly as the assembled STEP places it
/// ([`crate::assembly_export::place_panel_nut`]: coaxial, its top on the panel's
/// far side).
///
/// DECISION — the nut is NOT measured against its OWN panel-mounted part: the nut is
/// threaded onto that part's body, so their overlap (a norm nut's envelope has no
/// bore) IS the intended thread engagement — exactly as a bolt's screw is never
/// measured against the holes it passes through. Against every OTHER member —
/// chiefly the panel itself, whose nut room must clear the nut — the common volume
/// decides PASS / FAIL / INDETERMINATE on the same [`PRESS_FIT_ALLOWANCE`] as a
/// member pair (the nut bearing on the panel's underside is face contact: zero
/// volume). A nut that cannot be placed or measured is INDETERMINATE, never a pass.
///
/// The bounding-box prefilter applies here too: `boxes` holds each member's box (all
/// `None` for the exhaustive run); a nut whose box is provably apart from a member's
/// is decided PASS without a boolean.
fn check_panel_nuts(
    design: &Design,
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    boxes: &[Option<BBox>],
    backend: &mut impl GeometryBackend,
) -> Vec<NutCollision> {
    let sites = crate::assembly_export::panel_nut_sites(design, graph);
    if sites.is_empty() {
        return Vec::new();
    }
    let solved = crate::assembly::solve(design, graph);
    let mut out = Vec::new();
    for site in &sites {
        let placed = crate::assembly_export::place_panel_nut(design, graph, &solved, site, backend);
        let nut_box = match placed {
            Ok(h) if boxes.iter().any(Option::is_some) => member_box(backend, h),
            _ => None,
        };
        for (member, part) in graph.parts.iter().enumerate() {
            if member == site.part {
                continue;
            }
            let (measured, status, detail) = hardware_overlap(
                "panel nut",
                &placed,
                &nut_box,
                placement_of(placements, part.shape),
                &boxes[member],
                backend,
            );
            out.push(HardwareCollision {
                connector: site.connector,
                part: site.part,
                member,
                measured,
                status,
                detail,
            });
        }
    }
    out
}

fn check_washers(
    design: &Design,
    graph: &AssemblyGraph,
    placements: Result<&crate::geom::Placements, &str>,
    boxes: &[Option<BBox>],
    backend: &mut impl GeometryBackend,
) -> (Vec<HardwareCollision>, Vec<BoltHardwareCollision>) {
    use crate::ir::StandardPartKind::PlainWasher;
    let sites = graph.edges.iter().filter_map(|edge| {
        design
            .connectors
            .get(edge.connector)
            .map(|conn| (edge, conn))
    });
    if !sites.clone().any(|(_, conn)| conn.washer().is_some()) {
        return (Vec::new(), Vec::new());
    }
    let solved = placements.map(|p| (crate::assembly::solve(design, graph), p));
    let use_boxes = boxes.iter().any(Option::is_some);
    let mut hardware = Vec::new();
    for (edge, conn) in sites {
        for item in conn
            .fastener()
            .into_iter()
            .chain(conn.washer())
            .filter_map(|i| design.standard_parts.get(i))
        {
            let placed = match &solved {
                Ok((s, p)) => crate::assembly_export::placed_fastener(
                    design, graph, s, edge, item, p, backend,
                ),
                Err(why) => Err(why.to_string()),
            };
            let bbox = match placed {
                Ok(h) if use_boxes => member_box(backend, h),
                _ => None,
            };
            hardware.push((edge, item.kind, placed, bbox));
        }
    }

    let mut members = Vec::new();
    let mut pairs = Vec::new();
    for (washer, _, placed, bbox) in hardware
        .iter()
        .filter(|(_, kind, _, _)| *kind == PlainWasher)
    {
        for (member, part) in graph.parts.iter().enumerate() {
            let h = placements.ok().and_then(|p| placement_of(p, part.shape));
            let (measured, status, detail) =
                hardware_overlap("washer", placed, bbox, h, &boxes[member], backend);
            members.push(HardwareCollision {
                connector: washer.connector,
                part: washer.b,
                member,
                measured,
                status,
                detail,
            });
        }
        for (other, kind, other_shape, other_box) in &hardware {
            // The matching screw and washer share a designed seat. For two
            // washers include the pair only when visiting the earlier connector.
            if other.connector == washer.connector
                || (*kind == PlainWasher && other.connector < washer.connector)
            {
                continue;
            }
            let (measured, status, detail) = match other_shape {
                Ok(h) => hardware_overlap("washer", placed, bbox, Some(*h), other_box, backend),
                Err(why) => (
                    None,
                    Status::Indeterminate,
                    format!("could not place {}: {why}", kind.name()),
                ),
            };
            pairs.push(BoltHardwareCollision {
                washer_connector: washer.connector,
                other_connector: other.connector,
                other_kind: *kind,
                members: [washer.b, other.b],
                measured,
                status,
                detail,
            });
        }
    }
    (members, pairs)
}

/// Compare seated hardware to a member using the same volume tolerance and prefilter.
fn hardware_overlap(
    name: &str,
    hardware: &Result<Handle, String>,
    hardware_box: &Option<BBox>,
    member: Option<Handle>,
    member_box: &Option<BBox>,
    backend: &mut impl GeometryBackend,
) -> (Option<f64>, Status, String) {
    let hw = match hardware {
        Ok(h) => *h,
        Err(why) => {
            return (
                None,
                Status::Indeterminate,
                format!("the {name} could not be placed: {why}; left indeterminate"),
            )
        }
    };
    let Some(member) = member else {
        return (
            None,
            Status::Indeterminate,
            "could not resolve the member to built geometry; left indeterminate".to_string(),
        );
    };
    if let Some(gap) = box_gap(hardware_box, member_box) {
        return (Some(0.0), Status::Pass, apart_detail(gap));
    }
    match decided(backend.common_volume(hw, member), decide_between) {
        Ok((v, status)) => (Some(reported(v)), status, detail_line(status, v)),
        Err(e) => (
            None,
            Status::Indeterminate,
            format!(
                "could not measure common volume: {}; left indeterminate, not silently passed",
                e.message
            ),
        ),
    }
}

/// Every panel-nut row marked INDETERMINATE (the geometry could not be built).
fn unmeasured_nuts(design: &Design, graph: &AssemblyGraph, detail: &str) -> Vec<NutCollision> {
    let mut out = Vec::new();
    for site in crate::assembly_export::panel_nut_sites(design, graph) {
        for member in (0..graph.parts.len()).filter(|&m| m != site.part) {
            out.push(NutCollision {
                connector: site.connector,
                part: site.part,
                member,
                measured: None,
                status: Status::Indeterminate,
                detail: detail.to_string(),
            });
        }
    }
    out
}

/// The member pairs directly joined by a [`crate::ir::ConnectorKind::Coaxial`] connector
/// — intended shaft-in-bore SEATS whose solids overlap by design — as `(min, max)`
/// member pairs, collected ONCE from the edge list (a per-pair edge scan made the pair
/// loop `O(n²·edges)`). A `BTreeSet`, never a `HashMap`. Shared with the
/// insertion-order search.
#[derive(Clone)]
pub(crate) struct CoaxialPairs(std::collections::BTreeSet<(usize, usize)>);

impl CoaxialPairs {
    pub(crate) fn new(design: &Design, graph: &AssemblyGraph) -> Self {
        CoaxialPairs(
            graph
                .edges
                .iter()
                .filter(|e| {
                    design
                        .connectors
                        .get(e.connector)
                        .is_some_and(|c| c.kind == crate::ir::ConnectorKind::Coaxial)
                })
                .map(|e| (e.a.min(e.b), e.a.max(e.b)))
                .collect(),
        )
    }

    /// Whether members `i` and `j` are directly coaxially mated.
    pub(crate) fn contains(&self, i: usize, j: usize) -> bool {
        self.0.contains(&(i.min(j), i.max(j)))
    }
}

/// Every `screw` connector's `(hole member, screw member, thread exemption)` (in world
/// coordinates, `None` when it cannot be built — the pair is then indeterminate).
fn screw_zones(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> Vec<(usize, usize, Option<crate::mechanism::ThreadExemption>)> {
    if design.screws.is_empty() {
        return Vec::new();
    }
    let solved = crate::assembly::solve(design, graph);
    let mut out = Vec::new();
    for e in &graph.edges {
        let is_screw = design
            .connectors
            .get(e.connector)
            .is_some_and(|c| c.kind.screw().is_some());
        if is_screw {
            let ex =
                crate::mechanism::thread_exemption(design, graph, &solved, backend, e.connector);
            out.push((e.a, e.b, ex));
        }
    }
    out
}

/// A screw against its hole part: their overlap OUTSIDE the region the screw's THREAD may
/// engage ([`crate::mechanism::thread_exemption`]: the thread zone without the thread's core
/// and without every place the screw's other material takes) — inside it is the engaged
/// thread (proven by the `screw` connector's own checks). An overlap there that cannot be
/// shown to be the thread's (the screw's other material is unbounded) is indeterminate.
///
/// [`plan_screw_pair`] cuts the thread region from the screw; the common volume of the rest
/// with the hole part is measured with the other pairs' ([`GeometryBackend::exact_pairs`]:
/// exactly the [`GeometryBackend::common_volume`] call), and [`finish_screw_pair`] decides.
struct ScrewPlan {
    /// The hole part (placed).
    hole: Handle,
    /// The screw (placed).
    screw: Handle,
    /// The screw without its thread region.
    outside: Handle,
    ex: crate::mechanism::ThreadExemption,
}

/// The [`ScrewPlan`] of the screw pair `(i, j)`, or its row when the screw, its hole part or
/// its thread zone cannot be built or cut (indeterminate).
#[allow(clippy::too_many_arguments)]
fn plan_screw_pair(
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    i: usize,
    j: usize,
    hole_m: usize,
    screw_m: usize,
    ex: Option<crate::mechanism::ThreadExemption>,
    backend: &mut impl GeometryBackend,
) -> Result<ScrewPlan, PairCollision> {
    let unmeasured = |why: String| PairCollision {
        a: i,
        b: j,
        measured: None,
        status: Status::Indeterminate,
        detail: why,
    };
    let (Some(hh), Some(hs), Some(ex)) = (
        placement_of(placements, graph.parts[hole_m].shape),
        placement_of(placements, graph.parts[screw_m].shape),
        ex,
    ) else {
        return Err(unmeasured(
            "the screw, its hole part or its thread zone could not be built; left indeterminate"
                .to_string(),
        ));
    };
    match backend.cut(hs, ex.region) {
        Ok(outside) => Ok(ScrewPlan {
            hole: hh,
            screw: hs,
            outside,
            ex,
        }),
        Err(e) => Err(unmeasured(format!(
            "could not cut the thread zone from the screw: {}; left indeterminate",
            e.message
        ))),
    }
}

/// The row of the screw pair `(i, j)` from `cv`, the common volume of the screw outside its
/// thread region with the hole part ([`plan_screw_pair`]).
fn finish_screw_pair(
    i: usize,
    j: usize,
    plan: ScrewPlan,
    cv: GeometryResult<f64>,
    backend: &mut impl GeometryBackend,
) -> PairCollision {
    let ScrewPlan {
        hole: hh,
        screw: hs,
        ex,
        ..
    } = plan;
    let (v, mut status) = match decided(cv, decide_between) {
        Ok(decided) => decided,
        Err(e) => {
            return PairCollision {
                a: i,
                b: j,
                measured: None,
                status: Status::Indeterminate,
                detail: format!(
                    "could not measure common volume: {}; left indeterminate, not silently passed",
                    e.message
                ),
            }
        }
    };
    let detail = match status {
        Status::Pass => match &ex.unbounded {
            None => format!(
                "screwed in: overlap only inside the thread zone (outside it {}mm³)",
                shown_volume(v)
            ),
            Some(why) => {
                status = Status::Indeterminate;
                format!(
                    "the screw overlaps its hole part only inside the thread zone, but its \
                     material besides the thread cannot be bounded ({why}): that overlap is not \
                     proven to be the thread's; left indeterminate"
                )
            }
        },
        Status::Fail => {
            // Outside the whole zone, or inside it by more than the thread?
            let in_zone = backend
                .cut(hs, ex.zone)
                .and_then(|o| backend.common_volume(o, hh))
                .map(decide);
            if matches!(in_zone, Ok(Status::Fail)) {
                format!(
                    "{} — the screw overlaps its hole part OUTSIDE the thread zone (a shoulder \
                     or head sunk into the part, or the thread running past a blind hole)",
                    detail_line(status, v)
                )
            } else {
                format!(
                    "{} — inside the thread zone the screw meets its hole part with more than \
                     its thread: material fused onto the thread or filling its grooves (it \
                     reaches into the hole's thread), or material left in the hole's bore",
                    detail_line(status, v)
                )
            }
        }
        Status::Indeterminate => detail_line(status, v),
    };
    PairCollision {
        a: i,
        b: j,
        measured: Some(reported(v)),
        status,
        detail,
    }
}

/// The mesh verdicts of [`plan_pair`] for every pair that will take the exact path (not a
/// screw's thread zone; a coaxially seated pair always, any other when the boxes do not
/// prove it apart), keyed `(i, j)`: judged in parallel. Empty without meshes or without the
/// prefilter.
#[allow(clippy::too_many_arguments)]
fn judge_on_meshes(
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    boxes: &[Option<BBox>],
    zones: &[(usize, usize, Option<crate::mechanism::ThreadExemption>)],
    coax: &CoaxialPairs,
    prove_apart: bool,
    backend: &mut impl GeometryBackend,
) -> std::collections::BTreeMap<(usize, usize), (crate::collide::Verdict, f64)> {
    use rayon::prelude::*;
    let mut out = std::collections::BTreeMap::new();
    if !prove_apart || !crate::collide::enabled() {
        return out;
    }
    let n = graph.parts.len();
    // The pairs to judge, and the members they need meshes of (in the order first needed).
    let mut tasks = Vec::new();
    let mut needed = vec![false; n];
    let mut handles: Vec<Handle> = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            if zones
                .iter()
                .any(|(h, s, _)| (*h == i && *s == j) || (*h == j && *s == i))
                || (!coax.contains(i, j) && box_gap(&boxes[i], &boxes[j]).is_some())
            {
                continue;
            }
            for m in [i, j] {
                if !needed[m] {
                    needed[m] = true;
                    if let Some(h) = placement_of(placements, graph.parts[m].shape) {
                        handles.push(h);
                    }
                }
            }
            tasks.push((i, j));
        }
    }
    // Their meshes, all at once (the backend may build them in parallel).
    let t_step = crate::profile::Stamp::now();
    let built = backend.collision_meshes(&handles);
    crate::ride_assembly::note(
        &format!(
            "  collision: {} meshes for {} pairs",
            handles.len(),
            tasks.len()
        ),
        t_step,
    );
    let t_step = crate::profile::Stamp::now();
    let mut meshes: Vec<Option<crate::collide::MeshInstance>> = vec![None; n];
    for (m, slot) in meshes.iter_mut().enumerate() {
        if !needed[m] {
            continue;
        }
        if let Some(h) = placement_of(placements, graph.parts[m].shape) {
            if let Some(k) = handles.iter().position(|&x| x == h) {
                *slot = built.get(k).cloned().flatten();
            }
        }
    }
    let verdicts: Vec<Option<(crate::collide::Verdict, f64)>> = tasks
        .par_iter()
        .map(|&(i, j)| {
            let (Some(mi), Some(mj)) = (&meshes[i], &meshes[j]) else {
                return None;
            };
            match crate::collide::judge_quick(mi, mj, PRESS_FIT_ALLOWANCE, 1.0) {
                crate::collide::Quick::Done(v) => Some((v, 0.0)),
                crate::collide::Quick::Deep(_) => Some((crate::collide::Verdict::Unsure, 0.0)),
            }
        })
        .collect();
    for (pair, verdict) in tasks.into_iter().zip(verdicts) {
        if let Some(v) = verdict {
            out.insert(pair, v);
        }
    }
    crate::ride_assembly::note("  collision: the mesh judge", t_step);
    out
}

/// A row of the pair table: decided without the kernel, or its kernel task's index in
/// [`GeometryBackend::exact_pairs`] (for a screw and its hole part: the common volume of the
/// screw outside its thread region with the hole part, [`finish_screw_pair`]).
enum PairRow {
    Done(PairCollision),
    Screw {
        i: usize,
        j: usize,
        plan: ScrewPlan,
        task: usize,
    },
    Exact {
        i: usize,
        j: usize,
        seated: bool,
        task: usize,
    },
}

/// What [`plan_pair`] decides for a pair: its row, or the kernel measurements it takes —
/// a [`GeometryBackend::separation_exceeds`] first when `apart_first`, then the common volume.
enum PairPlan {
    Done(PairCollision),
    Exact {
        hi: Handle,
        hj: Handle,
        apart_first: bool,
    },
}

/// Decide one pair `(i, j)` as far as it goes without the kernel's exact measurements (those
/// are [`finish_pair`]'s). `seated` is `true` when the two members are directly coaxially
/// mated (an intended shaft-in-bore seat) so an overlap is the intended fit, not a
/// collision. `judged`: its verdict on the collision meshes, when [`judge_on_meshes`] judged
/// it.
#[allow(clippy::too_many_arguments)]
fn plan_pair(
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    i: usize,
    j: usize,
    seated: bool,
    prove_apart: bool,
    judged: Option<(crate::collide::Verdict, f64)>,
    backend: &mut impl GeometryBackend,
) -> PairPlan {
    let shape_i = graph.parts[i].shape;
    let shape_j = graph.parts[j].shape;
    let (Some(hi), Some(hj)) = (
        placement_of(placements, shape_i),
        placement_of(placements, shape_j),
    ) else {
        return PairPlan::Done(PairCollision {
            a: i,
            b: j,
            measured: None,
            status: Status::Indeterminate,
            detail: "could not resolve a sub-part to built geometry; left indeterminate"
                .to_string(),
        });
    };
    // With `prove_apart` (the prefiltered run), a kernel SEPARATION above zero proves the
    // pair apart — no common volume at all (the separation is 0 for touching, overlapping
    // AND nested solids; the boundary distance is not: a pin wholly inside a block reads as
    // apart) — so the boolean is not needed: the exact counterpart of the box prefilter for
    // solids whose boxes overlap (a link riding in a big track segment's channel). Same row
    // as the boolean's `0`. A seated pair's verdict is the seat's whatever it shares: the
    // meshes proving the seat apart give its row's `0` (the boolean's), else it takes the
    // boolean; an unmeasurable separation falls back to it. (Only an APART verdict stands in
    // for the boolean: the rows are the kernel's, with or without the meshes.)
    if prove_apart && seated {
        if let Some((crate::collide::Verdict::Apart(d), _)) = judged {
            if d > APART_EPS {
                return PairPlan::Done(PairCollision {
                    a: i,
                    b: j,
                    measured: Some(0.0),
                    status: Status::Pass,
                    detail: seat_detail([0.0; 2]),
                });
            }
        }
    }
    if prove_apart && !seated {
        // The collision MESHES first ([`crate::collide`]): a gap wider than both meshes'
        // deviations proves the real solids apart too — the same row, without the kernel.
        // (An `Apart` distance is already the real solids' bound: the deviations are
        // subtracted by the judge.) The pair was judged on the meshes up front
        // ([`judge_on_meshes`]); a pair not judged there is judged here.
        let verdict = match judged {
            Some((v, _)) => Some(v),
            None if crate::collide::enabled() => {
                match (backend.collision_mesh(hi), backend.collision_mesh(hj)) {
                    (Some(mi), Some(mj)) => {
                        match crate::collide::judge_quick(&mi, &mj, PRESS_FIT_ALLOWANCE, 1.0) {
                            crate::collide::Quick::Done(v) => Some(v),
                            crate::collide::Quick::Deep(_) => None,
                        }
                    }
                    _ => None,
                }
            }
            None => None,
        };
        if let Some(crate::collide::Verdict::Apart(d)) = verdict {
            if d > APART_EPS {
                return PairPlan::Done(PairCollision {
                    a: i,
                    b: j,
                    measured: Some(0.0),
                    status: Status::Pass,
                    detail: detail_line(Status::Pass, [0.0; 2]),
                });
            }
        }
    }
    // The kernel: a separation first (the prefiltered run, an unseated pair), then the
    // boolean unless that proved the pair apart.
    PairPlan::Exact {
        hi,
        hj,
        apart_first: prove_apart && !seated,
    }
}

/// The row of a pair [`plan_pair`] left to the kernel, from its [`ExactPair`] measurements
/// (`None`: unmeasured). A separation proving the pair apart is the boolean's `0` row; an
/// unmeasurable separation falls back to the boolean, which was measured then.
fn finish_pair(i: usize, j: usize, seated: bool, measured: Option<ExactPair>) -> PairCollision {
    let measured = measured.unwrap_or(ExactPair {
        apart: None,
        common: None,
    });
    if let Some(Ok(true)) = measured.apart {
        return PairCollision {
            a: i,
            b: j,
            measured: Some(0.0),
            status: Status::Pass,
            detail: detail_line(Status::Pass, [0.0; 2]),
        };
    }
    let cv = measured.common.unwrap_or_else(|| {
        Err(crate::geom::GeometryError::new(
            "the kernel returned no measurement",
        ))
    });
    // A coaxially-seated pair's overlap is the intended seat: report PASS (intended contact)
    // rather than a false interference, no matter the measured volume. Every other pair decides
    // against the allowance.
    let verdict = |v| {
        if seated {
            Status::Pass
        } else {
            decide_between(v)
        }
    };
    match decided(cv, verdict) {
        Ok((v, status)) => PairCollision {
            a: i,
            b: j,
            measured: Some(reported(v)),
            status,
            detail: if seated {
                seat_detail(v)
            } else {
                detail_line(status, v)
            },
        },
        Err(e) => PairCollision {
            a: i,
            b: j,
            measured: None,
            status: Status::Indeterminate,
            detail: format!(
                "could not measure common volume: {}; left indeterminate, not silently passed",
                e.message
            ),
        },
    }
}

/// The row of a coaxially seated pair sharing `v` mm³: the intended seat.
fn seat_detail(v: [f64; 2]) -> String {
    format!(
        "common volume {}mm³ is the intended coaxial seat (shaft-in-bore); not a collision",
        shown_volume(v)
    )
}

/// A common volume that lies between two values, as the reports show it.
fn shown_volume(v: [f64; 2]) -> String {
    shown_between(v, |v| crate::ir::format_value(round6(v)))
}

/// The one number that stands for it in a row.
fn reported(v: [f64; 2]) -> f64 {
    nearer_end(v, PRESS_FIT_ALLOWANCE)
}

/// [`decide`] on a common volume that lies between two values.
fn decide_between(v: [f64; 2]) -> Status {
    verdict_between(v, PRESS_FIT_ALLOWANCE, decide)
}

/// A kernel separation above this (mm) proves two solids apart ([`finish_pair`]).
const APART_EPS: f64 = 1e-6;

/// Decide a [`Status`] for a measured common volume against the press-fit
/// allowance, honoring the near-boundary determinism band.
///
///  - `<= allowance − eps`           => PASS (no meaningful overlap / intended fit);
///  - within `eps` of the allowance  => INDETERMINATE (knife-edge, may flip on a
///    different kernel/platform);
///  - `> allowance + eps`            => FAIL (a real collision).
///
/// A non-finite measurement is always INDETERMINATE.
fn decide(measured: f64) -> Status {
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

/// A human-readable detail line for a decided pair.
fn detail_line(status: Status, measured: [f64; 2]) -> String {
    let m = shown_volume(measured);
    let a = crate::ir::format_value(PRESS_FIT_ALLOWANCE);
    match status {
        Status::Pass => {
            format!("common volume {m}mm³ within the intended allowance ({a}mm³): no collision")
        }
        Status::Fail => {
            format!("common volume {m}mm³ exceeds the intended allowance ({a}mm³): parts collide")
        }
        Status::Indeterminate => format!(
            "common volume {m}mm³ is within the determinism band of the {a}mm³ allowance; \
             cannot confidently decide (indeterminate)"
        ),
    }
}

/// Round to 6 significant figures for display (never for the verdict).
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
    use crate::assembly::build_graph;
    use crate::geom::{GeometryBackend, GeometryResult, Handle, StubBackend};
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

    const GEAR_PAIR: &str = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
        }
        fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(module * teeth, 6.0mm, axis);
            provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
            return blank;
        }
        fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa);
            let g2 = gear(module, z2, pa);
            connect(mesh(g1), mesh(g2));
            return union(g1, g2);
        }
    "#;

    /// A press-fit shaft seated INTO a bushing bore: a COAXIAL connector (classify
    /// maps a Bore<->Shaft fit pair to Coaxial). The solids share the +Z axis and
    /// legitimately overlap (the shaft inside the bore) — that overlap is the
    /// intended SEAT, which the collision check must NOT false-fail (FIX 3).
    const COAXIAL_PRESS_FIT: &str = r#"
        struct Bore  { d: Length, fit: FitClass }
        struct Shaft { d: Length, fit: FitClass }
        fn main() { emit pressfit(); }
        fn bushing() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(20.0mm, 10.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H7 });
            return body;
        }
        fn shaft() -> Solid {
            let axis: Axis = datum_z();
            let pin = cylinder(8.0mm, 20.0mm, axis);
            provide(pin.axis, Shaft { d: 8.0mm, fit: p6 });
            return pin;
        }
        fn pressfit() -> Solid {
            let a = bushing();
            let b = shaft();
            connect(a.inner, b.axis);
            return union(a, b);
        }
    "#;

    /// How [`FakeBackend`] answers `measure_bbox`.
    #[derive(Clone, Copy)]
    enum Boxes {
        /// The default trait behaviour: unmeasurable (`Err`), like the stub.
        Unmeasurable,
        /// Every handle gets its own unit box `1000 * id` mm along X: all pairwise apart.
        Apart,
        /// Every handle gets the SAME unit box: all pairwise overlapping.
        Overlapping,
        /// The k-th box MEASURED is the unit box at `gap * k` mm along X (members are
        /// boxed in member order), so consecutive members sit `gap - 1` mm apart.
        Spaced(f64),
    }

    /// A StubBackend wrapper that scripts `common_volume` so the collision DECISION
    /// logic can be exercised without OCCT (lowering + placement bookkeeping run as
    /// the real path; only the measurement is scripted). It also scripts the bounding
    /// boxes the prefilter reads and COUNTS the booleans actually run.
    struct FakeBackend {
        inner: StubBackend,
        common_volume: f64,
        boxes: Boxes,
        booleans: usize,
        boxed: usize,
        /// `common_volume` errors (an unmeasurable kernel boolean) instead of answering.
        boolean_errors: bool,
        /// The distance (so the separation) of every pair; `None`: the stub's (unmeasurable).
        separation: Option<f64>,
        /// The two values `common_volume` lies between, when no more is known of it.
        between: Option<[f64; 2]>,
    }
    impl FakeBackend {
        fn with_common_volume(v: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                common_volume: v,
                boxes: Boxes::Unmeasurable,
                booleans: 0,
                boxed: 0,
                boolean_errors: false,
                separation: None,
                between: None,
            }
        }
        fn with_boxes(v: f64, boxes: Boxes) -> Self {
            FakeBackend {
                boxes,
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
            match self.separation {
                Some(d) => Ok(d),
                None => self.inner.distance(a, b),
            }
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            self.booleans += 1;
            if self.boolean_errors {
                return Err(crate::geom::GeometryError::new("scripted kernel failure"));
            }
            if let Some(between) = self.between {
                return Err(
                    crate::geom::GeometryError::new("no boolean tells").with_between(between)
                );
            }
            Ok(self.common_volume)
        }
        fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
            let k = self.boxed as f64;
            self.boxed += 1;
            let x = match self.boxes {
                Boxes::Unmeasurable => return self.inner.measure_bbox(h),
                Boxes::Apart => 1000.0 * h.0 as f64,
                Boxes::Overlapping => 0.0,
                Boxes::Spaced(gap) => gap * k,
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

    #[test]
    fn non_overlapping_pair_passes() {
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(report.pairs.len(), 1, "one pair for two members");
        assert_eq!(report.pairs[0].status, Status::Pass);
        assert!(!report.has_collision());
    }

    #[test]
    fn overlapping_pair_is_a_collision_fail() {
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_common_volume(150.0);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(report.pairs[0].status, Status::Fail);
        assert!(report.has_collision());
    }

    #[test]
    fn stub_backend_makes_every_pair_indeterminate_not_a_silent_pass() {
        // No kernel => common_volume errors => every pair Indeterminate, never a
        // silent pass.
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        let mut b = StubBackend::new();
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(report.pairs.len(), 1);
        assert_eq!(report.pairs[0].status, Status::Indeterminate);
        assert!(
            !report.has_collision(),
            "indeterminate is a soft, not hard, fail"
        );
        assert_eq!(report.indeterminate(), 1);
    }

    #[test]
    fn near_allowance_is_indeterminate() {
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        // Exactly at the allowance: within the determinism band => indeterminate.
        let mut b = FakeBackend::with_common_volume(PRESS_FIT_ALLOWANCE);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(report.pairs[0].status, Status::Indeterminate);
    }

    // Value: protects=a pair whose shared volume is only known to lie between two values is clear or collides
    // only where both say so, and the report names the two; fails_when=their middle is held against the
    // allowance, or shown as if it had been measured; why_new=no measurement had a range before;
    // seam=decided in finish_pair; no_claim=how it is measured
    #[test]
    fn a_volume_between_two_values_is_a_verdict_only_where_both_agree() {
        for (program, between, want, shown) in [
            (GEAR_PAIR, [0.992, 1.004], Status::Indeterminate, None),
            (GEAR_PAIR, [0.2, 0.21], Status::Pass, Some(0.21)),
            (GEAR_PAIR, [1.5, 1.52], Status::Fail, Some(1.5)),
            (COAXIAL_PRESS_FIT, [0.9, 1.2], Status::Pass, Some(0.9)),
        ] {
            let d = design_of(program);
            let g = build_graph(&d);
            let mut b = FakeBackend::with_common_volume(0.0);
            b.between = Some(between);
            let pair = &check_collisions(&d, &g, &mut b).pairs[0];
            assert_eq!(pair.status, want, "{between:?}");
            assert_eq!(pair.measured, shown, "{}", pair.detail);
            let [low, high] = between;
            let both = format!("common volume between {low} and {high}mm³");
            assert_eq!(
                pair.detail.contains(&both),
                shown.is_some(),
                "{}",
                pair.detail
            );
        }
    }

    #[test]
    fn a_coaxial_seat_overlap_is_not_a_collision() {
        // FIX 3: a shaft seated into a bore (a COAXIAL mate) overlaps by design —
        // that overlap is the intended seat, NOT a collision. Even a large measured
        // common volume must report PASS for the directly-mated coaxial pair.
        let d = design_of(COAXIAL_PRESS_FIT);
        let g = build_graph(&d);
        // Confirm the connector really is coaxial (the case FIX 3 targets).
        assert_eq!(d.connectors.len(), 1);
        assert_eq!(d.connectors[0].kind, crate::ir::ConnectorKind::Coaxial);
        // A big overlap (the shaft inside the bore) would FAIL for a non-mated pair.
        let mut b = FakeBackend::with_common_volume(500.0);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(
            report.pairs.len(),
            1,
            "one pair for the two press-fit members"
        );
        assert_eq!(
            report.pairs[0].status,
            Status::Pass,
            "the intended coaxial seat must not be a false interference"
        );
        assert!(!report.has_collision());
        assert!(report.pairs[0].detail.contains("intended coaxial seat"));
    }

    #[test]
    fn a_gear_mesh_overlap_is_still_a_real_collision() {
        // The exclusion is SPECIFIC to coaxial seats: a directly-meshed gear pair
        // that overlaps (oversized blanks, like colliding_gears.datum) is still a
        // real collision FAIL — gear teeth should be tangent, not interpenetrating.
        let d = design_of(GEAR_PAIR);
        let g = build_graph(&d);
        assert_eq!(d.connectors[0].kind, crate::ir::ConnectorKind::GearMesh);
        let mut b = FakeBackend::with_common_volume(150.0);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(report.pairs[0].status, Status::Fail);
        assert!(report.has_collision());
    }

    /// Three plain (un-mated) members: `n = 3` => three pairs.
    const THREE_LOOSE: &str = r#"
        fn main() { emit trio(); }
        fn trio() -> Solid {
            let axis: Axis = datum_z();
            let a = cylinder(10.0mm, 5.0mm, axis);
            let b = cylinder(10.0mm, 5.0mm, axis);
            let c = cylinder(10.0mm, 5.0mm, axis);
            return union(a, b, c);
        }
    "#;

    #[test]
    fn provably_apart_pairs_skip_the_boolean_and_pass() {
        // Boxes far apart => no boolean at all; each pair PASSes with a proven 0 volume
        // (the fake would report a 150 mm³ collision if it were asked).
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        assert_eq!(g.parts.len(), 3);
        let mut b = FakeBackend::with_boxes(150.0, Boxes::Apart);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(b.booleans, 0, "apart boxes must not be booleaned");
        assert_eq!(report.pairs.len(), 3);
        for p in &report.pairs {
            assert_eq!(p.status, Status::Pass, "{}", p.detail);
            assert_eq!(p.measured, Some(0.0));
            assert!(p.detail.contains("bounding boxes"), "{}", p.detail);
        }
        assert!(!report.has_collision());
    }

    #[test]
    fn overlapping_boxes_still_get_the_exact_check() {
        // Overlapping boxes prove nothing: every pair is booleaned, and the fake's
        // collision is reported exactly as without the prefilter.
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_boxes(150.0, Boxes::Overlapping);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(b.booleans, 3);
        assert!(report.pairs.iter().all(|p| p.status == Status::Fail));
    }

    #[test]
    fn unmeasurable_boxes_never_skip() {
        // A backend that cannot box (the stub's default) keeps the exhaustive behaviour.
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_common_volume(150.0);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(b.booleans, 3);
        assert!(report.has_collision());
    }

    #[test]
    fn exhaustive_filter_booleans_every_pair_even_when_apart() {
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_boxes(0.0, Boxes::Apart);
        let report = check_collisions_with(&d, &g, &mut b, PairFilter::Exhaustive);
        assert_eq!(b.booleans, 3);
        // Same verdicts the prefilter reaches for these (truly 0-volume) pairs.
        let mut b2 = FakeBackend::with_boxes(0.0, Boxes::Apart);
        let filtered = check_collisions(&d, &g, &mut b2);
        let verdicts = |r: &CollisionReport| -> Vec<(usize, usize, Status, Option<f64>)> {
            r.pairs
                .iter()
                .map(|p| (p.a, p.b, p.status, p.measured))
                .collect()
        };
        assert_eq!(verdicts(&report), verdicts(&filtered));
    }

    #[test]
    fn a_coaxial_seat_is_never_prefiltered() {
        // Even with apart boxes the seated pair takes the exact path: its verdict and
        // detail are the seat's.
        let d = design_of(COAXIAL_PRESS_FIT);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_boxes(500.0, Boxes::Apart);
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(b.booleans, 1);
        assert_eq!(report.pairs[0].status, Status::Pass);
        assert!(report.pairs[0].detail.contains("intended coaxial seat"));
    }

    #[test]
    fn boxes_within_the_margin_are_not_skipped() {
        // Members 0, 1, 2 boxed at x = 0, s, 2s with s = 1 + margin/2: the consecutive
        // pairs (0,1) and (1,2) sit HALF a margin apart — inside it, so they must be
        // booleaned (and keep the fake's real FAIL verdict) — while (0,2) is 1 + margin
        // apart and is skipped as a proven PASS.
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let mut b = FakeBackend::with_boxes(150.0, Boxes::Spaced(1.0 + PREFILTER_MARGIN_MM / 2.0));
        let report = check_collisions(&d, &g, &mut b);
        assert_eq!(b.booleans, 2, "the two near pairs are booleaned");
        let verdict = |a: usize, c: usize| {
            report
                .pairs
                .iter()
                .find(|p| p.a == a && p.b == c)
                .map(|p| p.status)
        };
        assert_eq!(verdict(0, 1), Some(Status::Fail));
        assert_eq!(verdict(1, 2), Some(Status::Fail));
        assert_eq!(verdict(0, 2), Some(Status::Pass));
        // Touching boxes (gap 0) are never a proof either.
        let mut touching = FakeBackend::with_boxes(150.0, Boxes::Spaced(1.0));
        let report = check_collisions(&d, &g, &mut touching);
        assert_eq!(touching.booleans, 2);
        assert!(report.has_collision());
    }

    // Value: protects=a member is left out of a reused spring measurement only when every spring-side test of it returns at its box prefilter; fails_when=a member inside a guard's margin, beyond the box gap but within the wire growth, or with an unknown box counts as decided; why_new=SpringReach is new; seam=SpringReach::decides; no_claim=does not pin which guards spring_pairs_traced records
    #[test]
    fn spring_reach_decides_a_member_only_beyond_every_guard() {
        let unit = |x: f64| {
            Some(BBox {
                min: [x, 0.0, 0.0],
                max: [x + 1.0, 1.0, 1.0],
            })
        };
        let none = SpringReach::default();
        assert!(none.decides(unit(0.0)), "no spring test reads it");
        assert!(!none.decides(None), "an unknown box decides nothing");
        let reach = SpringReach {
            guards: vec![(unit(0.0), 0.5), (unit(10.0), 0.0)],
            ..SpringReach::default()
        };
        assert!(reach.decides(unit(5.0)), "3 mm and 4 mm clear of both");
        assert!(
            !reach.decides(unit(1.3)),
            "beyond the box gap, within the growth"
        );
        assert!(!reach.decides(unit(8.95)), "inside the prefilter margin");
        assert!(!reach.decides(unit(0.5)), "overlapping");
        assert!(!reach.decides(None));
        let unknown = SpringReach {
            guards: vec![(None, 0.0)],
            ..SpringReach::default()
        };
        assert!(
            !unknown.decides(unit(50.0)),
            "an unknown spring box decides nothing"
        );
    }

    #[test]
    fn box_gap_is_conservative_at_the_edges() {
        let unit = |x: f64| {
            Some(BBox {
                min: [x, 0.0, 0.0],
                max: [x + 1.0, 1.0, 1.0],
            })
        };
        // Touching, inside the margin, exactly at the margin: never a proof.
        assert_eq!(box_gap(&unit(0.0), &unit(1.0)), None);
        assert_eq!(
            box_gap(&unit(0.0), &unit(1.0 + PREFILTER_MARGIN_MM / 2.0)),
            None
        );
        // Exactly at the margin (exact float arithmetic: the gap is `margin - 0`).
        let below = Some(BBox {
            min: [-1.0, 0.0, 0.0],
            max: [0.0, 1.0, 1.0],
        });
        assert_eq!(box_gap(&below, &unit(PREFILTER_MARGIN_MM)), None);
        // Overlapping on X but apart on Z is apart.
        let high = Some(BBox {
            min: [0.5, 0.0, 5.0],
            max: [1.5, 1.0, 6.0],
        });
        assert_eq!(box_gap(&unit(0.0), &high), Some(4.0));
        // Beyond the margin (either order).
        assert_eq!(box_gap(&unit(0.0), &unit(3.0)), Some(2.0));
        assert_eq!(box_gap(&unit(3.0), &unit(0.0)), Some(2.0));
        // An unknown box proves nothing.
        assert_eq!(box_gap(&None, &unit(100.0)), None);
        assert_eq!(box_gap(&unit(100.0), &None), None);
    }

    #[test]
    fn an_apart_pair_whose_boolean_would_error_is_a_proven_pass_not_indeterminate() {
        // The ONE documented difference from the exhaustive check: when the kernel boolean
        // cannot measure, the exhaustive run reports INDETERMINATE, while disjoint
        // conservative boxes still PROVE the zero overlap — so the prefilter says PASS.
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let failing = |boxes| FakeBackend {
            boolean_errors: true,
            ..FakeBackend::with_boxes(0.0, boxes)
        };
        let exhaustive =
            check_collisions_with(&d, &g, &mut failing(Boxes::Apart), PairFilter::Exhaustive);
        assert!(exhaustive
            .pairs
            .iter()
            .all(|p| p.status == Status::Indeterminate));
        let filtered = check_collisions(&d, &g, &mut failing(Boxes::Apart));
        assert!(filtered.pairs.iter().all(|p| p.status == Status::Pass));
        // Without the proof (overlapping boxes) the prefiltered run is just as
        // INDETERMINATE as the exhaustive one — never a silent pass.
        let near = check_collisions(&d, &g, &mut failing(Boxes::Overlapping));
        assert!(near.pairs.iter().all(|p| p.status == Status::Indeterminate));
    }

    #[test]
    fn the_default_exact_pairs_are_the_calls_one_by_one() {
        use crate::geom::ExactPair;
        // For each pair: the separation decision when asked for, then the boolean unless
        // that decision proved the pair apart — in pair order.
        let run = |separation: Option<f64>, boolean_errors: bool| {
            let mut b = FakeBackend {
                separation,
                boolean_errors,
                ..FakeBackend::with_common_volume(2.5)
            };
            let x = b.box3(1.0, 1.0, 1.0).expect("a box");
            let y = b.box3(2.0, 1.0, 1.0).expect("a box");
            let got = b.exact_pairs(&[(x, y, true), (y, x, false)], APART_EPS);
            (got, b.booleans)
        };
        let volume = |v: f64| Some(Ok(v));
        // Apart: no boolean for the first pair; the second never asked for the separation.
        let (got, booleans) = run(Some(0.5), false);
        assert_eq!(
            got,
            vec![
                ExactPair {
                    apart: Some(Ok(true)),
                    common: None
                },
                ExactPair {
                    apart: None,
                    common: volume(2.5)
                },
            ]
        );
        assert_eq!(booleans, 1);
        // Within `eps`, or not finite: not a proof — the boolean decides.
        for d in [APART_EPS, 1e-9, f64::INFINITY, f64::NAN] {
            let (got, booleans) = run(Some(d), false);
            assert_eq!(got[0].apart, Some(Ok(false)), "separation {d}");
            assert_eq!(got[0].common, volume(2.5), "separation {d}");
            assert_eq!(booleans, 2, "separation {d}");
        }
        // An unmeasurable separation falls back to the boolean; a failing boolean is its error.
        let (got, booleans) = run(None, true);
        assert!(matches!(got[0].apart, Some(Err(_))));
        assert!(matches!(got[0].common, Some(Err(_))));
        assert!(matches!(got[1].common, Some(Err(_))));
        assert_eq!(booleans, 2);
    }

    #[test]
    fn a_kernel_separation_proves_overlapping_boxes_apart_through_the_batch() {
        // Overlapping boxes, no meshes: the kernel batch decides. A separation above the
        // epsilon is the boolean's `0` row without the boolean; one within it is not a proof.
        let d = design_of(THREE_LOOSE);
        let g = build_graph(&d);
        let mut apart = FakeBackend {
            separation: Some(0.5),
            ..FakeBackend::with_boxes(150.0, Boxes::Overlapping)
        };
        let report = check_collisions(&d, &g, &mut apart);
        assert_eq!(apart.booleans, 0);
        assert_eq!(report.pairs.len(), 3);
        for p in &report.pairs {
            assert_eq!(p.status, Status::Pass);
            assert_eq!(p.measured, Some(0.0));
            assert_eq!(p.detail, detail_line(Status::Pass, [0.0; 2]));
        }
        let mut touching = FakeBackend {
            separation: Some(APART_EPS / 2.0),
            ..FakeBackend::with_boxes(150.0, Boxes::Overlapping)
        };
        let report = check_collisions(&d, &g, &mut touching);
        assert_eq!(touching.booleans, 3);
        assert!(report.pairs.iter().all(|p| p.status == Status::Fail));
    }

    #[test]
    fn a_pair_the_batch_left_unmeasured_is_indeterminate() {
        // A backend whose batch came back short never turns the missing pair into a pass —
        // not even a seated one.
        for seated in [false, true] {
            let row = finish_pair(0, 1, seated, None);
            assert_eq!(row.status, Status::Indeterminate, "seated {seated}");
            assert_eq!(row.measured, None);
            assert!(row.detail.contains("no measurement"), "{}", row.detail);
        }
    }
}
