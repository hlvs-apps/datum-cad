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
//! Determinism: pairs are measured in `(i, j)` member order with `i < j` (a `Vec`,
//! never a `HashMap`), so the report is reproducible. Finiteness is validated at
//! the lowering boundary before any coordinate reaches the kernel (a NaN/Inf
//! coordinate can SIGSEGV OCCT).

use crate::assembly::AssemblyGraph;
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{lower_with_placements, placement_of, GeometryBackend};
use crate::ir::Design;

/// The intended press-fit allowance (mm³). A common volume at or below this is
/// treated as an INTENDED interference (a press fit / tangent-face boolean fuzz),
/// not a collision. Chosen above kernel boolean noise but below any meaningful
/// solid overlap. A value above it on the violating side is a collision FAIL; a
/// value within [`NEAR_BOUNDARY_EPSILON`] of it is INDETERMINATE.
pub const PRESS_FIT_ALLOWANCE: f64 = 1.0;

/// One pairwise collision result between two placed sub-parts.
#[derive(Clone, Debug, PartialEq)]
pub struct PairCollision {
    /// The first sub-part member index (`i < j`).
    pub a: usize,
    /// The second sub-part member index.
    pub b: usize,
    /// The measured common volume (mm³), when a measurement was obtained.
    pub measured: Option<f64>,
    /// The lattice verdict for this pair.
    pub status: Status,
    /// A human-readable detail line.
    pub detail: String,
}

/// One panel nut (`panel_mount(hole, part, nut)`) measured against one member.
#[derive(Clone, Debug, PartialEq)]
pub struct NutCollision {
    /// The panel mount's connector (index into [`Design::connectors`]).
    pub connector: usize,
    /// The panel-mounted part member the nut is threaded onto.
    pub part: usize,
    /// The member the nut is measured against (never `part` itself).
    pub member: usize,
    /// The measured common volume (mm³), when a measurement was obtained.
    pub measured: Option<f64>,
    /// The lattice verdict.
    pub status: Status,
    /// A human-readable detail line.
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
}

impl CollisionReport {
    /// Every verdict: member pairs, then panel nuts.
    fn statuses(&self) -> impl Iterator<Item = Status> + '_ {
        self.pairs
            .iter()
            .map(|p| p.status)
            .chain(self.nuts.iter().map(|n| n.status))
    }

    /// Whether any pair is a confident collision FAIL. The CLI exits nonzero iff
    /// this holds (an indeterminate pair is a soft fail, like M2).
    pub fn has_collision(&self) -> bool {
        self.statuses().any(|s| s == Status::Fail)
    }

    /// How many pairs could not be confidently decided (backend error /
    /// near-boundary).
    pub fn indeterminate(&self) -> usize {
        self.statuses().filter(|s| *s == Status::Indeterminate).count()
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
/// Lowers `design` ONCE with [`lower_with_placements`] (which applies the solved
/// transforms in M4), then for every pair of distinct sub-parts measures the common
/// volume of their placed handles and decides PASS / FAIL / INDETERMINATE against
/// the [`PRESS_FIT_ALLOWANCE`] (with the [`NEAR_BOUNDARY_EPSILON`] determinism
/// band). A pair whose geometry could not be built or measured is `Indeterminate`,
/// never a silent pass. Generic over any [`GeometryBackend`].
pub fn check_collisions(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> CollisionReport {
    // Build the assembly once, capturing each member's placed handle.
    let placements = match lower_with_placements(design, backend) {
        Ok((_root, placements)) => placements,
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
            return CollisionReport { pairs, nuts };
        }
    };

    let n = graph.parts.len();
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            // A pair directly mated by a COAXIAL connector (shaft seated INTO a bore)
            // legitimately overlaps — that overlap IS the intended seat, not a
            // collision. We mark such pairs so the decision treats overlap as an
            // intended fit, never a false interference. Only coaxial seats overlap by
            // design: bolted/face-mate joints are placed flush (a +Z stack offset) and
            // a gear mesh's parts should be TANGENT, so a gear pair that overlaps
            // (colliding_gears) is still a real collision.
            let seated = coaxially_mated(design, graph, i, j);
            pairs.push(measure_pair(graph, &placements, i, j, seated, backend));
        }
    }
    let nuts = check_panel_nuts(design, graph, &placements, backend);
    CollisionReport { pairs, nuts }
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
fn check_panel_nuts(
    design: &Design,
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    backend: &mut impl GeometryBackend,
) -> Vec<NutCollision> {
    let sites = crate::assembly_export::panel_nut_sites(design, graph);
    if sites.is_empty() {
        return Vec::new();
    }
    let solved = crate::assembly::solve(design, graph);
    let mut out = Vec::new();
    for site in &sites {
        let placed =
            crate::assembly_export::place_panel_nut(design, graph, &solved, site, backend);
        for member in 0..graph.parts.len() {
            if member == site.part {
                continue;
            }
            let row = |measured: Option<f64>, status: Status, detail: String| NutCollision {
                connector: site.connector,
                part: site.part,
                member,
                measured,
                status,
                detail,
            };
            let nut = match &placed {
                Ok(h) => *h,
                Err(why) => {
                    out.push(row(
                        None,
                        Status::Indeterminate,
                        format!("the panel nut could not be placed: {why}; left indeterminate"),
                    ));
                    continue;
                }
            };
            let Some(hm) = placement_of(placements, graph.parts[member].shape) else {
                out.push(row(
                    None,
                    Status::Indeterminate,
                    "could not resolve the member to built geometry; left indeterminate"
                        .to_string(),
                ));
                continue;
            };
            match backend.common_volume(nut, hm) {
                Ok(v) => {
                    let status = decide(v);
                    out.push(row(Some(v), status, detail_line(status, v)));
                }
                Err(e) => out.push(row(
                    None,
                    Status::Indeterminate,
                    format!(
                        "could not measure common volume: {}; left indeterminate, not silently \
                         passed",
                        e.message
                    ),
                )),
            }
        }
    }
    out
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

/// Whether members `i` and `j` are directly joined by a [`ConnectorKind::Coaxial`]
/// connector — an intended shaft-in-bore SEAT whose solids overlap by design.
/// Deterministic scan over the edge list (never a `HashMap`).
fn coaxially_mated(design: &Design, graph: &AssemblyGraph, i: usize, j: usize) -> bool {
    graph.edges.iter().any(|e| {
        let endpoints = (e.a == i && e.b == j) || (e.a == j && e.b == i);
        endpoints
            && design
                .connectors
                .get(e.connector)
                .map(|c| c.kind == crate::ir::ConnectorKind::Coaxial)
                .unwrap_or(false)
    })
}

/// Measure and decide one pair `(i, j)`. `seated` is `true` when the two members are
/// directly coaxially mated (an intended shaft-in-bore seat) so an overlap is the
/// intended fit, not a collision.
fn measure_pair(
    graph: &AssemblyGraph,
    placements: &crate::geom::Placements,
    i: usize,
    j: usize,
    seated: bool,
    backend: &mut impl GeometryBackend,
) -> PairCollision {
    let shape_i = graph.parts[i].shape;
    let shape_j = graph.parts[j].shape;
    let (Some(hi), Some(hj)) = (
        placement_of(placements, shape_i),
        placement_of(placements, shape_j),
    ) else {
        return PairCollision {
            a: i,
            b: j,
            measured: None,
            status: Status::Indeterminate,
            detail:
                "could not resolve a sub-part to built geometry; left indeterminate"
                    .to_string(),
        };
    };
    match backend.common_volume(hi, hj) {
        Ok(v) => {
            // A coaxially-seated pair's overlap is the intended seat: report PASS
            // (intended contact) rather than a false interference, no matter the
            // measured volume. Every other pair decides against the allowance.
            if seated {
                return PairCollision {
                    a: i,
                    b: j,
                    measured: Some(v),
                    status: Status::Pass,
                    detail: format!(
                        "common volume {}mm³ is the intended coaxial seat (shaft-in-bore); \
                         not a collision",
                        crate::ir::format_value(round6(v))
                    ),
                };
            }
            let status = decide(v);
            let detail = detail_line(status, v);
            PairCollision {
                a: i,
                b: j,
                measured: Some(v),
                status,
                detail,
            }
        }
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
fn detail_line(status: Status, measured: f64) -> String {
    let m = crate::ir::format_value(round6(measured));
    let a = crate::ir::format_value(PRESS_FIT_ALLOWANCE);
    match status {
        Status::Pass => format!(
            "common volume {m}mm³ within the intended allowance ({a}mm³): no collision"
        ),
        Status::Fail => format!(
            "common volume {m}mm³ exceeds the intended allowance ({a}mm³): parts collide"
        ),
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

    /// A StubBackend wrapper that scripts `common_volume` so the collision DECISION
    /// logic can be exercised without OCCT (lowering + placement bookkeeping run as
    /// the real path; only the measurement is scripted).
    struct FakeBackend {
        inner: StubBackend,
        common_volume: f64,
    }
    impl FakeBackend {
        fn with_common_volume(v: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                common_volume: v,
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
        assert!(!report.has_collision(), "indeterminate is a soft, not hard, fail");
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
        assert_eq!(report.pairs.len(), 1, "one pair for the two press-fit members");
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
}
