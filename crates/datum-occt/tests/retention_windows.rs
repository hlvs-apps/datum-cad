//! The retention sweeps' CLEAR WINDOWS against real OCCT geometry: a candidate the collision
//! meshes cannot judge (it has no mesh) is cleared over whole stretches of a sweep by one
//! separation each instead of one boolean per sample (`retention::ClearWindow`).
//!
//! The window path must decide exactly what the per-sample booleans decide: the same claims,
//! verdicts, blockers and details. Each design is proven three times: by a kernel that refuses
//! the meshes of the tall members — once as is (windows; a meshed pair proven apart at rest
//! needs no boolean either), once with `separation` refused too, so that every sample of a
//! meshless candidate falls back to its boolean — and by a kernel with no meshes at all (every
//! sample and every at-rest overlap a boolean: the direct path). The reports must be equal.
//! The proofs run on fresh threads: the retention memo is per thread.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::discharge::Status;
use datum_core::geom::{ArenaMark, BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use datum_core::retention::{prove_retention, RetentionReport};
use datum_occt::OcctBackend;

/// The OCCT kernel with no collision mesh for a member reaching above `mesh_below` (mm), and
/// `separation` refused when `refuse_separation`; it counts the separations and booleans asked.
struct Scripted {
    inner: OcctBackend,
    mesh_below: f64,
    refuse_separation: bool,
    separations: usize,
    booleans: usize,
}

impl GeometryBackend for Scripted {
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
    fn fuse_many(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.fuse_many(parts)
    }
    fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.inner.intersect(a, b)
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
    fn rotate_z(&mut self, h: Handle, angle: f64) -> GeometryResult<Handle> {
        self.inner.rotate_z(h, angle)
    }
    fn locate(
        &mut self,
        h: Handle,
        axis: [f64; 3],
        angle: f64,
        trans: [f64; 3],
    ) -> GeometryResult<Handle> {
        self.inner.locate(h, axis, angle, trans)
    }
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        self.inner.compound(parts)
    }
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.distance(a, b)
    }
    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.separations += 1;
        if self.refuse_separation {
            return Err(GeometryError::new("scripted: no separation"));
        }
        self.inner.separation(a, b)
    }
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.booleans += 1;
        self.inner.common_volume(a, b)
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.inner.volume(h)
    }
    fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
        self.inner.bounding_extent(h, dx, dy, dz)
    }
    fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.inner.measure_bbox(h)
    }
    fn ray_hits(&mut self, h: Handle, rays: &[[f64; 6]]) -> GeometryResult<Vec<Vec<f64>>> {
        self.inner.ray_hits(h, rays)
    }
    fn collision_mesh(&mut self, h: Handle) -> Option<datum_core::collide::MeshInstance> {
        let tall = self
            .inner
            .measure_bbox(h)
            .map_or(true, |b| b.max[2] > self.mesh_below);
        if tall {
            return None;
        }
        self.inner.collision_mesh(h)
    }
    fn arena_mark(&self) -> ArenaMark {
        self.inner.arena_mark()
    }
    fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
        self.inner.arena_truncate(mark)
    }
    fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
        self.inner.write_step(h, p)
    }
    fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
        self.inner.write_stl(h, p, d)
    }
}

/// Prove `src`'s retention on a fresh thread with the meshes of members reaching above
/// `mesh_below` refused (and every separation, when `refuse_separation`): the report and the
/// separations and booleans asked.
fn prove(
    src: &'static str,
    mesh_below: f64,
    refuse_separation: bool,
) -> (RetentionReport, usize, usize) {
    std::thread::spawn(move || {
        let compiled = datum_core::pipeline::compile(src);
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let design = compiled.design.expect("compiles");
        let graph = build_graph(&design);
        let solved = solve(&design, &graph);
        let loose = loose_parts(&design, &graph, &solved);
        let mut backend = Scripted {
            inner: OcctBackend::new(),
            mesh_below,
            refuse_separation,
            separations: 0,
            booleans: 0,
        };
        let report = prove_retention(&design, &graph, &solved, &loose, &mut backend);
        (report, backend.separations, backend.booleans)
    })
    .join()
    .expect("the proof thread")
}

/// A link turning on a 10 mm pin of the base, a cap glued on the link, and a roof of the base
/// 8 mm above the cap: slid up, the link's cluster (link + cap, two pieces) meets the roof while
/// the link is still on its pin; slid down, it stands on the plate. The base reaches above
/// 25 mm (the roof): it has no mesh, so every sample against it is the kernel's.
const LINK_UNDER_A_ROOF: &str = r#"
struct Axle { d: Length }
struct Bond { w: Length }
fn main() {
    process fdm;
    let pin = move(cylinder(7mm, 10mm, datum_z()), 20mm, 20mm, 10mm);
    let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 30mm);
    let post = move(box(6mm, 40mm, 20mm), 54mm, 0mm, 10mm);
    let base = fuse(box(60mm, 40mm, 10mm), pin, post, roof);
    let axle = move(cylinder(7mm, 10mm, datum_z()), 20mm, 20mm, 10mm);
    let bore = cylinder(7.4mm, 8mm, datum_z());
    let link = cut(move(box(34mm, 10mm, 8mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(base.pin, Axle { d: 7mm }, axle), provide(link.bore, Axle { d: 7.4mm }, bore));
    provide(link.top, Bond { w: 8mm }, move(box(1mm, 1mm, 1mm), 16mm, -4mm, 8mm));
    let cap = box(8mm, 8mm, 4mm);
    provide(cap.bottom, Bond { w: 8mm }, box(1mm, 1mm, 1mm));
    glue(link.top, cap.bottom);
    let demo = assembly(base, link, cap);
    emit demo;
}
"#;

/// A disc in the square pocket of a tray, a bridge glued on the tray 3 mm above the disc and a
/// tower beside it: lifted, the disc runs into the bridge. The bridge and the tower reach above
/// 12 mm: they have no mesh. A post glued in a corner of the pocket stands inside the disc's box
/// but 2.5 mm from it: its at-rest overlap is decided on the meshes.
const DISC_UNDER_A_BRIDGE: &str = r#"
struct Seat { d: Length }
struct Bond { w: Length }
fn main() {
    process fdm;
    let pocket = move(cylinder(20mm, 10mm, datum_z()), 25mm, 20mm, 7mm);
    let tray = cut(box(50mm, 40mm, 10mm), move(box(20mm, 20mm, 10mm), 15mm, 10mm, 7mm));
    provide(tray.pocket, Seat { d: 20mm }, pocket);
    let disc = cylinder(19mm, 2mm, datum_z());
    provide(disc.seat, Seat { d: 20mm }, disc);
    nest(tray.pocket, disc.seat);
    provide(tray.left, Bond { w: 4mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm));
    let bridge = fuse(box(4mm, 40mm, 2mm), move(box(50mm, 40mm, 2mm), 0mm, 0mm, 2mm));
    provide(bridge.foot, Bond { w: 4mm }, box(1mm, 1mm, 1mm));
    glue(tray.left, bridge.foot);
    provide(tray.right, Bond { w: 4mm }, move(box(1mm, 1mm, 1mm), 46mm, 0mm, 10mm));
    let tower = move(box(4mm, 40mm, 40mm), 0mm, 0mm, 0mm);
    provide(tower.foot, Bond { w: 4mm }, box(1mm, 1mm, 1mm));
    glue(tray.right, tower.foot);
    provide(tray.corner, Bond { w: 1mm }, move(box(1mm, 1mm, 1mm), 33.5mm, 28.5mm, 7mm));
    let post = box(1mm, 1mm, 2mm);
    provide(post.foot, Bond { w: 1mm }, box(1mm, 1mm, 1mm));
    glue(tray.corner, post.foot);
    let demo = assembly(tray, disc, bridge, tower, post);
    emit demo;
}
"#;

/// Prove `src` in the three ways of the module docs and assert one report: it, with the
/// separations and booleans of the windowed proof and the booleans of the direct one.
fn prove_three(src: &'static str, mesh_below: f64) -> (RetentionReport, usize, usize, usize) {
    let (windows, seps, booleans) = prove(src, mesh_below, false);
    let (per_sample, _, per_sample_booleans) = prove(src, mesh_below, true);
    let (kernel, _, kernel_booleans) = prove(src, f64::NEG_INFINITY, false);
    assert_eq!(
        windows, per_sample,
        "the clear windows decide what the per-sample booleans decide"
    );
    assert_eq!(
        windows, kernel,
        "the meshes and windows decide what the kernel decides"
    );
    assert!(
        booleans < per_sample_booleans && per_sample_booleans <= kernel_booleans,
        "windows and meshes replace booleans: {booleans} < {per_sample_booleans} <= {kernel_booleans}"
    );
    (windows, seps, booleans, kernel_booleans)
}

// Value: protects=a sweep sample against a candidate without a collision mesh is decided by a
// proven clear window exactly as by its own boolean (the link's cluster of two pieces against
// the meshless base: its stop on the roof, met while it is on its pin, and on the plate);
// fails_when=a window reaches past the separation it was measured with (the roof hit is missed or
// met later), or a piece that only reaches the candidate later in the sweep is left out of the
// window's body; why_new=the windows are new; seam=none; no_claim=the speed of either path
// (counted, not timed)
#[test]
fn a_clear_window_decides_what_the_per_sample_booleans_decide_for_a_moving_cluster() {
    let (windows, seps, _, _) = prove_three(LINK_UNDER_A_ROOF, 25.0);
    let axial: Vec<_> = windows
        .results
        .iter()
        .filter(|r| r.claim.kind == datum_core::assembly::ClaimKind::Axial)
        .collect();
    assert_eq!(axial.len(), 2, "{windows:#?}");
    assert!(
        axial
            .iter()
            .all(|r| r.status == Status::Pass && r.detail == "stopped by part #0"),
        "{windows:#?}"
    );
    assert!(seps > 0, "the meshless base is windowed");
}

// Value: protects=a LIFT sweep (one moving body) past meshless candidates is decided by clear
// windows exactly as by the booleans, and a meshed pair proven apart at rest needs no boolean:
// the disc stopped by the near bridge, the corner post (inside its box) never in its way;
// fails_when=a window clears the sample at which the disc meets the bridge, or the post's
// at-rest meshes read as apart when they are not; why_new=the windows and the at-rest mesh test
// are new; seam=none; no_claim=the speed of either path
#[test]
fn a_clear_window_decides_what_the_per_sample_booleans_decide_for_a_lift() {
    let (windows, seps, _, _) = prove_three(DISC_UNDER_A_BRIDGE, 12.0);
    let lift: Vec<_> = windows
        .results
        .iter()
        .filter(|r| r.claim.kind == datum_core::assembly::ClaimKind::Lift)
        .collect();
    assert_eq!(lift.len(), 1, "{windows:#?}");
    assert_eq!(lift[0].status, Status::Pass, "{windows:#?}");
    assert_eq!(lift[0].blockers, vec![2], "{windows:#?}");
    assert!(seps > 0, "the meshless bridge is windowed");
}
