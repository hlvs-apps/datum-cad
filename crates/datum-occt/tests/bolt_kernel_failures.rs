//! A bolt without a place of its own, and a kernel that fails at one thing it is asked: what could not
//! be measured is never left out.

use datum_core::assembly::{build_graph, solve};
use datum_core::geom::display::PlacedMesh;
use datum_core::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// The OCCT kernel, which fails at the call number `at` of those that measure or cut, and which makes no collision mesh
/// of what is so wide (mm) along X.
struct Failing {
    inner: OcctBackend,
    at: usize,
    asked: usize,
    no_mesh: [f64; 2],
}

impl Failing {
    fn ask(&mut self) -> GeometryResult<&mut OcctBackend> {
        self.asked += 1;
        if self.asked == self.at {
            return Err(GeometryError::new("scripted: the kernel fails"));
        }
        Ok(&mut self.inner)
    }
}

impl GeometryBackend for Failing {
    fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ask()?.intersect(a, b)
    }
    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ask()?.volume(h)
    }
    fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.ask()?.measure_bbox(h)
    }
    fn measure_bbox_tight(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.ask()?.measure_bbox_tight(h)
    }
    fn ray_hits(&mut self, h: Handle, rays: &[[f64; 6]]) -> GeometryResult<Vec<Vec<f64>>> {
        self.ask()?.ray_hits(h, rays)
    }
    fn has_open_surface(&mut self, h: Handle) -> GeometryResult<bool> {
        self.ask()?.has_open_surface(h)
    }
    fn display_meshes(
        &mut self,
        parts: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
    ) -> Vec<GeometryResult<PlacedMesh>> {
        match self.ask() {
            Ok(inner) => inner.display_meshes(parts, deflection),
            Err(e) => parts.iter().map(|_| Err(e.clone())).collect(),
        }
    }
    fn mesh_triangles(&mut self, h: Handle) -> GeometryResult<Vec<[[f64; 3]; 3]>> {
        self.inner.mesh_triangles(h)
    }
    fn collision_mesh(&mut self, h: Handle) -> Option<datum_core::collide::MeshInstance> {
        let wide = self.inner.measure_bbox(h).ok()?;
        let wide = wide.max[0] - wide.min[0];
        let [from, to] = self.no_mesh;
        (!(from..to).contains(&wide)).then(|| self.inner.collision_mesh(h))?
    }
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
    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.separation(a, b)
    }
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.inner.common_volume(a, b)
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

// Value: protects=whatever the kernel fails at, a bolt that is long enough at one of its two holes and not at
// the other is never ordered: a hole that could not be measured is not left out; fails_when=an error at one
// line is taken for "no place there"; why_new=a line beside a part is no place, and an error looks alike;
// seam=the kernel's answers; no_claim=none
//
// Nor is it told as something else: that an STL, or too many holes, left some of them open.
#[test]
fn a_hole_the_kernel_fails_at_is_never_left_out() {
    // (The second lid has a skirt round the base: which part is the upper one is measured, too.)
    let cap = "fuse(move(box(98mm, 38mm, 24mm), -29mm, -19mm, -20mm), over)";
    let room = "move(box(92mm, 32mm, 21mm), -26mm, -16mm, -21mm)";
    for (lid, more) in [("over", ""), (cap, room)] {
        let more = if more.is_empty() {
            String::new()
        } else {
            format!(", {more}")
        };
        never_left_out(lid, &more);
    }
}

fn never_left_out(over: &str, more: &str) {
    let source = "struct Hole { d: Length }
fn main() { process fdm; emit it(); }
fn bar(d: Length, x: Length, from: Length, to: Length) -> Solid {
    return move(cylinder(d, to - from, datum_z()), x, 0mm, from);
}
fn it() -> Part {
    let plate = move(box(90mm, 30mm, 20mm), -25mm, -15mm, -20mm);
    let threads = fuse(bar(2.5mm, -12mm, -16mm, 1mm), bar(2.5mm, 12mm, -16mm, 1mm));
    let base = cut(plate, fuse(threads, bar(8mm, 12mm, -8mm, 1mm), bar(3mm, 50mm, -16mm, 1mm)));
    let over = move(box(50mm, 30mm, 4mm), -25mm, -15mm, 0mm);
    let lid = cut(OVER, fuse(bar(3.4mm, -12mm, -1mm, 5mm), bar(3.4mm, 12mm, -1mm, 5mm)MORE));
    bolt(provide(base.h, Hole { d: 3mm }), provide(lid.h, Hole { d: 3mm }), cap_screw(M3, 12));
    return assembly(base, lid);
}
";
    let source = source.replace("OVER", over).replace("MORE", more);
    let why = undecided_whatever_fails(&source);
    assert!(why.contains("and not at another"), "{why}");
}

// Value: protects=a bolt between a plate and a disc with a bore each, wider than its head in the lower one, stays
// undecided whatever the kernel fails at; fails_when=what the design says of the heights of such plain parts is
// taken for an answer when their holes cannot be measured (ORDERED for a bolt that hangs in the bore); why_new=the
// parts of the other test are made with `cut`; seam=the kernel's answers; no_claim=none
#[test]
fn a_wide_bore_in_a_plain_part_is_never_left_out() {
    undecided_whatever_fails(
        "struct Hole { d: Length }
fn main() { process fdm; emit it(); }
fn it() -> Part {
    let base = bore_hole(cylinder(40mm, 20mm, datum_z()), 12mm, datum_z());
    let lid = bore_hole(cylinder(40mm, 5mm, datum_z()), 3.4mm, datum_z());
    bolt(provide(base.h, Hole { d: 3mm }), provide(lid.h, Hole { d: 3mm }), cap_screw(M3, 12));
    return assembly(base, lid);
}
",
    );
}

/// The order of `source` with a kernel that is [`Failing`] so, and how often that was asked.
fn order_with(source: &str, at: usize, no_mesh: [f64; 2]) -> (OrderOutcome, String, usize) {
    let r = compile(source);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.expect("an IR");
    let g = build_graph(&d);
    let mut b = Failing {
        inner: OcctBackend::new(),
        at,
        asked: 0,
        no_mesh,
    };
    let order = solve_order(&d, &g, &solve(&d, &g), &mut b);
    (order.outcome, order.detail, b.asked)
}

// Value: protects=where the kernel makes no triangles of the piece round a bolt, the ones of the whole part are read as
// those of a solid: a thread that is a hundredth inside the width that counts is there as well; and a part of which
// there are none that are known to be close to its faces is nobody's to judge; fails_when=they are read like an STL's,
// whose round walls stand a little inside (the thread farther down is gone, and the bolt that ends over it held by a nut),
// or the triangles of the display stand in for them; why_new=no design is known where the kernel fails at that and it
// matters; seam=the kernel's answers; no_claim=which pieces it fails at
#[test]
fn a_part_the_kernel_makes_no_triangles_of_is_read_as_what_it_is() {
    let source = |deep: f64| {
        format!(
            "struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
fn it() -> Part {{
    let open = move(cylinder(3.4mm, 9mm, datum_z()), 0mm, 0mm, -{deep}mm);
    let narrow = move(box(3.04mm, 3.04mm, 19mm), -1.52mm, -1.52mm, -18mm);
    let base = cut(move(box(60mm, 60mm, 25mm), -30mm, -30mm, -25mm), fuse(open, narrow));
    let lid = cut(move(box(60mm, 60mm, 4mm), -30mm, -30mm, 0mm), move(cylinder(3.4mm, 6mm, datum_z()), 0mm, 0mm, -1mm));
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, 8));
    return assembly(base, lid);
}}
"
        )
    };
    // The tip is 4 mm down, the narrow hole begins 8 mm down, or 3.
    let (none, pieces, wholes) = ([0.0; 2], [0.0, 10.0], [50.0, 70.0]);
    for no_mesh in [none, pieces] {
        let (found, why, _) = order_with(&source(8.0), 0, no_mesh);
        assert_eq!(found, OrderOutcome::Indeterminate, "{no_mesh:?}: {why}");
        assert!(why.contains("4 mm before the one of its width"), "{why}");
        let (found, why, _) = order_with(&source(3.0), 0, no_mesh);
        assert_eq!(found, OrderOutcome::Ordered, "{no_mesh:?}: {why}");
    }
    let (found, why, _) = order_with(&source(3.0), 0, wholes);
    assert_eq!(found, OrderOutcome::Indeterminate, "{why}");
    assert!(why.contains("could not be read closely enough"), "{why}");
}

/// Holds the order of `source` to be undecided, and never found when one thing fails. Returns why it is.
fn undecided_whatever_fails(source: &str) -> String {
    let outcome = |at: usize| order_with(source, at, [0.0; 2]);
    let (found, why, asked) = outcome(0);
    assert_eq!(found, OrderOutcome::Indeterminate, "{why}");
    let next = std::sync::atomic::AtomicUsize::new(1);
    std::thread::scope(|scope| {
        for _ in 0..8 {
            scope.spawn(|| loop {
                let at = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if at > asked {
                    return;
                }
                let (found, why, _) = outcome(at);
                assert_ne!(found, OrderOutcome::Ordered, "call {at} of {asked}: {why}");
                assert!(
                    !why.contains("not every hole"),
                    "call {at} of {asked}: {why}"
                );
            });
        }
    });
    why
}
