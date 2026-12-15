//! Face origins (`datum_core::geom::face_origins`) against the real kernel: a click on a bore
//! must name the bore.
//!
//! - THE CENSUS: one fixture per construction kind, with the maker of every face of it. The
//!   table is an exhaustive `match`, so a new kind does not compile until it has a fixture.
//! - The same origins however a shape came about: built, copied by the memo, read from the
//!   cache (in this process or the next), lowered by a worker, moved.
//! - What is not known is said to be approximate, never guessed and never missing.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use datum_core::assembly::Transform;
use datum_core::assembly_export::plan_deliverable;
use datum_core::geom::origin::{FaceOrigin, OriginStep};
use datum_core::geom::parallel::jobs_adopted;
use datum_core::geom::{
    face_origins, lower_shape_to, lower_with_placements, member_transforms, BrepDesc, BrepFrame,
    BrepSurface, GeometryBackend, Handle, GEOM_CACHE_MIN_BUILD,
};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::joint::scoped_design;
use datum_core::pipeline::{compile, compile_path};
use datum_core::placement::{self, Xform};
use datum_occt::OcctBackend;

/// What a fixture shows about its kind.
enum Expect {
    /// Every face of the last shape of the kind: how many, on which surface, made by whom.
    /// `a > b` is a path, `b#2` copy 2 of `b`, a leading `~` approximate.
    Faces(&'static [(usize, &'static str, &'static str)]),
    /// The kind has no geometry, for this reason.
    NoGeometry(&'static str),
}

struct Fixture {
    /// The statements of `fn main`.
    body: &'static str,
    /// Supplied geometry (examples/vendor) the body names, as `import_…` items.
    items: &'static str,
    expect: Expect,
}

macro_rules! census {
    ($($pattern:pat => $name:ident, $items:expr, $body:expr, $expect:expr;)*) => {
        /// The kind's name in an expected path.
        fn name(kind: &ShapeKind) -> &'static str {
            match kind { $($pattern => stringify!($name)),* }
        }
        fn fixtures() -> Vec<(&'static str, Fixture)> {
            vec![$((stringify!($name), Fixture { items: $items, body: $body, expect: $expect })),*]
        }
    };
}

use Expect::{Faces, NoGeometry};

const NONE: &str = "";

census! {
    ShapeKind::Axis => axis, NONE,
        "emit cylinder(4mm, 10mm, datum_z());",
        NoGeometry("a construction datum");
    ShapeKind::Opaque => opaque, NONE,
        "emit box(1mm, 1mm, 1mm);",
        NoGeometry("no kernel lowering: building one is an error");
    ShapeKind::Cylinder { .. } => cylinder, NONE,
        "emit cylinder(4mm, 10mm, datum_z());",
        Faces(&[(1, "Cylinder", "cylinder"), (2, "Plane", "cylinder")]);
    ShapeKind::Cone { .. } => cone, NONE,
        "emit cone(8mm, 4mm, 3mm, datum_z());",
        Faces(&[(1, "Cone", "cone"), (2, "Plane", "cone")]);
    ShapeKind::Box { .. } => box_, NONE,
        "emit box(10mm, 20mm, 30mm);",
        Faces(&[(6, "Plane", "box_")]);
    ShapeKind::Sphere { .. } => sphere, NONE,
        "emit sphere(10mm);",
        Faces(&[(1, "Sphere", "sphere")]);
    ShapeKind::Revolve { .. } => revolve, NONE,
        "emit revolve(20mm, 6mm, 90deg, datum_z());",
        Faces(&[(1, "Cylinder", "revolve"), (4, "Plane", "revolve")]);
    ShapeKind::RevolveProfile { .. } => revolve_profile, NONE,
        "emit revolve(circle_profile(8mm), 360deg, 20mm);",
        Faces(&[(2, "Torus", "revolve_profile")]);
    ShapeKind::Extrude { .. } => extrude, NONE,
        "emit extrude(rounded_rect_profile(40mm, 20mm, 5mm), 8mm, datum_z());",
        Faces(&[(4, "Cylinder", "extrude"), (6, "Plane", "extrude")]);
    ShapeKind::Sweep { .. } => sweep, NONE,
        "emit sweep(circle_profile(10mm), arc_path(30mm, 90deg));",
        Faces(&[(2, "Plane", "sweep"), (2, "Torus", "sweep")]);
    ShapeKind::SweepSections { .. } => sweep_sections, NONE,
        "emit sweep_sections([circle_profile(6mm), circle_profile(12mm)], arc_path(30mm, \
         90deg));",
        Faces(&[(2, "BSpline", "sweep_sections"), (2, "Plane", "sweep_sections")]);
    ShapeKind::Loft { .. } => loft, NONE,
        "emit loft([rect_profile(40mm, 20mm), rect_profile(20mm, 10mm)], 30mm, datum_z());",
        Faces(&[(4, "BSpline", "loft"), (2, "Plane", "loft")]);
    ShapeKind::PlacedLoft { .. } => placed_loft, NONE,
        "emit loft_sections([(rect_profile(40mm, 20mm), (0mm, 0mm, 0mm), (0deg, 0deg, 0deg)), \
         (rect_profile(20mm, 10mm), (0mm, 0mm, 30mm), (0deg, 0deg, 0deg))]);",
        Faces(&[(4, "BSpline", "placed_loft"), (2, "Plane", "placed_loft")]);
    ShapeKind::Gear { .. } => gear, NONE,
        "emit spur_gear(2mm, 12, 20deg, 6mm);",
        Faces(&[(446, "Plane", "gear")]);
    ShapeKind::SurfacePatch { .. } => surface_patch, NONE,
        "emit \
         thicken(surface_patch([[(0mm,0mm,0mm),(10mm,0mm,0mm)],[(0mm,8mm,0mm),(10mm,8mm,2mm)]]), \
         2mm);",
        Faces(&[(1, "BSpline", "surface_patch")]);
    ShapeKind::TrimSurface { .. } => trim_surface, NONE,
        "emit \
         thicken(trim_surface(surface_patch([[(0mm,0mm,0mm),(10mm,0mm,0mm)],[(0mm,8mm,0mm),(10mm,8mm,2mm)]]), \
         0.25, 0.75, 0, 1), 2mm);",
        Faces(&[(1, "BSpline", "trim_surface > surface_patch")]);
    ShapeKind::Thicken { .. } => thicken, NONE,
        "emit \
         thicken(surface_patch([[(0mm,0mm,0mm),(10mm,0mm,0mm)],[(0mm,8mm,0mm),(10mm,8mm,2mm)]]), \
         2mm);",
        Faces(&[(4, "BSpline", "thicken"), (1, "BSpline", "thicken > surface_patch"),
                (1, "Offset", "thicken")]);
    ShapeKind::Stitch => stitch, NONE,
        "let o = (0mm, 0mm, 0mm); let x = (10mm, 0mm, 0mm); let y = (0mm, 8mm, 0mm); let xy = \
         (10mm, 8mm, 0mm); let z = (0mm, 0mm, 6mm); let xz = (10mm, 0mm, 6mm); let yz = (0mm, \
         8mm, 6mm); let xyz = (10mm, 8mm, 6mm); emit stitch([surface_patch([[o, x], [y, xy]]), \
         surface_patch([[z, xz], [yz, xyz]]), surface_patch([[o, x], [z, xz]]), \
         surface_patch([[y, xy], [yz, xyz]]), surface_patch([[o, y], [z, yz]]), \
         surface_patch([[x, xy], [xz, xyz]])]);",
        Faces(&[(6, "BSpline", "stitch > surface_patch")]);
    ShapeKind::Translate { .. } => move_, NONE,
        "emit move(box(10mm, 20mm, 30mm), 1mm, 2mm, 3mm);",
        Faces(&[(6, "Plane", "move_ > box_")]);
    ShapeKind::Rotate { .. } => rotate, NONE,
        "emit rotate(box(10mm, 20mm, 30mm), 1, 0, 0, 30deg);",
        Faces(&[(6, "Plane", "rotate > box_")]);
    ShapeKind::Mirror { .. } => mirror, NONE,
        "emit mirror(move(cone(8mm, 4mm, 3mm, datum_z()), 9mm, 0mm, 0mm), 1, 0, 0);",
        Faces(&[(1, "Cone", "mirror > move_ > cone"), (2, "Plane", "mirror > move_ > cone")]);
    ShapeKind::BoreHole { .. } => bore_hole, NONE,
        "emit bore_hole(cylinder(20mm, 10mm, datum_z()), 8mm, datum_z());",
        Faces(&[(1, "Cylinder", "bore_hole"), (1, "Cylinder", "bore_hole > cylinder"),
                (2, "Plane", "bore_hole > cylinder")]);
    ShapeKind::Cut => cut, NONE,
        "emit cut(box(40mm, 20mm, 5mm), move(cylinder(6mm, 20mm, datum_z()), 10mm, 10mm, \
         -5mm));",
        Faces(&[(1, "Cylinder", "cut > move_ > cylinder"), (6, "Plane", "cut > box_")]);
    ShapeKind::CutOpt => cut_opt, NONE,
        "emit cut_opt(box(40mm, 20mm, 5mm), move(cylinder(6mm, 20mm, datum_z()), 10mm, 10mm, \
         -5mm));",
        Faces(&[(1, "Cylinder", "cut_opt > move_ > cylinder"), (6, "Plane", "cut_opt > box_")]);
    ShapeKind::Intersect => intersect, NONE,
        "emit intersect(box(40mm, 20mm, 5mm), move(cylinder(16mm, 20mm, datum_z()), 10mm, 10mm, \
         -5mm));",
        Faces(&[(1, "Cylinder", "intersect > move_ > cylinder"), (2, "Plane", "intersect > box_")]);
    ShapeKind::Fuse => fuse, NONE,
        "emit fuse(box(40mm, 20mm, 5mm), move(box(10mm, 20mm, 5mm), 35mm, 0mm, 0mm), \
         move(cylinder(6mm, 20mm, datum_z()), 10mm, 10mm, 2mm));",
        Faces(&[(1, "Cylinder", "fuse > move_ > cylinder"), (9, "Plane", "fuse > box_"),
                (5, "Plane", "fuse > move_ > box_"), (1, "Plane", "fuse > move_ > cylinder")]);
    ShapeKind::Union => union, NONE,
        "emit union(box(4mm, 2mm, 5mm), move(cylinder(6mm, 20mm, datum_z()), 10mm, 10mm, 2mm));",
        Faces(&[(1, "Cylinder", "union > move_ > cylinder"), (6, "Plane", "union > box_"),
                (2, "Plane", "union > move_ > cylinder")]);
    ShapeKind::LinearPattern { .. } => linear_pattern, NONE,
        "emit linear_pattern(cylinder(6mm, 5mm, datum_z()), 3, 10mm, datum_z());",
        Faces(&[(1, "Cylinder", "linear_pattern > cylinder#0"),
                (1, "Cylinder", "linear_pattern > cylinder#1"),
                (1, "Cylinder", "linear_pattern > cylinder#2"),
                (2, "Plane", "linear_pattern > cylinder#0"),
                (2, "Plane", "linear_pattern > cylinder#1"),
                (2, "Plane", "linear_pattern > cylinder#2")]);
    ShapeKind::CircularPattern { .. } => circular_pattern, NONE,
        "emit circular_pattern(cylinder(6mm, 5mm, datum_z()), 3, 20mm, datum_z());",
        Faces(&[(1, "Cylinder", "circular_pattern > cylinder#0"),
                (1, "Cylinder", "circular_pattern > cylinder#1"),
                (1, "Cylinder", "circular_pattern > cylinder#2"),
                (2, "Plane", "circular_pattern > cylinder#0"),
                (2, "Plane", "circular_pattern > cylinder#1"),
                (2, "Plane", "circular_pattern > cylinder#2")]);
    ShapeKind::Fillet { .. } => fillet, NONE,
        "emit fillet(box(50mm, 30mm, 20mm), 4mm);",
        Faces(&[(12, "Cylinder", "fillet"), (6, "Plane", "fillet > box_"), (8, "Sphere", "fillet")]);
    ShapeKind::Chamfer { .. } => chamfer, NONE,
        "emit chamfer(box(50mm, 30mm, 20mm), 4mm);",
        Faces(&[(20, "Plane", "chamfer"), (6, "Plane", "chamfer > box_")]);
    ShapeKind::FilletEdges { .. } => fillet_edges, NONE,
        "let b = box(50mm, 30mm, 20mm); emit fillet_edges(b.edge_vertical, 5mm);",
        Faces(&[(4, "Cylinder", "fillet_edges"), (6, "Plane", "fillet_edges > box_")]);
    ShapeKind::ChamferEdges { .. } => chamfer_edges, NONE,
        "let b = box(50mm, 30mm, 20mm); emit chamfer_edges(b.edge_top, 2mm);",
        Faces(&[(4, "Plane", "chamfer_edges"), (6, "Plane", "chamfer_edges > box_")]);
    ShapeKind::FilletIn { .. } => fillet_in, NONE,
        "emit fillet_in(box(50mm, 30mm, 20mm), 2mm, move(box(60mm, 4mm, 4mm), -5mm, -2mm, \
         18mm));",
        Faces(&[(1, "Cylinder", "fillet_in"), (6, "Plane", "fillet_in > box_")]);
    ShapeKind::ChamferIn { .. } => chamfer_in, NONE,
        "emit chamfer_in(box(50mm, 30mm, 20mm), 2mm, move(box(60mm, 4mm, 4mm), -5mm, -2mm, \
         18mm));",
        Faces(&[(1, "Plane", "chamfer_in"), (6, "Plane", "chamfer_in > box_")]);
    ShapeKind::Shell { .. } => shell, NONE,
        "let b = box(50mm, 30mm, 20mm); emit shell(b, b.face_top, 2mm);",
        Faces(&[(5, "Plane", "shell"), (6, "Plane", "shell > box_")]);
    ShapeKind::ImportedSolid { .. } => imported, "import_geometry cube \"cube.step\";",
        "emit cut(cube, cylinder(4mm, 100mm, datum_z()));",
        Faces(&[(6, "Plane", "~imported")]);
    ShapeKind::ImportedAssembly { .. } => imported_assembly, "import_assembly asm \"asm.step\";",
        "emit asm;",
        Faces(&[(1, "Cylinder", "~imported_assembly"), (8, "Plane", "~imported_assembly")]);
    ShapeKind::PocketToFit { .. } => pocket_to_fit, "import_geometry plug \"plug.step\";",
        "emit pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, g6);",
        Faces(&[(1, "Cylinder", "pocket_to_fit"), (6, "Plane", "pocket_to_fit > box_")]);
    ShapeKind::InsertionBevel { .. } => insertion_bevel, "import_geometry plug \"plug.step\";",
        "let pocket = pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, g6); emit \
         insertion_bevel(pocket, pocket.edge_top, plug.mate_outer, 0.15mm, 3mm, g6);",
        Faces(&[(1, "Cone", "insertion_bevel"), (1, "Cylinder", "insertion_bevel > pocket_to_fit"),
                (6, "Plane", "insertion_bevel > pocket_to_fit > box_")]);
    ShapeKind::InsertionChannel { .. } => insertion_channel, "import_geometry widget \"widget.step\";",
        "let block = box(60mm, 40mm, 40mm); emit insertion_channel(block, widget, \
         block.face_top, 14mm, 0.3mm);",
        Faces(&[(4, "Cylinder", "insertion_channel"), (4, "Extrusion", "insertion_channel"),
                (1, "Plane", "insertion_channel"), (6, "Plane", "insertion_channel > box_")]);
}

fn show(design: &Design, o: &FaceOrigin) -> String {
    let steps: Vec<String> = o
        .path
        .iter()
        .map(|s| {
            let n = name(&design.shapes[s.shape.0].kind);
            match s.copy {
                Some(c) => format!("{n}#{c}"),
                None => n.to_string(),
            }
        })
        .collect();
    format!("{}{}", if o.exact { "" } else { "~" }, steps.join(" > "))
}

fn vendor(file: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/vendor")
        .join(file)
}

/// A project directory with `main.datum` and the supplied files next to it.
fn project(items: &str, body: &str) -> (tempfile::TempDir, Design) {
    let dir = tempfile::tempdir().expect("tempdir");
    // The search for a project file (`datum.toml`) stops here, whatever lies in the temp dir.
    std::fs::create_dir(dir.path().join(".git")).expect("mkdir");
    for f in ["cube.step", "plug.step", "widget.step"] {
        std::fs::copy(vendor(f), dir.path().join(f)).expect("copy");
    }
    if items.contains("asm.step") {
        let mut b = OcctBackend::new();
        let a = b.box3(10.0, 10.0, 10.0).expect("box");
        let c = b.cylinder(5.0, 10.0).expect("cylinder");
        let c = b.translate(c, 30.0, 0.0, 0.0).expect("move");
        let asm = b.compound(&[a, c]).expect("compound");
        b.write_step(asm, &dir.path().join("asm.step"))
            .expect("STEP");
    }
    let path = dir.path().join("main.datum");
    std::fs::write(
        &path,
        format!("{items}\nfn main() {{ process fdm; {body} }}\n"),
    )
    .expect("write");
    let r = compile_path(&path);
    assert!(r.accepted(), "{body}: {:?}", r.diagnostics);
    (dir, r.design.expect("design"))
}

fn source(src: &str) -> Design {
    let r = compile(src);
    assert!(r.accepted(), "{src}: {:?}", r.diagnostics);
    r.design.expect("design")
}

/// A backend that builds every shape itself.
fn plain() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b.set_geom_memo(false);
    b.set_lowering_memo(false);
    b.set_parallel_lowering(false);
    b
}

fn last_of(design: &Design, kind: &str) -> ShapeId {
    let shapes = design.shapes.iter().rev();
    let mut found = shapes.filter(|s| name(&s.kind) == kind);
    found.next().unwrap_or_else(|| panic!("no {kind}")).id
}

/// The emitted shape of a fixture: the last one nothing else reads.
fn emitted(design: &Design) -> ShapeId {
    let read = |id| design.shapes.iter().any(|s| s.inputs.contains(&id));
    let mut roots = design.shapes.iter().rev().filter(|s| !read(s.id));
    roots.next().expect("a root").id
}

fn lower(design: &Design, b: &mut OcctBackend, root: ShapeId) -> Handle {
    let lowered = lower_shape_to(design, b, root);
    lowered.unwrap_or_else(|e| panic!("{e:?}")).0
}

fn origins(design: &Design, b: &mut OcctBackend, root: ShapeId, h: Handle) -> Vec<FaceOrigin> {
    let out = face_origins(design, b, root, h).expect("origins");
    assert_eq!(out.len(), b.face_count(h).expect("faces"), "one per face");
    for o in &out {
        // A path is one through the construction tree, from the root.
        assert_eq!(o.path.first().map(|s| s.shape), Some(root));
        for pair in o.path.windows(2) {
            let above = &design.shapes[pair[0].shape.0];
            assert!(above.inputs.contains(&pair[1].shape), "{o:?}");
        }
    }
    out
}

/// Area and centroid of every face, by ordinal (shapes within 400 mm of the origin).
fn places(b: &mut OcctBackend, h: Handle) -> Vec<[f64; 4]> {
    let all = b.box3(800.0, 800.0, 800.0).expect("box");
    let all = b.translate(all, -400.0, -400.0, -400.0).expect("move");
    let faces = b.faces_in_region(h, all).expect("faces");
    assert_eq!(faces.len(), b.face_count(h).expect("faces"));
    let place = |f: &datum_core::geom::RegionFace| {
        let [x, y, z] = f.centroid;
        [f.area, x, y, z]
    };
    faces.iter().map(place).collect()
}

fn near(a: [f64; 4], b: [f64; 4]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-6)
}

// Value: protects=every construction kind names the maker of every face of it; fails_when=a
// kind is added without a fixture (does not compile), an operation stops recording, or a
// face goes to the wrong node; why_new=new; seam=none; no_claim=every parameter combination
#[test]
fn census_every_kind_names_the_maker_of_each_face() {
    for (kind, f) in fixtures() {
        let (_dir, mut design) = project(f.items, f.body);
        let mut b = plain();
        let expected = match f.expect {
            Faces(faces) => faces,
            NoGeometry(why) => {
                // No source writes an opaque shape: the fixture's only solid becomes one.
                if kind == "opaque" {
                    let last = design.shapes.last_mut().expect("a shape");
                    last.kind = ShapeKind::Opaque;
                }
                let at = last_of(&design, kind);
                assert!(
                    lower_shape_to(&design, &mut b, at).is_err(),
                    "{kind}: {why}"
                );
                continue;
            }
        };
        let root = last_of(&design, kind);
        let h = lower(&design, &mut b, root);
        let surfaces = b.face_surface_types(h).expect("surface types");
        let mut found: BTreeMap<(String, String), usize> = BTreeMap::new();
        for (o, s) in origins(&design, &mut b, root, h).iter().zip(&surfaces) {
            let face = (format!("{s:?}"), show(&design, o));
            *found.entry(face).or_default() += 1;
        }
        let expected: BTreeMap<(String, String), usize> = expected
            .iter()
            .map(|&(n, surface, path)| ((surface.to_string(), path.to_string()), n))
            .collect();
        assert_eq!(found, expected, "{kind}");
        // Only supplied geometry may be approximate: it has no construction to name.
        let supplied = matches!(kind, "imported" | "imported_assembly");
        let approximate = found.keys().any(|(_, path)| path.starts_with('~'));
        assert_eq!(approximate, supplied, "{kind}");
    }
}

// Value: protects=THE promise: the bore's wall is the bore's, by the node's identity and not
// only its kind, and the plate keeps its own faces; fails_when=faces of two like operands are
// swapped; why_new=new; seam=none; no_claim=the viewer's picking
#[test]
fn a_bore_wall_names_its_own_bore() {
    let design = source(
        "fn main() { process fdm; let z = datum_z(); let plate = box(60mm, 20mm, 5mm);
         let a = move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm);
         let b = move(cylinder(6mm, 9mm, z), 30mm, 10mm, -2mm);
         let c = move(cylinder(6mm, 9mm, z), 50mm, 10mm, -2mm);
         emit cut(cut(cut(plate, a), b), c); }",
    );
    let root = emitted(&design);
    let mut b = plain();
    let h = lower(&design, &mut b, root);
    let found = origins(&design, &mut b, root, h);
    let mut bores = 0;
    for (o, at) in found.iter().zip(places(&mut b, h)) {
        assert!(o.exact);
        let maker = &design.shapes[o.node().expect("a path").0];
        match maker.kind {
            ShapeKind::Cylinder { .. } => {
                // The move above the cylinder says where the bore is: the wall is there.
                let above = &design.shapes[o.path[o.path.len() - 2].shape.0];
                let ShapeKind::Translate { dx, .. } = &above.kind else {
                    panic!("{above:?}");
                };
                assert!((dx.value - at[1]).abs() < 1e-6, "{o:?} at {at:?}");
                bores += 1;
            }
            ShapeKind::Box { .. } => {}
            _ => panic!("{maker:?}"),
        }
    }
    assert_eq!((bores, found.len()), (3, 9));
}

// Value: protects=a pattern's copy index is the copy the face is on, also through operations on
// the base and below another node; fails_when=copies are numbered in another order or lost
// above the pattern; why_new=new; seam=none; no_claim=none
#[test]
fn a_pattern_face_names_the_copy_it_is_on() {
    let design = source(
        "fn main() { process fdm; let z = datum_z();
         let ring = bore_hole(cylinder(8mm, 4mm, z), 4mm, z);
         emit move(linear_pattern(ring, 4, 10mm, z), 0mm, 0mm, 100mm); }",
    );
    let root = emitted(&design);
    let mut b = plain();
    let h = lower(&design, &mut b, root);
    let found = origins(&design, &mut b, root, h);
    let mut per_copy = [0; 4];
    for (o, at) in found.iter().zip(places(&mut b, h)) {
        // move > pattern > ring#k [> cylinder]
        let OriginStep { copy, .. } = o.path[2];
        let copy = copy.expect("a copy") as usize;
        assert!(o.exact && o.path[0].copy.is_none() && o.path[1].copy.is_none());
        assert_eq!(copy, ((at[3] - 100.0) / 10.0).floor() as usize, "{at:?}");
        per_copy[copy] += 1;
    }
    assert_eq!(per_copy, [4; 4]);

    // One copy is the base itself: nothing repeats, so there is no copy to name.
    let one = source(
        "fn main() { process fdm; let z = datum_z();
         emit linear_pattern(cylinder(8mm, 4mm, z), 1, 10mm, z); }",
    );
    let (root, mut b) = (emitted(&one), plain());
    let h = lower(&one, &mut b, root);
    for o in origins(&one, &mut b, root, h) {
        assert_eq!(show(&one, &o), "linear_pattern > cylinder");
    }
}

// Value: protects=face ordinals survive every way a shape is moved or copied, which a move's
// recorded history ("the same faces, in order") takes for granted; fails_when=a kernel
// version rebuilds a moved shape in another face order; why_new=nothing asserted it;
// seam=none; no_claim=none
#[test]
fn moving_or_copying_a_shape_keeps_its_face_order() {
    let design = source(
        "fn main() { process fdm; let z = datum_z(); let b = box(50mm, 30mm, 20mm);
         let cup = shell(b, b.face_top, 3mm);
         let pin = move(fillet(box(9mm, 9mm, 30mm), 2mm), 4mm, 5mm, 1mm);
         emit cut(fuse(cup, pin), move(cylinder(6mm, 90mm, z), 30mm, 15mm, -5mm)); }",
    );
    let root = emitted(&design);
    let mut b = plain();
    let h = lower(&design, &mut b, root);
    let (at, from) = (places(&mut b, h), origins(&design, &mut b, root, h));
    let slot = b.memo_keep(h).expect("keep");
    let quarter = std::f64::consts::FRAC_PI_2;
    type Map = fn([f64; 4]) -> [f64; 4];
    let moved: [(Handle, Map); 6] = [
        (
            b.translate(h, 1.0, 2.0, 3.0).expect("move"),
            |[a, x, y, z]| [a, x + 1.0, y + 2.0, z + 3.0],
        ),
        (b.rotate_z(h, quarter).expect("turn"), |[a, x, y, z]| {
            [a, -y, x, z]
        }),
        (
            b.rotate(h, 1.0, 0.0, 0.0, quarter).expect("turn"),
            |[a, x, y, z]| [a, x, -z, y],
        ),
        (
            b.mirror(h, 1.0, 0.0, 0.0).expect("mirror"),
            |[a, x, y, z]| [a, -x, y, z],
        ),
        (
            b.locate(h, [0.0, 0.0, 1.0], quarter, [1.0, 0.0, 0.0])
                .expect("locate"),
            |[a, x, y, z]| [a, 1.0 - y, x, z],
        ),
        (b.memo_instance(slot).expect("copy"), |f| f),
    ];
    for (i, (m, map)) in moved.into_iter().enumerate() {
        for (was, is) in at.iter().zip(places(&mut b, m)) {
            assert!(near(map(*was), is), "move {i}: {was:?} became {is:?}");
        }
        // A rigid move answers for the same root. The last one is a bare copy that no lowering
        // asked for: it is known to be nothing, so nothing is claimed about it.
        let found = origins(&design, &mut b, root, m);
        if i < 5 {
            assert_eq!(found, from, "move {i}");
        } else {
            assert!(found.iter().all(|o| !o.exact && o.path.len() == 1));
        }
    }
}

// Value: protects=two coplanar faces merged by a fuse keep the first operand's name, whatever
// order the kernel lists them in; fails_when=the last contributor wins or the pick depends on
// the kernel; why_new=new; seam=none; no_claim=none
#[test]
fn a_face_two_parts_share_goes_to_the_first() {
    for flip in [false, true] {
        // Two plates that overlap in x = 10..20, flush at the top and the bottom.
        let order = if flip { "b, a" } else { "a, b" };
        let design = source(&format!(
            "fn main() {{ process fdm; let a = box(20mm, 10mm, 5mm);
             let b = move(box(20mm, 10mm, 5mm), 10mm, 0mm, 0mm); emit fuse({order}); }}"
        ));
        let root = emitted(&design);
        let mut b = plain();
        let h = lower(&design, &mut b, root);
        let found = origins(&design, &mut b, root, h);
        let first = design.shapes[root.0].inputs[0];
        let mut shared = 0;
        for (o, [_, x, _, z]) in found.iter().zip(places(&mut b, h)) {
            assert!(o.exact);
            if (x - 15.0).abs() < 1e-6 && (z < 1e-6 || z > 5.0 - 1e-6) {
                assert_eq!(o.path[1].shape, first, "flip {flip}");
                shared += 1;
            }
        }
        assert_eq!(
            shared, 2,
            "the overlap's top and bottom are faces of their own"
        );
    }
}

// Value: protects=a tool's faces are exact even on a body without history, and the body's are
// flagged at the node that brought it in; fails_when="unknown" spreads to faces the kernel does
// know, or an imported face passes as exact; why_new=new; seam=none; no_claim=none
#[test]
fn cutting_an_imported_body_flags_only_the_imported_faces() {
    let (_dir, design) = project(
        "import_geometry cube \"cube.step\";",
        "emit cut(cube, move(cylinder(4mm, 100mm, datum_z()), 1mm, 1mm, -50mm));",
    );
    let root = last_of(&design, "cut");
    let mut b = plain();
    let h = lower(&design, &mut b, root);
    let mut found: Vec<String> = origins(&design, &mut b, root, h)
        .iter()
        .map(|o| show(&design, o))
        .collect();
    found.sort();
    found.dedup();
    assert_eq!(found, ["cut > move_ > cylinder", "~cut > imported"]);
}

// Value: protects=each member of an assembly answers for itself at its solved place, and a
// union of one part and a cut_opt that missed (whose result IS the part) still name both nodes;
// fails_when=the union's record overwrites its member's; why_new=new; seam=none; no_claim=none
#[test]
fn a_node_that_changes_nothing_shares_its_inputs_faces() {
    let design = source(
        "fn main() { process fdm; let p = box(10mm, 10mm, 10mm);
         emit union(cut_opt(p, move(box(1mm, 1mm, 1mm), 50mm, 0mm, 0mm))); }",
    );
    let (root, opt) = (emitted(&design), last_of(&design, "cut_opt"));
    let mut b = plain();
    let h = lower(&design, &mut b, root);
    for (from, path) in [(root, "union > cut_opt > box_"), (opt, "cut_opt > box_")] {
        for o in origins(&design, &mut b, from, h) {
            assert_eq!(show(&design, &o), path);
        }
    }
}

struct AllOrigins {
    root: Vec<FaceOrigin>,
    placed: BTreeMap<ShapeId, Vec<FaceOrigin>>,
}

/// Origins of the emitted shape and of every placed part, as `lower_with_placements` hands
/// them to a viewer.
fn all_origins(design: &Design, b: &mut OcctBackend) -> Option<AllOrigins> {
    let (h, placements) = lower_with_placements(design, b).ok()?;
    // The lowering records the root last.
    let &(root, _) = placements.iter().rev().find(|(_, p)| *p == h)?;
    let mut placed = BTreeMap::new();
    for (id, h) in placements {
        placed
            .entry(id)
            .or_insert_with(|| origins(design, b, id, h));
    }
    let root = origins(design, b, root, h);
    Some(AllOrigins { root, placed })
}

/// `found` is `expected`, with the first face that differs in the message.
fn assert_faces(design: &Design, found: &[FaceOrigin], expected: &[FaceOrigin], how: &str) {
    assert_eq!(found.len(), expected.len(), "{how}");
    for (i, (a, b)) in found.iter().zip(expected).enumerate() {
        let (x, y) = (show(design, a), show(design, b));
        assert_eq!(a, b, "{how}: face {i}: {x} instead of {y}");
    }
}

/// Every shape of `found` has the origins `expected` has for it. (A compound read back from
/// the cache does not place the pieces of its fuses.)
fn assert_same(design: &Design, found: &AllOrigins, expected: &AllOrigins, how: &str) {
    assert_faces(design, &found.root, &expected.root, how);
    for (id, faces) in &found.placed {
        assert_faces(design, faces, &expected.placed[id], how);
    }
}

/// The lowerings of a process share one limit on workers, so the tests that need some take
/// turns.
fn workers_for_me() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    LOCK.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// One way to come by the shapes of a design.
fn backend(memo: bool, parallel: bool, cache: Option<&Path>) -> OcctBackend {
    let mut b = plain();
    b.set_geom_memo(memo);
    b.set_parallel_lowering(parallel);
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    // Every cacheable shape is stored, not only the dear ones.
    b.set_geom_cache_min_build(std::time::Duration::ZERO);
    b
}

/// Hands `check` a backend for every way to come by the shapes of one design other than
/// building each: copies of what was built, worker threads, and a geometry cache that keeps
/// what is dear (as every user's does), all of it, or has it already.
fn on_every_way(mut check: impl FnMut(&str, &mut OcctBackend)) {
    check("workers", &mut backend(true, true, None));
    let dir = || tempfile::tempdir().expect("tempdir");
    let (some, all) = (dir(), dir());
    let mut b = backend(true, false, Some(some.path()));
    b.set_geom_cache_min_build(GEOM_CACHE_MIN_BUILD);
    check("cold cache", &mut b);
    for how in ["cold cache of every shape", "warm cache"] {
        check(how, &mut backend(true, false, Some(all.path())));
    }
}

/// Many parts with shared, patterned and fused pieces: every reuse path has work.
const MANY: &str = "
    fn foot(x: Length) -> Solid {
        let z = datum_z(); let b = box(12mm, 12mm, 8mm);
        let body = fuse(fillet_edges(b.edge_vertical, 2mm), move(cylinder(6mm, 20mm, z), 6mm, 6mm, 0mm));
        return move(cut(body, move(cylinder(3mm, 30mm, z), 6mm, 6mm, -1mm)), x, 0mm, 0mm);
    }
    fn rail(y: Length) -> Solid {
        let z = datum_z();
        let row = linear_pattern(cylinder(2mm, 30mm, z), 3, 40mm, z);
        return move(fuse(rotate(box(4mm, 8mm, 110mm), 0, 0, 1, 0deg), row), 0mm, y, 0mm);
    }
    fn main() { process fdm;
        emit union(foot(0mm), foot(30mm), foot(60mm), rail(40mm), rail(60mm),
                   union(foot(90mm), mirror(foot(90mm), 1, 0, 0)));
    }";

// Value: protects=origins do not depend on how a shape came about: built, copied by the memo,
// lowered by a worker, read from a cold or warm cache, or in which process; fails_when=a reuse
// path drops or misplaces a table, or a shape read back has another face order; why_new=each
// path carries the table separately; seam=none; no_claim=none
#[test]
fn every_way_to_come_by_a_shape_gives_the_same_origins() {
    let _turn = workers_for_me();
    let design = source(MANY);
    let expected = all_origins(&design, &mut backend(false, false, None)).expect("lowers");
    let check = |b: &mut OcctBackend, how: &str| {
        let found = all_origins(&design, b).expect("lowers");
        assert_same(&design, &found, &expected, how);
    };
    assert!(expected.root.iter().all(|o| o.exact));

    let mut memo = backend(true, false, None);
    check(&mut memo, "a memo copy");
    assert!(memo.geom_memo_stats().hits > 0);

    let adopted = jobs_adopted();
    let mut workers = backend(true, true, None);
    check(&mut workers, "a worker");
    assert!(jobs_adopted() > adopted, "no worker lowered anything");

    let dir = tempfile::tempdir().expect("tempdir");
    let mut cold = backend(false, false, Some(dir.path()));
    check(&mut cold, "a cold cache");
    assert!(cold.geom_cache_stats().stores > 0);
    let mut warm = backend(false, false, Some(dir.path()));
    check(&mut warm, "a warm cache");
    let stats = warm.geom_cache_stats();
    assert!(stats.hits > 0 && stats.misses == 0, "{stats:?}");

    // The next process reads what this one stored.
    let exe = std::env::current_exe().expect("test binary");
    let out = std::process::Command::new(exe)
        .args(["--exact", "the_next_process", "--ignored", "--nocapture"])
        .env("DATUM_TEST_ORIGINS_CACHE", dir.path())
        .output()
        .expect("run");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains(&format!("{:?}", expected.root)), "{stdout}");
}

#[test]
#[ignore = "run by every_way_to_come_by_a_shape_gives_the_same_origins"]
fn the_next_process() {
    let dir = std::env::var_os("DATUM_TEST_ORIGINS_CACHE").expect("the cache directory");
    let mut b = backend(true, true, Some(Path::new(&dir)));
    let found = all_origins(&source(MANY), &mut b).expect("lowers");
    assert!(b.geom_cache_stats().misses == 0);
    println!("{:?}", found.root);
}

/// Where the construction puts the thing `o` ends at: the frame of the maker in the root's,
/// from the parameters of the moves, patterns and placed members on the path. Nothing of it
/// comes from the recorded history. `poses` holds the members' solved places per union.
fn frame_of(
    design: &Design,
    root: ShapeId,
    poses: &mut BTreeMap<ShapeId, Vec<Transform>>,
    o: &FaceOrigin,
) -> Xform {
    let mut at = Xform::identity();
    for pair in o.path.windows(2) {
        let (above, below) = (&design.shapes[pair[0].shape.0], &pair[1]);
        let copy = below.copy.unwrap_or(0) as i64;
        let step = match &above.kind {
            ShapeKind::Translate { dx, dy, dz } => Xform::translation(dx.value, dy.value, dz.value),
            ShapeKind::Rotate { ax, ay, az, angle } => {
                Xform::rotation(ax.value, ay.value, az.value, angle.value)
            }
            ShapeKind::Mirror { nx, ny, nz } => Xform::mirror(nx.value, ny.value, nz.value),
            ShapeKind::LinearPattern { spacing, .. } => {
                let [x, y, z] = placement::linear_pattern_offset(copy, spacing.value);
                Xform::translation(x, y, z)
            }
            ShapeKind::CircularPattern { count, radius } => {
                let [x, y, z] = placement::circular_pattern_arm(radius.value);
                let turn = placement::circular_pattern_angle(copy, count.value as i64);
                Xform::rotation(0.0, 0.0, 1.0, turn).compose(&Xform::translation(x, y, z))
            }
            ShapeKind::Union | ShapeKind::Fuse => {
                let k = above.inputs.iter().position(|i| *i == below.shape);
                let placed = poses
                    .entry(above.id)
                    .or_insert_with(|| member_transforms(design, root, above.id));
                let t = placed[k.expect("an input")];
                Xform {
                    r: t.rot,
                    t: t.trans,
                }
            }
            _ => Xform::identity(),
        };
        at = at.compose(&step);
    }
    at
}

/// Whether surface `a`, moved by `at`, is the surface `b` (as a point set, untrimmed).
fn same_surface(a: &BrepSurface, at: &Xform, b: &BrepSurface) -> bool {
    use BrepSurface::*;
    const NEAR: f64 = 1e-5;
    let sub = |p: [f64; 3], q: [f64; 3]| [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    let dot = |p: [f64; 3], q: [f64; 3]| p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    let len = |p: [f64; 3]| dot(p, p).sqrt();
    let turn = |p: [f64; 3]| sub(at.apply(p), at.t);
    let parallel = |p, q| (dot(p, q).abs() - 1.0).abs() < 1e-9;
    // The distance of p from the line through o along z.
    let off_axis = |p: [f64; 3], o: [f64; 3], z: [f64; 3]| {
        let d = sub(p, o);
        let along = dot(d, z);
        len(sub(d, [along * z[0], along * z[1], along * z[2]]))
    };
    let apex = |f: &BrepFrame, r: f64, a: f64| {
        let up = -r / a.tan();
        std::array::from_fn(|i| f.origin[i] + up * f.z[i])
    };
    match (a, b) {
        (Plane { frame: f }, Plane { frame: g }) => {
            parallel(turn(f.z), g.z) && dot(sub(at.apply(f.origin), g.origin), g.z).abs() < NEAR
        }
        (
            Cylinder {
                frame: f,
                radius: r,
            },
            Cylinder {
                frame: g,
                radius: q,
            },
        ) => {
            parallel(turn(f.z), g.z)
                && (r - q).abs() < NEAR
                && off_axis(at.apply(f.origin), g.origin, g.z) < NEAR
        }
        (
            Cone {
                frame: f,
                radius: r,
                semi_angle: a,
            },
            Cone {
                frame: g,
                radius: q,
                semi_angle: b,
            },
        ) => {
            parallel(turn(f.z), g.z)
                && (a.abs() - b.abs()).abs() < 1e-9
                && len(sub(at.apply(apex(f, *r, *a)), apex(g, *q, *b))) < NEAR
        }
        (
            Sphere {
                frame: f,
                radius: r,
            },
            Sphere {
                frame: g,
                radius: q,
            },
        ) => (r - q).abs() < NEAR && len(sub(at.apply(f.origin), g.origin)) < NEAR,
        (
            Torus {
                frame: f,
                major_radius: r,
                minor_radius: s,
            },
            Torus {
                frame: g,
                major_radius: q,
                minor_radius: t,
            },
        ) => {
            parallel(turn(f.z), g.z)
                && (r - q).abs() < NEAR
                && (s - t).abs() < NEAR
                && len(sub(at.apply(f.origin), g.origin)) < NEAR
        }
        (BSpline(a), BSpline(b)) => {
            a.poles.len() == b.poles.len()
                && a.poles
                    .iter()
                    .zip(&b.poles)
                    .all(|(p, q)| len(sub(at.apply(*p), *q)) < NEAR)
        }
        _ => false,
    }
}

/// Whether a node of this kind makes faces of its own. The others only keep, trim, move and
/// group the faces of their inputs: a face said to be theirs is one the kernel lost track of.
fn makes_faces(kind: &ShapeKind) -> bool {
    !matches!(
        kind,
        ShapeKind::Cut
            | ShapeKind::CutOpt
            | ShapeKind::Intersect
            | ShapeKind::Fuse
            | ShapeKind::Union
            | ShapeKind::Translate { .. }
            | ShapeKind::Rotate { .. }
            | ShapeKind::Mirror { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
            | ShapeKind::Stitch
            | ShapeKind::TrimSurface { .. }
    )
}

/// Holds every exact origin of `h` (the result of `root`) against the geometry: the maker,
/// built on its own and put where the construction puts it, must have a face on the same
/// surface, and its inputs must not (then the face would be theirs). Returns how many faces
/// could be held against it (all shapes have to have an exact description), and what failed.
///
/// `placed`: where `h` stands, seen from where `root` builds it.
fn held_against_the_geometry(
    design: &Design,
    b: &mut OcctBackend,
    root: ShapeId,
    h: Handle,
    placed: &Xform,
) -> (usize, Vec<String>) {
    let found = origins(design, b, root, h);
    let (mut checked, mut wrong) = (0, Vec::new());
    let described = b.describe_brep(h).ok();
    let Some(whole) = described.filter(|d| d.faces.len() == found.len()) else {
        return (0, wrong);
    };
    let mut makers: BTreeMap<ShapeId, Option<Rc<BrepDesc>>> = BTreeMap::new();
    let mut poses = BTreeMap::new();
    // (The same backend: a maker's shape is an input of something in `h`, so it is mostly a
    // memo copy; its description is the same either way.)
    let mut alone = |id: ShapeId| {
        let made = makers.entry(id).or_insert_with(|| {
            let (h, _) = lower_shape_to(design, b, id).ok()?;
            b.describe_brep(h).ok().map(Rc::new)
        });
        made.clone()
    };
    for (o, face) in found.iter().zip(&whole.faces) {
        if !o.exact {
            continue;
        }
        let maker = &design.shapes[o.node().expect("a path").0];
        let Some(made) = alone(maker.id) else {
            continue;
        };
        checked += 1;
        let at = placed.compose(&frame_of(design, root, &mut poses, o));
        let on = |d: &BrepDesc| {
            let mut faces = d.faces.iter();
            faces.any(|f| same_surface(&f.surface, &at, &face.surface))
        };
        let inputs: Vec<Rc<BrepDesc>> = maker.inputs.iter().filter_map(|i| alone(*i)).collect();
        if !makes_faces(&maker.kind) || !on(&made) || inputs.iter().any(|d| on(d)) {
            wrong.push(format!("{} as {}", show(design, o), face.surface.kind()));
        }
    }
    (checked, wrong)
}

/// Every example (each file, each sub-directory as a module).
fn examples() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let entries = std::fs::read_dir(dir).expect("read examples/");
        let mut entries: Vec<PathBuf> = entries.map(|e| e.expect("entry").path()).collect();
        entries.sort();
        for p in entries {
            if p.is_dir() {
                out.push(p.clone());
                walk(&p, out);
            } else if p.extension().is_some_and(|e| e == "datum") {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples"),
        &mut out,
    );
    out
}

/// One part of a deliverable as the viewer shows it.
struct Shown {
    part: ShapeId,
    /// Where it stands, seen from where it is built.
    placed: Xform,
    handle: Handle,
    origins: Vec<FaceOrigin>,
}

/// The parts of deliverable `root`, planned and asked as the viewer does it: at their places,
/// and in the shape the springs give them.
fn shown(design: &Design, b: &mut OcctBackend, root: ShapeId) -> Option<Vec<Shown>> {
    let plan = plan_deliverable(design, root, b).ok()?;
    let parts = plan.graph.parts.iter().enumerate().zip(&plan.plan.items);
    let parts = parts.map(|((i, part), item)| {
        let at = plan.solved.placement(i).unwrap_or(Transform::IDENTITY);
        Shown {
            part: part.shape,
            placed: Xform {
                r: at.rot,
                t: at.trans,
            },
            handle: item.handle,
            origins: origins(design, b, part.shape, item.handle),
        }
    });
    Some(parts.collect())
}

/// Whether `o` ends at a step that has no construction to name further: supplied geometry, or
/// the span of a printed leaf, which its spring has bent.
fn may_be_approximate(design: &Design, o: &FaceOrigin) -> bool {
    let end = o.node().expect("a path");
    let supplied = matches!(
        design.shapes[end.0].kind,
        ShapeKind::ImportedSolid { .. } | ShapeKind::ImportedAssembly { .. }
    );
    let mut leaves = design.printed_leaves.keys();
    supplied || leaves.any(|leaf| design.shapes[leaf.0].inputs[1] == end)
}

#[derive(Debug, Default)]
struct Tally {
    designs: usize,
    faces: usize,
    exact: usize,
    held: usize,
}

/// Every deliverable of `path`, on every way to come by its shapes.
fn an_example(path: &Path) -> Tally {
    let r = compile_path(path);
    let mut tally = Tally::default();
    let Some(ir) = r.design else {
        return tally;
    };
    for root in r.emits.iter().filter_map(|e| e.shape) {
        let design = scoped_design(&ir, Some(root));
        let mut b = backend(false, false, None);
        let Some(expected) = shown(&design, &mut b, root) else {
            continue;
        };
        tally.designs += 1;
        for part in &expected {
            let (checked, wrong) =
                held_against_the_geometry(&design, &mut b, part.part, part.handle, &part.placed);
            assert!(wrong.is_empty(), "{}: {wrong:?}", path.display());
            tally.held += checked;
            for o in &part.origins {
                tally.faces += 1;
                tally.exact += usize::from(o.exact);
                let fine = o.exact || may_be_approximate(&design, o);
                assert!(fine, "{}: {}", path.display(), show(&design, o));
            }
        }
        // The same parts, and the lowering they come from with the whole of it.
        let whole = all_origins(&design, &mut b).expect("lowers");
        on_every_way(|how, b| {
            let how = format!("{} ({how})", path.display());
            let found = shown(&design, b, root).expect("lowers");
            assert_eq!(found.len(), expected.len(), "{how}");
            for (found, expected) in found.iter().zip(&expected) {
                assert_faces(&design, &found.origins, &expected.origins, &how);
            }
            let found = all_origins(&design, b).expect("lowers");
            assert_same(&design, &found, &whole, &how);
        });
    }
    tally
}

// Value: protects=on real designs too, every face of every part the viewer shows has an origin,
// the same one on every path, only supplied geometry and bent leaves are approximate, and an
// exact origin is TRUE: its maker has that very surface; fails_when=a design reaches an
// operation the fixtures do not, a history names the wrong operand, or a node of a design built
// on the side (a spring, a seal) is taken for one of this design; why_new=the fixtures are
// small; seam=none; no_claim=designs outside examples/
#[test]
fn the_examples_have_exact_origins_on_every_path() {
    let _turn = workers_for_me();
    let paths = examples();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get().min(8));
    let mut all = Tally::default();
    std::thread::scope(|scope| {
        let work = || {
            let mut all = Tally::default();
            while let Some(path) =
                paths.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
            {
                let one = an_example(path);
                all.designs += one.designs;
                all.faces += one.faces;
                all.exact += one.exact;
                all.held += one.held;
            }
            all
        };
        let running: Vec<_> = (0..threads).map(|_| scope.spawn(work)).collect();
        for one in running {
            let one = one.join().unwrap_or_else(|e| std::panic::resume_unwind(e));
            all.designs += one.designs;
            all.faces += one.faces;
            all.exact += one.exact;
            all.held += one.held;
        }
    });
    eprintln!("{all:?}");
    assert!(all.designs > 40, "{all:?}");
    assert!(all.held * 10 > all.exact * 9, "{all:?}");
}

/// Two leaves of one build on a base with a hole. The numbers of the other pieces are those the
/// pieces of a spring have in the small design it is built in.
const LEAVES: &str = "
    struct Seat { d: Length }
    fn main() {
        process fdm;
        let foot = box(8mm, 40mm, 6mm);
        let floor = move(box(40mm, 40mm, 2mm), 0mm, 0mm, -2mm);
        let deck = move(rotate(box(8mm, 8mm, 2mm), 0, 0, 1, 90deg), 48mm, 0mm, -1mm);
        let key = move(box(4mm, 4mm, 15mm), 42mm, 2mm, 0mm);
        let pin = move(cylinder(5mm, 15mm, datum_z()), 35mm, 4mm, 0mm);
        let shoulder = move(cylinder(9mm, 4mm, datum_z()), 35mm, 4mm, 0mm);
        let build = printed_leaf(30mm, 8mm, 1.2mm, 4mm, 1.5mm);
        let one = move(build, 8mm, 16mm, 4mm);
        let two = move(rotate(build, 0, 0, 1, 0deg), 8mm, 32mm, 4mm);
        let whole = fuse(foot, floor, pin, shoulder, deck, key, one, two);
        let base = cut(whole, move(cylinder(3mm, 30mm, datum_z()), 4mm, 5mm, -5mm));
        base.material = petg;
        base.print_up = (0, 0, 1);

        let bore = move(cylinder(5.5mm, 5mm, datum_z()), 35mm, 4mm, 0mm);
        let slot = move(box(4.5mm, 4.5mm, 5mm), 41.75mm, 1.75mm, 0mm);
        let pad = cut(cut(move(box(21mm, 36mm, 3mm), 28mm, 0mm, 0mm), bore), slot);
        let slide_a = provide(base.slide, Seat { d: 5mm }, pin);
        let slide_b = provide(pad.slide, Seat { d: 5.5mm }, bore);
        rail(slide_a, slide_b, 4mm, 4.5mm, 4.5mm);

        let keeper_bore = move(cylinder(5.1mm, 4mm, datum_z()), 35mm, 4mm, 0mm);
        let keeper = cut(move(cylinder(9mm, 3mm, datum_z()), 35mm, 4mm, 0mm), keeper_bore);
        let keeper_seat = move(cylinder(1mm, 1mm, datum_z()), 35mm, 4mm, 7.5mm);
        glue(provide(base.keeper_seat, Seat { d: 5mm }, keeper_seat),
             provide(keeper.mount, Seat { d: 5mm }, keeper_bore));

        let tip_one = move(cylinder(1mm, 1mm, datum_z()), 38mm, 16mm, 0mm);
        let tip_two = move(cylinder(1mm, 1mm, datum_z()), 38mm, 32mm, 0mm);
        leaf_between(one, provide(pad.tip_one, Seat { d: 3mm }, tip_one));
        leaf_between(two, provide(pad.tip_two, Seat { d: 3mm }, tip_two));
        emit assembly(base, pad, keeper);
    }";

// Value: protects=the bent span of a printed leaf is the leaf's and nobody else's, and the rest
// of its host keeps its makers though the host is built a second time without the leaf;
// fails_when=a mark made while another design was lowered is read against this one;
// why_new=only `plan_deliverable` builds a leaf at its working height; seam=none; no_claim=none
#[test]
fn the_faces_of_a_bent_leaf_name_the_leaf() {
    let example = |name: &str| {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        compile_path(&dir.join(name)).design.expect("compiles")
    };
    for (what, design, bent) in [
        (
            "without a stem",
            example("printed_leaf_spring.datum"),
            vec![("~fuse > move_ > fuse > fuse", 7)],
        ),
        (
            "with a stem",
            example("printed_leaf_stem.datum"),
            vec![("~fuse > move_ > fuse > fuse", 8)],
        ),
        (
            "two of a kind",
            source(LEAVES),
            vec![
                ("~cut > fuse > move_ > fuse > fuse", 7),
                ("~cut > fuse > move_ > rotate > fuse > fuse", 7),
            ],
        ),
    ] {
        let root = emitted(&design);
        let mut b = plain();
        let parts = shown(&design, &mut b, root).expect("lowers");
        let mut vague: BTreeMap<String, usize> = BTreeMap::new();
        for o in parts.iter().flat_map(|p| &p.origins).filter(|o| !o.exact) {
            *vague.entry(show(&design, o)).or_default() += 1;
        }
        let bent: BTreeMap<String, usize> =
            bent.into_iter().map(|(path, n)| (path.into(), n)).collect();
        assert_eq!(vague, bent, "{what}");
        for part in &parts {
            let (held, wrong) =
                held_against_the_geometry(&design, &mut b, part.part, part.handle, &part.placed);
            assert!(wrong.is_empty(), "{what}: {wrong:?}");
            let exact = part.origins.iter().filter(|o| o.exact).count();
            assert_eq!(held, exact, "{what}");
            for o in part.origins.iter().filter(|o| !o.exact) {
                assert!(may_be_approximate(&design, o), "{what}: {o:?}");
            }
        }
    }
}

// Value: protects=two lowerings of designs with the same node numbers on one backend never
// answer for each other, and two equal designs do, because the second is served the first
// one's shapes; fails_when=marks are told apart by number alone, or by the design's address;
// why_new=new; seam=none; no_claim=none
#[test]
fn a_shape_answers_only_for_the_design_it_was_built_for() {
    let plate = "fn main() { process fdm; emit cut(box(20mm, 20mm, 5mm), \
                 move(cylinder(6mm, 20mm, datum_z()), 10mm, 10mm, -5mm)); }";
    let design = source(plate);
    let other = source(&plate.replace("6mm, 20mm", "8mm, 20mm"));
    let root = emitted(&design);
    let mut b = plain();
    b.set_lowering_memo(true);
    let (h, _) = lower_with_placements(&design, &mut b).expect("lowers");
    assert!(origins(&design, &mut b, root, h).iter().all(|o| o.exact));
    for o in origins(&other, &mut b, root, h) {
        assert_eq!(show(&other, &o), "~cut");
    }
    // Also after its own lowering, whose nodes have the numbers of the first one's.
    let (mine, _) = lower_with_placements(&other, &mut b).expect("lowers");
    assert!(origins(&other, &mut b, root, mine).iter().all(|o| o.exact));
    assert!(origins(&other, &mut b, root, h).iter().all(|o| !o.exact));

    for again in [source(plate), design.clone()] {
        let (served, _) = lower_with_placements(&again, &mut b).expect("lowers");
        assert_eq!(served, h, "the lowering memo serves an equal design");
        assert!(origins(&again, &mut b, root, h).iter().all(|o| o.exact));
        assert!(origins(&again, &mut b, root, mine).iter().all(|o| !o.exact));
    }
}

/// What the faces of `root` are made by, as in the census table.
fn counted(design: &Design, b: &mut OcctBackend, root: ShapeId) -> BTreeMap<String, usize> {
    let h = lower(design, b, root);
    let mut out = BTreeMap::new();
    for o in origins(design, b, root, h) {
        *out.entry(show(design, &o)).or_default() += 1;
    }
    out
}

// Value: protects=a part made of one shape and a moved, mirrored or nested copy of it names the
// maker of every face, in the shape and in the copy; fails_when=a node is worked out while
// another input it shares is still to be done, and goes without it; why_new=no fixture and no
// example reads a shape twice in one part; seam=none; no_claim=none
#[test]
fn a_shape_and_its_copy_in_one_part_both_keep_their_makers() {
    for (body, expected) in [
        (
            "let a = cut(box(20mm, 20mm, 10mm), cylinder(3mm, 40mm, datum_z()));
             emit fuse(a, mirror(a, 1, 0, 0));",
            &[
                ("fuse > cut > box_", 5),
                ("fuse > cut > cylinder", 1),
                ("fuse > mirror > cut > box_", 5),
                ("fuse > mirror > cut > cylinder", 1),
            ][..],
        ),
        (
            "let a = box(20mm, 20mm, 10mm); emit cut(a, move(a, 5mm, 5mm, 5mm));",
            &[("cut > box_", 6), ("cut > move_ > box_", 3)],
        ),
        (
            "let a = box(20mm, 20mm, 10mm); let b = move(a, 3mm, 3mm, 3mm);
             emit fuse(b, fuse(a, b), a);",
            &[("fuse > fuse > box_", 6), ("fuse > move_ > box_", 6)],
        ),
    ] {
        let design = source(&format!("fn main() {{ process fdm; {body} }}"));
        let root = emitted(&design);
        let expected: BTreeMap<String, usize> = expected
            .iter()
            .map(|&(path, n)| (path.to_string(), n))
            .collect();
        assert_eq!(counted(&design, &mut plain(), root), expected, "{body}");
        on_every_way(|how, b| {
            assert_eq!(counted(&design, b, root), expected, "{body} ({how})");
        });
    }
}

/// Random numbers, the same ones in every run.
struct Dice(u64);

impl Dice {
    /// One of `0..n`.
    fn roll(&mut self, n: u64) -> u64 {
        // xorshift64*
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n
    }

    fn mm(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.roll(hi - lo + 1)
    }
}

/// A part whose steps read any step before them, so that most shapes are used several times:
/// beside their own copies, below other copies, and nested in one another.
fn shared_part(seed: u64) -> String {
    /// Blanks in one part, so that a part does not double with every step.
    const MOST: u64 = 9;
    let mut d = Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let (mut body, mut sizes) = (String::new(), Vec::new());
    for i in 0..2 {
        let (x, y, z) = (d.mm(10, 20), d.mm(10, 20), d.mm(4, 12));
        let blank = match d.roll(3) {
            0 => format!("cylinder({x}mm, {z}mm, datum_z())"),
            1 => format!("fillet(box({x}mm, {y}mm, {z}mm), 1mm)"),
            _ => format!("box({x}mm, {y}mm, {z}mm)"),
        };
        body += &format!("let s{i} = {blank};\n");
        sizes.push(1);
    }
    for _ in 0..12 {
        // The last step and any other one.
        let (last, other) = (sizes.len() - 1, d.roll(sizes.len() as u64) as usize);
        let (a, b) = (format!("s{last}"), format!("s{other}"));
        let (size_a, size_b) = (sizes[last], sizes[other]);
        let axis = ["1, 0, 0", "0, 1, 0", "0, 0, 1"][d.roll(3) as usize];
        let (x, y, z) = (d.mm(1, 9), d.mm(1, 9), d.mm(1, 5));
        let (size, step) = match d.roll(9) {
            0 => (size_b, format!("move({b}, {x}mm, {y}mm, {z}mm)")),
            1 => (2 * size_a, format!("fuse({a}, mirror({a}, {axis}))")),
            2 => (
                size_a + size_b,
                format!("fuse({a}, move({b}, {x}mm, {y}mm, {z}mm))"),
            ),
            3 => (
                size_b + 2 * size_a,
                format!("fuse({b}, mirror({a}, {axis}), {a})"),
            ),
            4 => (
                size_a + size_b,
                format!("cut_opt({a}, move({b}, {x}mm, {y}mm, {z}mm))"),
            ),
            5 => (
                size_a + 1,
                format!("cut_opt({a}, move(cylinder(3mm, 60mm, datum_z()), {x}mm, {y}mm, -9mm))"),
            ),
            6 => (
                size_a + size_b,
                format!("fuse({a}, rotate({b}, {axis}, 90deg))"),
            ),
            // The copies stay apart: copies that overlap each other are a group the kernel
            // cannot fuse with anything (E0417).
            7 => (
                size_b + 3 * size_a,
                format!(
                    "fuse({b}, linear_pattern({a}, 3, {}mm, datum_z()))",
                    300 + y
                ),
            ),
            _ => (
                2 * size_a,
                format!("intersect({a}, move({a}, {x}mm, {y}mm, {z}mm))"),
            ),
        };
        if size <= MOST {
            body += &format!("let s{} = {step};\n", sizes.len());
            sizes.push(size);
        }
    }
    format!(
        "fn main() {{ process fdm;\n{body}emit s{};\n}}",
        sizes.len() - 1
    )
}

// Value: protects=origins are the same on every path and TRUE, whatever shapes a part shares
// between its steps; fails_when=the answer depends on which input is worked out first, on what
// the cache holds, or names a step that does not have the surface; why_new=the fixtures and the
// examples read a shape once; seam=none; no_claim=designs the kernel does not build (they are
// left out, few)
#[test]
fn parts_that_share_shapes_have_true_origins_on_every_path() {
    let _turn = workers_for_me();
    let (mut built, mut exact, mut held) = (0, 0, 0);
    let seeds = 1..=60;
    for seed in seeds.clone() {
        let src = shared_part(seed);
        let design = source(&src);
        let root = emitted(&design);
        let mut b = plain();
        let Ok((h, _)) = lower_shape_to(&design, &mut b, root) else {
            continue;
        };
        built += 1;
        let expected = origins(&design, &mut b, root, h);
        assert!(expected.iter().all(|o| o.exact), "seed {seed}: {src}");
        exact += expected.len();
        let (checked, wrong) =
            held_against_the_geometry(&design, &mut b, root, h, &Xform::identity());
        assert!(wrong.is_empty(), "seed {seed}: {wrong:?}\n{src}");
        held += checked;
        on_every_way(|how, b| {
            let h = lower(&design, b, root);
            let found = origins(&design, b, root, h);
            let how = format!("seed {seed} ({how}): {src}");
            assert_faces(&design, &found, &expected, &how);
        });
    }
    eprintln!(
        "{built} of {} parts, {exact} faces, {held} held",
        seeds.count()
    );
    assert!(built > 50, "{built}");
    // Some parts have no exact description to hold a face against.
    assert!(held * 10 > exact * 8, "{held} of {exact}");
}

/// What this thread spent so far: unlike the clock on the wall, no other test slows it.
fn cpu_time() -> std::time::Duration {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `t` is a valid place for the one result the call writes.
    let status = unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
    assert_eq!(status, 0);
    std::time::Duration::new(t.tv_sec as u64, t.tv_nsec as u32)
}

// Value: protects=opening a big machine the cache holds stays quick: asking every part costs
// what its own faces cost, not what the whole machine has; fails_when=a part taken out of a
// union that was read back walks all faces or the whole table of the union; why_new=2000 parts
// took a minute; seam=none; no_claim=the time of anything else
#[test]
fn asking_every_part_of_a_union_read_back_walks_the_union_once() {
    let design = source(
        "fn main() { process fdm;
         let xs = [move(box(8mm, 8mm, 8mm), i * 10mm, 0mm, 0mm) for i in 0..1500];
         emit union(..xs); }",
    );
    let root = emitted(&design);
    let dir = tempfile::tempdir().expect("tempdir");
    let on_the_cache = || {
        let mut b = backend(false, false, Some(dir.path()));
        // The union is worth keeping, its boxes are not.
        b.set_geom_cache_min_build(std::time::Duration::from_millis(2));
        b
    };
    lower(&design, &mut on_the_cache(), root);
    let mut b = on_the_cache();
    let (h, placed) = lower_shape_to(&design, &mut b, root).expect("lowers");
    let stats = b.geom_cache_stats();
    assert_eq!((stats.hits, stats.misses), (1, 0), "{stats:?}");

    let started = cpu_time();
    let walks = 5;
    for _ in 0..walks {
        assert_eq!(b.face_count(h).expect("faces"), 9000);
    }
    let one_walk = (cpu_time() - started) / walks;
    let started = cpu_time();
    for &(part, h) in placed.iter().filter(|(id, _)| *id != root) {
        for o in origins(&design, &mut b, part, h) {
            assert_eq!(show(&design, &o), "move_ > box_");
        }
    }
    let asked = cpu_time() - started;
    eprintln!("{asked:?} for all parts, {one_walk:?} for one walk");
    assert!(asked < one_walk * 300, "{asked:?}, one walk {one_walk:?}");
}

// Value: protects=origins go with their shapes when the arena releases them, so a shape in a
// reused slot never answers with the released one's; fails_when=the record outlives the shape;
// why_new=new; seam=none; no_claim=none
#[test]
fn a_released_shape_takes_its_origins_with_it() {
    let design = source("fn main() { process fdm; emit box(1mm, 2mm, 3mm); }");
    let root = emitted(&design);
    let mut b = plain();
    let mark = b.arena_mark();
    let h = lower(&design, &mut b, root);
    b.arena_truncate(mark).expect("release");
    assert!(face_origins(&design, &mut b, root, h).is_err());
    let other = b.cylinder(1.0, 1.0).expect("cylinder");
    assert!(origins(&design, &mut b, root, other)
        .iter()
        .all(|o| !o.exact));
    let again = lower(&design, &mut b, root);
    assert!(origins(&design, &mut b, root, again)
        .iter()
        .all(|o| o.exact));
}

/// The same on a design of your own:
/// `DATUM_TEST_ORIGINS_DESIGN=… cargo test -p datum-occt --test face_origins -- --ignored
/// --nocapture a_design_of_your_own`.
#[test]
#[ignore = "needs DATUM_TEST_ORIGINS_DESIGN"]
fn a_design_of_your_own() {
    let path = std::env::var_os("DATUM_TEST_ORIGINS_DESIGN").expect("the design's path");
    let r = compile_path(Path::new(&path));
    let design = r.design.expect("compiles");
    let mut b = backend(true, true, None);
    let (h, placements) = lower_with_placements(&design, &mut b).expect("lowers");
    let &(root, _) = placements.last().expect("the root");
    let found = origins(&design, &mut b, root, h);
    let exact = found.iter().filter(|o| o.exact).count();
    let mut vague: BTreeMap<String, usize> = BTreeMap::new();
    for o in found.iter().filter(|o| !o.exact) {
        let kind = name(&design.shapes[o.node().expect("a path").0].kind);
        *vague.entry(kind.to_string()).or_default() += 1;
    }
    println!(
        "{} faces, {exact} exact, approximate at {vague:?}",
        found.len()
    );
    // Part by part: an assembly with one body that has no exact description has none itself.
    let (mut held, mut wrong, mut parts) = (0, Vec::new(), vec![root]);
    while let Some(part) = parts.pop() {
        let shape = &design.shapes[part.0];
        if matches!(shape.kind, ShapeKind::Union) {
            parts.extend(&shape.inputs);
            continue;
        }
        let h = lower(&design, &mut b, part);
        let (n, w) = held_against_the_geometry(&design, &mut b, part, h, &Xform::identity());
        held += n;
        wrong.extend(w);
    }
    println!("{held} held against the geometry, {} wrong", wrong.len());
    assert!(wrong.is_empty(), "{:?}", &wrong[..wrong.len().min(20)]);
}
