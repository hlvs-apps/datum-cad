//! STEP instancing (`instance_rigid_copies` / the named writer's products, shim.cpp) writes
//! one member as a moved copy of an earlier one ONLY when the two are the same geometry:
//! two solids that merely agree at their vertices, edge midpoints and face parameter
//! midpoints must both be written as themselves.

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_core::step_names::NamedNode;
use datum_occt::OcctBackend;
use std::path::PathBuf;

fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_step_instancing_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// Two square lofts through five sections 10 mm apart: both start, pass mid-way and end on
/// the same 20 mm square, and swell by the same 2 mm per corner in between — `a` WIDE at
/// z = 10 and NARROW at z = 30, `b` the other way round. Every corner moves by the same
/// chord, so both lofts share their parameterization: the vertices (on the end squares), the
/// edge midpoints and the face parameter midpoints (on the middle square) coincide after
/// the move, the volumes and areas agree (`b` is `a` mirrored in z), but the B-spline side
/// faces differ everywhere else. The second is moved 40 mm along y.
const SWAPPED_LOFTS: &str = r#"
fn tower(first: Length, second: Length) -> Solid {
    return loft([rect_profile(20mm, 20mm), rect_profile(first, first), rect_profile(20mm, 20mm),
                 rect_profile(second, second), rect_profile(20mm, 20mm)], 40mm, datum_z());
}
fn main() {
    let a = tower(24mm, 16mm);
    let b = tower(16mm, 24mm);
    emit union(a, move(b, 0mm, 40mm, 0mm));
}
"#;

/// The tight box of the part of `h` between z = 5 and z = 15 (where the lofts differ).
fn slab_box(b: &mut OcctBackend, h: Handle) -> [f64; 6] {
    let slab = b.box3(200.0, 200.0, 10.0).expect("slab");
    let slab = b.translate(slab, -100.0, -100.0, 5.0).expect("move slab");
    let cut = b.intersect(h, slab).expect("slab cut");
    let bb = b.measure_bbox_tight(cut).expect("bbox");
    [
        bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2],
    ]
}

fn same_box(got: [f64; 6], want: [f64; 6]) -> bool {
    (0..6).all(|k| (got[k] - want[k]).abs() < 1e-3)
}

// Value: protects=a STEP export never substitutes one member's geometry for another's (instancing reuses a product only for a verified rigid copy); fails_when=the copy test accepts two solids that agree only at sampled points (vertices, one midpoint per edge, one parameter midpoint per face), so the second loft is written as a moved copy of the first — silently wrong geometry; why_new=every instancing test so far used real copies; seam=none; no_claim=rigid copies with a different sub-shape order (written as themselves, only larger).
#[test]
fn swapped_lofts_are_written_as_themselves_by_both_step_writers() {
    let design = compile(SWAPPED_LOFTS)
        .design
        .expect("the swapped lofts compile");
    let dir = scratch("lofts");
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let root = lower(&design, &mut b).expect("lower");
    let members = b.compound_children(root).expect("members");
    assert_eq!(members.len(), 2, "two members");
    let built: Vec<[f64; 6]> = members.iter().map(|&m| slab_box(&mut b, m)).collect();
    // The fixture really differs where the samples do not look: a is wider at z = 5..15.
    assert!(built[0][3] > built[1][3] + 1.0, "{built:?}");

    let plain = dir.join("towers.step");
    b.write_step(root, &plain).expect("write STEP");
    let named = dir.join("towers_named.step");
    let tree = NamedNode {
        name: "towers".into(),
        children: vec![
            NamedNode {
                name: "a".into(),
                children: vec![],
            },
            NamedNode {
                name: "b".into(),
                children: vec![],
            },
        ],
    };
    b.write_step_named(root, &tree, &named)
        .expect("write named STEP");
    for path in [&plain, &named] {
        let bodies = b.import_step_bodies(path).expect("read STEP back");
        assert_eq!(bodies.len(), 2, "{}: two bodies", path.display());
        let back: Vec<[f64; 6]> = bodies.iter().map(|(h, _)| slab_box(&mut b, *h)).collect();
        // Each member read back as its own geometry (in either order).
        for (i, want) in built.iter().enumerate() {
            assert!(
                back.iter().any(|got| same_box(*got, *want)),
                "{}: member {i} {want:?} is not in the file (read back {back:?})",
                path.display()
            );
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}
