//! `common_volume` of COMPOUNDS against the real kernel. It sums the commons solid by solid
//! (one boolean of two big compounds ran out of memory); that sum is the compounds' common
//! only while no two solids of one operand overlap each other inside the other operand. A
//! `union` compound's members may overlap, and counting their shared volume once per pair
//! over-reports the common — a containment check (`lost = v - common`, the reseat check
//! `common >= fraction * vol`) would then pass on lost material.
//!
//! An imported STL is a compound of triangle FACES, no solid: the solid-by-solid split must
//! measure the volume such a mesh bounds, and refuse (an error, INDETERMINATE upstream) a
//! mesh that bounds none where it meets another body — never skip it as if it were empty.

use datum_core::geom::{GeometryBackend, GeometryError, Handle, ProfileAxis};
use datum_occt::OcctBackend;

fn block(b: &mut OcctBackend, at: [f64; 3], size: [f64; 3]) -> Handle {
    let h = b.box3(size[0], size[1], size[2]).expect("box");
    b.translate(h, at[0], at[1], at[2]).expect("move")
}

// Value: protects=common_volume counts volume shared by two overlapping solids of one compound operand once; fails_when=the pairwise sum counts an operand's internal overlap once per pair (the 1500 mm³ union reads 2000 mm³, more than either operand holds); why_new=no test had an operand whose own solids overlap; seam=none; no_claim=compounds of non-solid shapes.
#[test]
fn overlapping_solids_of_one_operand_are_counted_once() {
    let mut b = OcctBackend::new();
    // Two 10 mm cubes overlapping by half: their union is 15 x 10 x 10 = 1500 mm³.
    let left = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair = b.compound(&[left, right]).expect("compound");
    // A slab covering the whole union, and one covering only its overlap region.
    let slab = block(&mut b, [-1.0, -1.0, -1.0], [17.0, 12.0, 12.0]);
    let middle = block(&mut b, [5.0, -1.0, -1.0], [5.0, 12.0, 12.0]);

    for (x, y) in [(pair, slab), (slab, pair)] {
        let v = b.common_volume(x, y).expect("common");
        assert!(
            (v - 1500.0).abs() < 1e-6,
            "common {v} (want the union's 1500)"
        );
    }
    for (x, y) in [(pair, middle), (middle, pair)] {
        let v = b.common_volume(x, y).expect("common");
        assert!(
            (v - 500.0).abs() < 1e-6,
            "common {v} (want the overlap's 500)"
        );
    }

    // Both operands self-overlapping compounds: the right one is the same pair moved by
    // 2.5 mm in x, so the unions [0,15] and [2.5,17.5] share 12.5 x 10 x 10.
    let left2 = block(&mut b, [2.5, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right2 = block(&mut b, [7.5, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair2 = b.compound(&[left2, right2]).expect("compound");
    let v = b.common_volume(pair, pair2).expect("common");
    assert!((v - 1250.0).abs() < 1e-6, "common {v} (want 1250)");
}

// Value: protects=disjoint solids of a compound still sum solid by solid; fails_when=the overlap grouping fuses or drops solids that only touch, or changes the per-pair sum; why_new=the overlap case above always fuses; seam=none; no_claim=performance of the grouping on large compounds.
#[test]
fn touching_solids_still_sum_pair_by_pair() {
    let mut b = OcctBackend::new();
    // Two cubes sharing a face (no shared volume) inside one slab.
    let left = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(&mut b, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair = b.compound(&[left, right]).expect("compound");
    let slab = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let v = b.common_volume(pair, slab).expect("common");
    assert!((v - 1000.0).abs() < 1e-6, "common {v}");
}

/// `shape` written to STL (ASCII, a triangle mesh) — its text changed by `edit` — and read
/// back: what `import_geometry` of an `.stl` lowers to, a compound of triangle faces with NO
/// solid.
fn as_stl(
    b: &mut OcctBackend,
    name: &str,
    shape: Handle,
    edit: impl FnOnce(String) -> String,
) -> Handle {
    let path =
        std::env::temp_dir().join(format!("datum_occt_cv_{name}_{}.stl", std::process::id()));
    b.write_stl(shape, &path, 0.1).expect("write stl");
    let text = std::fs::read_to_string(&path).expect("read stl");
    std::fs::write(&path, edit(text)).expect("rewrite stl");
    let (h, _) = b.import_stl(&path).expect("import stl");
    let _ = std::fs::remove_file(&path);
    assert_eq!(
        b.survey(h).expect("survey").solids,
        0,
        "premise: an imported STL holds no solid"
    );
    h
}

fn stl_block(b: &mut OcctBackend, name: &str, at: [f64; 3], size: [f64; 3]) -> Handle {
    let h = block(b, at, size);
    as_stl(b, name, h, |t| t)
}

/// The ASCII STL `text` without the lines of its first facet: a mesh with a hole.
fn drop_first_facet(text: String) -> String {
    let at = text.find("facet normal").expect("a facet");
    let start = text[..at].rfind('\n').map_or(0, |i| i + 1);
    let close = at + text[at..].find("endfacet").expect("its end");
    let end = close
        + text[close..]
            .find('\n')
            .map_or(text.len() - close, |i| i + 1);
    format!("{}{}", &text[..start], &text[end..])
}

// Value: protects=interference(x) measures the overlap of an imported STL member; fails_when=the per-solid split skips the mesh (it has no TopAbs_SOLID), reports no pair and `interference(x) <= 0` passes on a 500 mm³ overlap; why_new=no test gave the split a non-solid member; seam=import_stl reads a compound of triangle faces; no_claim=open or hollow meshes (below).
#[test]
fn interference_within_measures_an_stl_member() {
    let mut b = OcctBackend::new();
    let mesh = stl_block(&mut b, "within", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let solid = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let layout = b.compound(&[mesh, solid]).expect("compound");
    let pairs = b.interference_within(layout).expect("measured");
    assert_eq!(pairs.len(), 1, "{pairs:?}");
    assert!((pairs[0].volume - 500.0).abs() < 1e-6, "{pairs:?}");
    assert_eq!((pairs[0].a.clone(), pairs[0].b.clone()), (vec![0], vec![1]));
}

// Value: protects=the solid-by-solid common_volume measures an STL operand; fails_when=the mesh contributes no solid to the pairwise sum and the common reads 0 (an assembly collision of an STL member with a multi-solid member passes); why_new=the compound tests above hold solids only; seam=common_volume's pairwise branch; no_claim=the shared volume's centre.
#[test]
fn common_volume_measures_an_stl_against_several_solids() {
    let mut b = OcctBackend::new();
    let mesh = stl_block(&mut b, "several", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let half = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let far = block(&mut b, [30.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let two = b.compound(&[half, far]).expect("compound");
    for (x, y) in [(mesh, two), (two, mesh)] {
        let v = b.common_volume(x, y).expect("common");
        assert!((v - 500.0).abs() < 1e-6, "common {v} (want 500)");
    }
}

// Value: protects=the common of an STL and ONE solid is the volume they share; fails_when=the whole-shape boolean runs on the triangle faces: its result is faces, whose divergence integral is no volume (411.76 for a 500 mm³ overlap, 0 for a solid wholly inside the mesh); why_new=no test measured a mesh operand; seam=the single-solid shortcut of common_volume; no_claim=meshes of curved (faceted) surfaces.
#[test]
fn common_volume_of_an_stl_and_one_solid_is_the_shared_volume() {
    let mut b = OcctBackend::new();
    let mesh = stl_block(&mut b, "one", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let half = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let inner = block(&mut b, [3.0, 2.0, 1.0], [4.0, 4.0, 4.0]);
    for (x, y, want) in [
        (mesh, half, 500.0),
        (half, mesh, 500.0),
        (mesh, inner, 64.0),
    ] {
        let v = b.common_volume(x, y).expect("common");
        assert!((v - want).abs() < 1e-6, "common {v} (want {want})");
    }
    // Moved: the mesh's faces carry the compound's location.
    let moved = b.translate(mesh, 100.0, 0.0, 0.0).expect("move");
    let there = block(&mut b, [105.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let v = b.common_volume(moved, there).expect("common");
    assert!((v - 500.0).abs() < 1e-6, "common {v} (want 500)");
}

// Value: protects=a solid wholly inside an STL has no clearance; fails_when=the inside test classifies against the mesh's solids only (it has none), so the 1 mm boundary gap reads as clearance; why_new=separation was tested on solids only; seam=holds_inside; no_claim=the gap of two bodies apart (unchanged).
#[test]
fn separation_is_zero_for_a_solid_inside_an_stl() {
    let mut b = OcctBackend::new();
    let mesh = stl_block(&mut b, "inside", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let inner = block(&mut b, [3.0, 2.0, 1.0], [4.0, 4.0, 4.0]);
    for (x, y) in [(mesh, inner), (inner, mesh)] {
        let d = b.separation(x, y).expect("separation");
        assert!(d == 0.0, "separation {d} (want 0: inside)");
    }
    let apart = block(&mut b, [20.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let d = b.separation(mesh, apart).expect("separation");
    assert!((d - 10.0).abs() < 1e-6, "separation {d} (want 10)");
}

/// The measurement failed (INDETERMINATE upstream), naming why.
fn refused<T: std::fmt::Debug>(r: Result<T, GeometryError>, why: &str) {
    match r {
        Err(e) => assert!(
            e.message.contains(why),
            "refused, but not for `{why}`: {e:?}"
        ),
        Ok(v) => panic!("measured {v:?}, want an error (`{why}`)"),
    }
}

// Value: protects=an open mesh (it bounds no volume) is never measured as clear where it meets a body; fails_when=its faces are skipped or their divergence integral is taken as a volume; why_new=the closed-mesh tests above never reach the unmeasurable case; seam=a piece without a solid; no_claim=repairing the mesh.
#[test]
fn an_open_stl_is_never_measured_as_clear_where_it_meets_a_body() {
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let open = as_stl(&mut b, "open", cube, drop_first_facet);
    let half = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let inner = block(&mut b, [3.0, 2.0, 1.0], [4.0, 4.0, 4.0]);
    let far = block(&mut b, [30.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    for (x, y) in [(open, half), (half, open), (open, inner)] {
        refused(b.common_volume(x, y), "bounds no volume");
    }
    let near = b.compound(&[open, half]).expect("compound");
    refused(b.interference_within(near), "bounds no volume");
    refused(b.separation(open, inner), "bounds no volume");
    // Apart from every other body it still measures: nothing can be shared there.
    assert_eq!(b.common_volume(open, far).expect("common"), 0.0);
    let spread = b.compound(&[open, far]).expect("compound");
    assert!(b.interference_within(spread).expect("measured").is_empty());
    let d = b.separation(open, far).expect("separation");
    assert!((d - 20.0).abs() < 1e-6, "separation {d} (want 20)");
}

// Value: protects=a hollow mesh's cavity is never counted as material; fails_when=each closed surface of the mesh becomes a solid of its own and a body in the cavity reads a 64 mm³ overlap (or, fused, a containment check passes on void); why_new=the other meshes are one closed surface; seam=nested surfaces of one mesh; no_claim=measuring hollow meshes (they are refused).
#[test]
fn a_hollow_stl_is_never_measured_with_its_cavity_as_material() {
    let mut b = OcctBackend::new();
    let outer = block(&mut b, [0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
    let void = block(&mut b, [5.0, 5.0, 5.0], [10.0, 10.0, 10.0]);
    let hollow = b.cut(outer, void).expect("hollow");
    let hollow = as_stl(&mut b, "hollow", hollow, |t| t);
    let in_cavity = block(&mut b, [8.0, 8.0, 8.0], [4.0, 4.0, 4.0]);
    refused(b.common_volume(hollow, in_cavity), "a cavity");
}

/// Boxes (corner, size, whether they face inwards) as one STL, read back.
fn mesh_of(b: &mut OcctBackend, name: &str, boxes: &[([f64; 3], [f64; 3], bool)]) -> Handle {
    let mut text = String::from("solid s\n");
    for (at, size, inwards) in boxes {
        let corner = |k: usize| [0, 1, 2].map(|c| at[c] + size[c] * f64::from(k as u8 >> c & 1));
        for quad in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            for mut t in [[quad[0], quad[1], quad[2]], [quad[0], quad[2], quad[3]]] {
                if *inwards {
                    t.swap(1, 2);
                }
                text += "facet normal 0 0 0\nouter loop\n";
                for [x, y, z] in t.map(corner) {
                    text += &format!("vertex {x} {y} {z}\n");
                }
                text += "endloop\nendfacet\n";
            }
        }
    }
    text += "endsolid s\n";
    let any = block(b, [0.0; 3], [1.0; 3]);
    as_stl(b, name, any, |_| text)
}

// Value: protects=what the volume of a mesh counts twice is found among its own surfaces, bodies that
// touch along whole edges are told apart, and a mesh whose volume adds up from no bodies is an error;
// fails_when=a mesh is taken for one body (two that cross read their sum), the test for a surface
// inside another looks at one vertex only (a cross: none of either lies in the other), a cavity counts
// as a body that overlaps, a surface that faces inwards outside any material lowers the volume unseen,
// two blocks that stand face to face are refused, or two that overlap at an edge they share are paired
// up; why_new=`interference_within` names no pair inside a mesh; seam=mesh_surfaces, material_pairs,
// cavities_in_material; no_claim=bodies of one mesh that overlap and share an edge (refused)
#[test]
fn the_surfaces_of_one_mesh_are_bodies_to_its_volume() {
    let mut b = OcctBackend::new();
    let cube = ([0.0; 3], [10.0; 3], false);
    let shared = |b: &mut OcctBackend, name: &str, boxes: &[([f64; 3], [f64; 3], bool)]| {
        let h = mesh_of(b, name, boxes);
        assert_eq!(b.interference_within(h).expect("one body"), []);
        b.volume_overlaps(h).map(|pairs| {
            assert!(
                pairs.iter().all(|p| p.a != p.b),
                "one name for two: {pairs:?}"
            );
            pairs.iter().map(|p| p.volume).sum::<f64>()
        })
    };
    let hollow = [([0.0; 3], [20.0; 3], false), ([5.0; 3], [10.0; 3], true)];
    for (name, boxes, want) in [
        ("single", vec![cube], 0.0),
        (
            "apart",
            vec![cube, ([20.0, 0.0, 0.0], [10.0; 3], false)],
            0.0,
        ),
        (
            "touch",
            vec![cube, ([10.0, 2.0, 2.0], [5.0; 3], false)],
            0.0,
        ),
        // The same triangles where they meet, or only the corners of an edge.
        (
            "face",
            vec![cube, ([10.0, 0.0, 0.0], [5.0, 10.0, 10.0], false)],
            0.0,
        ),
        (
            "along",
            vec![cube, ([10.0, 10.0, 0.0], [10.0; 3], false)],
            0.0,
        ),
        (
            "four",
            [[0.0, 0.0], [10.0, 0.0], [0.0, 10.0], [10.0, 10.0]]
                .map(|[x, y]| ([x, y, 0.0], [10.0; 3], false))
                .to_vec(),
            0.0,
        ),
        (
            "face and half",
            vec![
                cube,
                ([10.0, 0.0, 0.0], [10.0; 3], false),
                ([15.0, 1.0, 1.0], [10.0; 3], false),
            ],
            405.0,
        ),
        (
            "half",
            vec![cube, ([5.0, 1.0, 1.0], [10.0; 3], false)],
            405.0,
        ),
        (
            "cross",
            vec![cube, ([3.0, -5.0, 2.0], [4.0, 20.0, 5.0], false)],
            200.0,
        ),
        ("inside", vec![cube, ([3.0; 3], [4.0; 3], false)], 64.0),
        ("cavity", hollow.to_vec(), 0.0),
        (
            "held",
            [&hollow[..], &[([8.0; 3], [4.0; 3], false)]].concat(),
            0.0,
        ),
    ] {
        let v = shared(&mut b, name, &boxes).expect("measured");
        assert!((v - want).abs() < 1e-6, "{name}: {v} (want {want})");
    }
    for (name, boxes, why) in [
        (
            "out",
            vec![cube, ([20.0, 0.0, 0.0], [5.0; 3], true)],
            "faces inwards",
        ),
        (
            "through",
            vec![cube, ([5.0, 1.0, 1.0], [8.0; 3], true)],
            "faces inwards",
        ),
        (
            "edge",
            vec![cube, ([0.0; 3], [10.0, 5.0, 10.0], false)],
            "export the bodies apart",
        ),
    ] {
        refused(shared(&mut b, name, &boxes), why);
    }
    // What a mesh with a cavity shares with another body is not known.
    let hollow = mesh_of(&mut b, "beside", &hollow);
    let near = block(&mut b, [15.0, 0.0, 0.0], [10.0; 3]);
    let both = b.compound(&[hollow, near]).expect("compound");
    refused(b.volume_overlaps(both), "a cavity");
}

// Value: protects=how far a shared volume may be off says when two solids may as well only touch;
// fails_when=a sliver thinner than a shape may deviate from its own surface counts as material twice
// for certain, or a real overlap as none; why_new=the volume of a common came without its error;
// seam=checked_common; no_claim=fuzzy commons
#[test]
fn a_sliver_between_two_solids_may_be_nothing() {
    let mut b = OcctBackend::new();
    let left = block(&mut b, [0.0; 3], [10.0; 3]);
    for (depth, sliver) in [(0.0005, true), (0.01, false)] {
        let right = block(&mut b, [10.0 - depth, 0.0, 0.0], [10.0; 3]);
        let both = b.compound(&[left, right]).expect("compound");
        let pairs = b.volume_overlaps(both).expect("measured");
        assert_eq!(pairs.len(), 1, "{pairs:?}");
        let (volume, error) = (pairs[0].volume, pairs[0].error);
        assert!((volume - 100.0 * depth).abs() < 1e-6, "{pairs:?}");
        assert_eq!(error == volume, sliver, "{pairs:?}");
        assert!(sliver || error < 1e-6 * volume, "{pairs:?}");
    }
}

/// A ring about Z: a circle of radius `tube` whose centre runs at `radius`.
fn torus(b: &mut OcctBackend, radius: f64, tube: f64) -> Handle {
    let circle = datum_core::geom::circle_outline((radius, 0.0), tube).to_vec();
    let face = b.profile_outline(&circle).expect("circle");
    b.revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
        .expect("ring")
}

/// Two solids by name, and the volume they share (mm³), known without the kernel.
fn crossing_pairs(b: &mut OcctBackend) -> Vec<(&'static str, Handle, Handle, f64)> {
    let turn = |b: &mut OcctBackend, h: Handle, axis: [f64; 3], degrees: f64, by: [f64; 3]| {
        b.locate(h, axis, degrees.to_radians(), by).expect("placed")
    };
    let ring = torus(b, 8.0, 3.0);
    // (Turned by a degree they share a little more than upright: 311.4.)
    let above = turn(b, ring, [1.0, 0.0, 0.0], 1.0, [0.0, 0.0, 4.0]);
    let rod = b.cylinder(8.0, 14.0).expect("cylinder");
    let leaning = turn(b, rod, [1.0, 0.0, 0.0], 0.1, [0.0, 0.5, 0.0]);
    let beside = turn(b, rod, [0.0; 3], 0.0, [0.01, 0.0, 0.0]);
    let ball = b.sphere(8.0).expect("sphere");
    let post = b.cylinder(10.0, 10.0).expect("cylinder");
    let post = turn(b, post, [0.0; 3], 0.0, [0.1, 5.0, -5.0]);
    let globe = b.sphere(30.0).expect("sphere");
    let turned = turn(b, globe, [0.0, 1.0, 0.0], 90.0, [0.0, 0.5, 0.0]);
    // (The box they share is 81 x 81 x 0.07 mm.)
    let wire = torus(b, 40.0, 0.5);
    let lifted = turn(b, wire, [0.0; 3], 0.0, [0.01, -0.3176, 0.93475]);
    vec![
        ("rings", ring, above, 312.0),
        ("rods", leaning, beside, 650.0),
        ("ball on a post", ball, post, 113.5),
        ("globes", globe, turned, 13783.8),
        ("wires", wire, lifted, 1.955),
    ]
}

// Value: protects=two curved solids that cross are never said to share nothing, by any of the
// questions asked of them; fails_when=the kernel loses the line in which they cross and an empty
// common is believed (two rings: 0 of 312 mm³, so `interference <= 0` and a volume of both passed),
// or the nearest points it finds pass for a gap (two spheres 0.5 mm off centre: 8 µm); why_new=the
// checks of a common asked only what it holds, never what it lacks; seam=contradicts_lines in
// checked_common, apart_by and separation_of; no_claim=that such a common can be measured (most are
// an error, INDETERMINATE upstream)
#[test]
fn curved_solids_that_cross_are_never_apart() {
    let mut b = OcctBackend::new();
    for (name, x, y, shared) in crossing_pairs(&mut b) {
        let near = |v: f64| (v - shared).abs() < 0.01 * shared;
        for (x, y) in [(x, y), (y, x)] {
            if let Ok(v) = b.common_volume(x, y) {
                assert!(near(v), "{name}: {v} (want {shared})");
            }
            let both = b.compound(&[x, y]).expect("compound");
            let within = [b.interference_within(both), b.volume_overlaps(both)];
            for pairs in within.into_iter().flatten() {
                let v: f64 = pairs.iter().map(|p| p.volume).sum();
                assert!(near(v), "{name}: {pairs:?} (want {shared})");
            }
            let gap = b.separation(x, y).expect("separation");
            assert!(gap < 1e-7, "{name}: {gap}");
            assert!(!b.separation_exceeds(x, y, 1e-6).expect("asked"), "{name}");
        }
    }
}

// Value: protects=a common that lacks a part of what two solids share, or has too much, is not
// believed; fails_when=the kernel splits only some of the faces (a ball with a hollow, in a cone:
// the hollow's part of it counts as material), or gives a corner a tolerance of 1 mm instead of an
// end to a wall (two rods side by side: 30.5 of 34.1 mm³), and only half an operand's volume is asked
// about; why_new=the pairs above lose all they share; seam=contradicts_lines and hidden_in_gaps in
// checked_common; no_claim=a part much smaller than the box the two reach into
#[test]
fn a_common_with_a_part_wrong_is_not_believed() {
    let mut b = OcctBackend::new();
    let outside = b.sphere(8.0).expect("sphere");
    let inside = b.sphere(4.0).expect("sphere");
    let hollow = b.cut(outside, inside).expect("hollow");
    let cone = b.cone(20.0, 24.0, 14.0).expect("cone");
    let cone = b
        .locate(
            cone,
            [0.0, 0.0, 1.0],
            10f64.to_radians(),
            [2.563725593150714, -12.0, -5.0],
        )
        .expect("placed");
    let rod = b.cylinder(6.0, 6.0).expect("cylinder");
    let leaning = b
        .rotate(rod, 1.0, 0.0, 0.0, 0.003f64.to_radians())
        .expect("turned");
    let beside = b
        .translate(leaning, -0.009457136825325594, 4.0, 0.5)
        .expect("moved");
    for (name, x, y, shared) in [
        ("hollow", hollow, cone, 53.195),
        ("rods", rod, beside, 34.076),
    ] {
        if let Ok(v) = b.common_volume(x, y) {
            assert!((v - shared).abs() < 0.05, "{name}: {v} (want {shared})");
        }
    }
}

// Value: protects=the check of a common leaves tight fits as they were decided; fails_when=walls in
// one place, a line contact or a clearance of a hundredth reads as a contradiction, or an edge that
// the kernel calls good to 0.27 mm, and that is closed to 0.1, counts as open by the former;
// why_new=the check asks near the faces, where these differ least; seam=contradicts_lines,
// hidden_in_gaps; no_claim=threads (printed_thread.rs)
#[test]
fn tight_curved_fits_stay_decided() {
    let mut b = OcctBackend::new();
    let block = block(&mut b, [-10.0, -10.0, 0.0], [20.0, 20.0, 10.0]);
    let bore = b.cylinder(10.0, 10.0).expect("cylinder");
    let plate = b.cut(block, bore).expect("bored");
    let ball = b.sphere(10.0).expect("sphere");
    let mut pin = |d: f64, at: [f64; 3]| {
        let h = b.cylinder(d, 10.0).expect("cylinder");
        b.locate(h, [0.0, 0.0, 1.0], 0.3, at).expect("placed")
    };
    let ring = |r: f64| std::f64::consts::PI * 10.0 * (r * r - 25.0);
    let (press, fit, loose) = (
        pin(10.02, [0.0; 3]),
        pin(10.0, [0.0; 3]),
        pin(9.98, [0.0; 3]),
    );
    let beside = pin(10.0, [10.0, 0.0, -5.0]);
    for (name, x, y, want) in [
        ("press fit", plate, press, ring(5.01)),
        ("the same wall", plate, fit, 0.0),
        ("clearance", plate, loose, 0.0),
        ("a point", ball, beside, 0.0),
    ] {
        for (x, y) in [(x, y), (y, x)] {
            let v = b.common_volume(x, y).expect(name);
            assert!((v - want).abs() < 1e-3, "{name}: {v} (want {want})");
        }
    }
    let gap = b.separation(plate, loose).expect("separation");
    assert!((gap - 0.01).abs() < 1e-6, "{gap}");
    let ring = torus(&mut b, 6.0, 2.0);
    let ring = b.translate(ring, -3.25, -7.0, 3.0).expect("moved");
    let ball = b.sphere(8.0).expect("sphere");
    let v = b.common_volume(ring, ball).expect("a loose edge");
    assert!((v - 34.876).abs() < 0.05, "{v}");
}
