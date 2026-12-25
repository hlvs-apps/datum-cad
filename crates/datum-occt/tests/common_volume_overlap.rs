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

mod common;
use common::{quads_of_boxes, stl_of_quads, Quad};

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

/// An L around the corner (`side`, `side`), `gap` away from both its walls.
fn bracket(b: &mut OcctBackend, side: f64, gap: f64) -> Handle {
    let foot = block(b, [-30.0, side + gap, 0.0], [60.0, 5.0, 20.0]);
    let wall = block(b, [side + gap, -30.0, 0.0], [5.0, 60.0, 20.0]);
    b.fuse(foot, wall).expect("bracket")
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
    refused_or(b.common_volume(hollow, in_cavity), "a cavity", 0.0);
}

/// [`refused`]; or, by the Rust kernel, which takes a mesh with a cavity for the solid it is, the right volume.
fn refused_or(measured: Result<f64, GeometryError>, why: &str, right: f64) {
    match measured {
        Ok(v) if !cfg!(feature = "opencascade") => {
            assert!((v - right).abs() < 1e-6, "{v}, not {right}");
        }
        measured => refused(measured, why),
    }
}

/// Four-sided faces, counterclockwise seen from outside, as one STL, read back.
fn mesh_of_quads(b: &mut OcctBackend, name: &str, quads: &[Quad]) -> Handle {
    let any = block(b, [0.0; 3], [1.0; 3]);
    as_stl(b, name, any, |_| stl_of_quads(quads))
}

/// Boxes (corner, size, whether they face inwards) as one STL, read back.
fn mesh_of(b: &mut OcctBackend, name: &str, boxes: &[([f64; 3], [f64; 3], bool)]) -> Handle {
    mesh_of_quads(b, name, &quads_of_boxes(boxes))
}

// Value: protects=what the volume of a mesh counts twice is found among its own surfaces, bodies that
// touch along whole edges are told apart, and a mesh whose volume adds up from no bodies is an error;
// fails_when=a mesh is taken for one body (two that cross read their sum), the test for a surface
// inside another looks at one vertex only (a cross: none of either lies in the other), a cavity counts
// as a body that overlaps, a surface that faces inwards outside any material lowers the volume unseen,
// two blocks that stand face to face are refused, or two that overlap at an edge they share are paired
// up; why_new=the meshes above are one body each; seam=counts_once, mesh_surfaces,
// material_pairs; no_claim=bodies of one mesh that overlap and share an edge (refused)
#[test]
fn the_surfaces_of_one_mesh_are_bodies_to_its_volume() {
    let mut b = OcctBackend::new();
    let cube = ([0.0; 3], [10.0; 3], false);
    let shared = |b: &mut OcctBackend, name: &str, boxes: &[([f64; 3], [f64; 3], bool)]| {
        let h = mesh_of(b, name, boxes);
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
        // Two cavities that share a corner, and one that a corner of the outside touches.
        (
            "pores",
            vec![
                hollow[0],
                ([5.0; 3], [5.0; 3], true),
                ([10.0; 3], [5.0; 3], true),
            ],
            0.0,
        ),
        ("pierced", vec![hollow[0], ([0.0; 3], [5.0; 3], true)], 0.0),
        (
            "held",
            [&hollow[..], &[([8.0; 3], [4.0; 3], false)]].concat(),
            0.0,
        ),
    ] {
        let v = shared(&mut b, name, &boxes).expect("measured");
        assert!((v - want).abs() < 1e-6, "{name}: {v} (want {want})");
    }
    // (Between x = 15 and 20 the block stands in the wall.)
    let beside = [&hollow[..], &[([15.0, 0.0, 0.0], [10.0; 3], false)]].concat();
    let beside = shared(&mut b, "beside a cavity", &beside);
    refused_or(beside, "bodies that overlap beside a cavity", 500.0);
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
    let inside_out = mesh_of(&mut b, "inside out", &[([0.0; 3], [10.0; 3], true)]);
    assert_eq!(b.interference_within(inside_out).expect("one body"), []);
}

/// Discs with `n` sides (radius, from z, to z, whether they face inwards), askew, as one STL: their
/// ends are fans of long thin triangles.
fn fans(b: &mut OcctBackend, name: &str, n: usize, discs: &[(f64, f64, f64, bool)]) -> Handle {
    let mut quads = Vec::new();
    for &(radius, low, high, inwards) in discs {
        let at = |k: usize, z: f64| {
            let turn = std::f64::consts::TAU * (k % n) as f64 / n as f64;
            let (x, y) = (radius * turn.cos(), radius * turn.sin());
            [x, 0.96 * y - 0.28 * z, 0.28 * y + 0.96 * z]
        };
        let from = quads.len();
        for k in 0..n {
            quads.push([at(k, low), at(k + 1, low), at(k + 1, high), at(k, high)]);
        }
        for k in (1..n - 2).step_by(2) {
            quads.push([at(0, high), at(k, high), at(k + 1, high), at(k + 2, high)]);
            quads.push([at(0, low), at(k + 2, low), at(k + 1, low), at(k, low)]);
        }
        if inwards {
            quads[from..].iter_mut().for_each(|quad| quad.reverse());
        }
    }
    mesh_of_quads(b, name, &quads)
}

/// The area of such a disc of radius 1.
fn fan_area(n: usize) -> f64 {
    0.5 * n as f64 * (std::f64::consts::TAU / n as f64).sin()
}

// Value: protects=three round bars of an STL that overlap only in pairs share nothing at all three, and
// the boxes of what each two share say so; fails_when=such a box is where both bars can be (the three
// meet in the middle): `volume` of a triangle of bars is "between 23810.5 and 24507.3 mm³", and a bound
// between the two is INDETERMINATE; why_new=issue #75; seam=shared_box; no_claim=bars with curved faces
#[test]
fn what_two_round_meshes_share_has_a_tight_box() {
    let mut b = OcctBackend::new();
    let bar = fans(&mut b, "bar", 100, &[(5.0, -55.0, 55.0, false)]);
    // Its axis into X.
    let bar = b
        .rotate(bar, 1.0, 0.0, 0.0, -(0.28_f64.atan2(0.96)))
        .expect("upright");
    let bar = b
        .rotate(bar, 0.0, 1.0, 0.0, std::f64::consts::FRAC_PI_2)
        .expect("lying");
    let bars: Vec<Handle> = (0..3)
        .map(|k| {
            let turn = std::f64::consts::TAU * f64::from(k) / 3.0;
            let out = [turn.sin() * 26.0, -turn.cos() * 26.0, 0.0];
            b.locate(bar, [0.0, 0.0, 1.0], turn, out).expect("placed")
        })
        .collect();
    let all = b.compound(&bars).expect("compound");
    let pairs = b.volume_overlaps(all).expect("told");
    assert_eq!(pairs.len(), 3, "{pairs:?}");
    for pair in &pairs {
        // (Two bars of radius 5 that cross at 60 degrees: 16/3 r³ / sin 60°.)
        let want = 16.0 / 3.0 * 125.0 / (std::f64::consts::PI / 3.0).sin();
        assert!((pair.volume - want).abs() < 0.01 * want, "{pair:?}");
        let [low, high] = pair.within;
        for k in 0..3 {
            assert!(low[k] < pair.at[k] && pair.at[k] < high[k], "{pair:?}");
            assert!(high[k] - low[k] < 25.0, "{pair:?}");
        }
    }
    let apart =
        |x: [[f64; 3]; 2], y: [[f64; 3]; 2]| (0..3).any(|k| x[0][k] > y[1][k] || y[0][k] > x[1][k]);
    for (i, j) in [(0, 1), (0, 2), (1, 2)] {
        assert!(apart(pairs[i].within, pairs[j].within), "{pairs:?}");
    }
}

// Value: protects=the volume of a mesh of many long triangles is told as fast as before anything was
// asked about what its bodies share; fails_when=one body is measured against itself (20,000
// triangles: minutes instead of a second), or a measurement of two such meshes has no limit in time
// and memory; why_new=the meshes above have a few triangles; seam=add_mesh_pieces, MOST_VISITS;
// no_claim=how long it takes (a test that hangs says it)
#[test]
fn a_mesh_of_long_triangles_does_not_take_forever() {
    let mut b = OcctBackend::new();
    let disc = fans(&mut b, "disc", 6000, &[(50.0, 0.0, 5.0, false)]);
    assert_eq!(b.volume_overlaps(disc).expect("one body"), []);
    let less = fans(&mut b, "less", 1000, &[(50.0, 0.0, 5.0, false)]);
    let moved = b.translate(less, 10.0, 0.0, 1.0).expect("moved");
    let (volume, error) = b.overlap(less, moved).expect("measured");
    // (Between the disc itself and nothing; or it does not say.)
    assert!(
        error > 1e3 || (20000.0..39270.0).contains(&volume),
        "{volume} {error}"
    );
    // A boolean with a cylinder that stands on it would take a minute and 6 GB.
    let pin = b.cylinder(20.0, 10.0).expect("pin");
    let turn = 0.28_f64.atan2(0.96);
    let pin = b.rotate(pin, 1.0, 0.0, 0.0, turn).expect("askew");
    let pin = b.translate(pin, 0.0, -1.4, 4.8).expect("on it");
    let both = b.compound(&[disc, pin]).expect("compound");
    let pairs = b.volume_overlaps(both).expect("told");
    for p in &pairs {
        let nothing = p.unknown.is_none() && p.volume <= p.error;
        assert!(nothing && p.error < 0.2, "{pairs:?}");
    }
}

// Value: protects=what two solids share lies between the bounds told by their triangles, for solids of
// every kind: cut, touching, one in the other, nearly in one place; and the bounds are not far apart;
// fails_when=what lies between a curved face and its triangles is left out of them, or counted from
// triangles that do not close; why_new=a round mesh of thousands of long triangles in a cylinder shared
// "between nothing and all of it" (#71); seam=shared_bounds; no_claim=bodies of more than 10,000
// triangles
#[test]
fn triangles_bound_what_curved_solids_share() {
    let mut b = OcctBackend::new();
    let holds = |b: &OcctBackend, name: &str, [x, y]: [Handle; 2], want: f64, slack: f64| {
        let mut wide: f64 = 0.0;
        for (x, y) in [(x, y), (y, x)] {
            let [least, most] = b.shared_bounds(x, y).expect(name);
            assert!(
                least - slack <= want && want <= most + slack,
                "{name}: {least} to {most} (want {want})"
            );
            wide = wide.max(most - least);
        }
        wide
    };
    for (name, x, y, want) in crossing_pairs(&mut b) {
        // (These are known to a hundredth.)
        let wide = holds(&b, name, [x, y], want, 0.01 * want);
        let smaller = b.volume(x).unwrap().min(b.volume(y).unwrap());
        assert!(wide < 0.1 * smaller, "{name}: {wide}");
    }
    // A ball and a pin in the end of a round mesh, askew like that, at any depth and anywhere on it.
    let mesh = fans(&mut b, "end", 300, &[(30.0, 0.0, 12.0, false)]);
    let turn = 0.28_f64.atan2(0.96);
    let mut state = 0x71_u64;
    let mut random = |from: f64, to: f64| {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        from + (to - from) * (state >> 33) as f64 / (1_u64 << 31) as f64
    };
    for case in 0..12 {
        let radius = random(1.0, 8.0);
        let deep = random(0.0, 1.0) * 2.0 * radius.min(5.0);
        let (x, y) = (random(-14.0, 14.0), random(-14.0, 14.0));
        let (body, foot, want) = if case % 2 == 0 {
            let cap = std::f64::consts::PI * deep * deep * (3.0 * radius - deep) / 3.0;
            (b.sphere(2.0 * radius).unwrap(), 12.0 + radius - deep, cap)
        } else {
            let disc = std::f64::consts::PI * radius * radius;
            (
                b.cylinder(2.0 * radius, 25.0).unwrap(),
                12.0 - deep,
                disc * deep,
            )
        };
        let (cos, sin) = (0.96, 0.28);
        let at = [x, cos * y - sin * foot, sin * y + cos * foot];
        let body = b.locate(body, [1.0, 0.0, 0.0], turn, at).expect("placed");
        let name = format!("{case}: radius {radius}, {deep} deep, at {x}, {y}");
        let wide = holds(&b, &name, [mesh, body], want, 1e-6);
        // (Of a pin's wall little lies outside its triangles, of a ball more.)
        let most = if case % 2 == 0 { 5.0 } else { 0.5 };
        assert!(wide < most, "{name}: {wide}");
    }
}

// Value: protects=what two solids share is measured as well far from the origin, where imports in site
// coordinates stand; fails_when=the lines that the triangles are cut along are rounded there: two
// boxes that touch share 350 mm³; why_new=everything else stands at the origin; seam=Overlap;
// no_claim=past 10 km
#[test]
fn what_two_solids_share_does_not_depend_on_where_they_stand() {
    let mut b = OcctBackend::new();
    for at in [[0.0; 3], [5e5, 5.4e6, 100.0], [-5e6, 5e6, 5e6]] {
        let foot = block(&mut b, at, [40.0, 40.0, 5.0]);
        for (up, size, shared) in [
            (5.0, [40.0, 5.0, 40.0], 0.0),
            (3.0, [40.0, 5.0, 40.0], 400.0),
            (1.0, [7.0, 11.0, 2.0], 154.0),
        ] {
            let wall = block(&mut b, [at[0], at[1], at[2] + up], size);
            let (volume, error) = b.overlap(foot, wall).expect("measured");
            assert!((volume - shared).abs() < 1e-2, "{at:?} {up}: {volume}");
            assert!(error < 1e-2, "{at:?} {up}: {error}");
        }
    }
}

// Value: protects=the bodies of a round mesh that touch, overlap or lie in each other are measured on
// their triangles, as exactly as a boolean would; fails_when=the kernel intersects them: 2,900
// triangles take 30 s and 4 GB, 5,800 end in an error; or a closed can of 5,800 is refused as if its
// cavity were none; why_new=the disc above is one body, and its measurement may say nothing;
// seam=flat_common, Grid; no_claim=a round mesh against a curved solid (above)
#[test]
fn the_bodies_of_a_round_mesh_are_measured_on_their_triangles() {
    let mut b = OcctBackend::new();
    let area = 144.0 * fan_area(400);
    let disc = (25.0, 0.0, 20.0, false);
    for (name, n, other, shared) in [
        ("stands on it", 400, (12.0, 20.0, 40.0, false), 0.0),
        ("the same on top", 400, (25.0, 20.0, 40.0, false), 0.0),
        ("cavity", 720, (20.0, 5.0, 15.0, true), 0.0),
        ("through", 400, (12.0, 10.0, 40.0, false), 10.0 * area),
        ("within", 400, (12.0, 5.0, 15.0, false), 10.0 * area),
    ] {
        let mesh = fans(&mut b, name, n, &[disc, other]);
        let pairs = b.volume_overlaps(mesh).expect(name);
        assert_eq!(pairs.len(), usize::from(shared > 0.0), "{name}: {pairs:?}");
        for p in &pairs {
            assert!((p.volume - shared).abs() < 1e-2, "{name}: {p:?}");
            assert!(p.error < 1e-2 && p.unknown.is_none(), "{name}: {p:?}");
            let inside = |k: usize| (p.within[0][k]..=p.within[1][k]).contains(&p.at[k]);
            assert!((0..3).all(inside), "{name}: {p:?}");
            let (low, high) = (disc.1.max(other.1), disc.2.min(other.2));
            let middle = [0.0, -0.14 * (low + high), 0.48 * (low + high)];
            let off = |k: usize| (p.at[k] - middle[k]).abs();
            assert!((0..3).all(|k| off(k) < 1e-3), "{name}: {p:?}");
        }
    }
}

// Value: protects=a mesh with a cavity beside another body: what they share is measured on its
// triangles where the other has no curved face; else they share nothing where they are apart, in the
// cavity too, and may share all of the smaller one where they meet; fails_when=boxes that meet are
// enough to refuse it (a bracket 5 mm away: INDETERMINATE), a body in its material counts as apart
// because no surface is near, or what is not known reads as nothing; why_new=no solid can be made of
// such a mesh, so no boolean tells; seam=flat_common, faces_apart, sharing_pairs; no_claim=how much it
// shares with a curved solid
#[test]
fn a_hollow_stl_is_apart_where_its_surface_is() {
    let mut b = OcctBackend::new();
    let hollow = [([0.0; 3], [20.0; 3], false), ([5.0; 3], [10.0; 3], true)];
    let hollow = mesh_of(&mut b, "beside", &hollow);
    let ball = b.sphere(4.0).expect("ball");
    let mut ball_at = |x: f64| b.translate(ball, x, 10.0, 10.0).expect("move");
    let (floating, stuck) = (ball_at(10.0), ball_at(17.5));
    let beside = bracket(&mut b, 20.0, 5.0);
    let touching = bracket(&mut b, 20.0, 0.0);
    let held = block(&mut b, [8.0; 3], [4.0; 3]);
    let filling = block(&mut b, [5.0; 3], [10.0; 3]);
    let inside = block(&mut b, [1.0; 3], [2.0; 3]);
    let around = block(&mut b, [-5.0; 3], [30.0; 3]);
    let through = block(&mut b, [15.0, 0.0, 0.0], [10.0; 3]);
    for (name, body, shared) in [
        ("beside", beside, Some(0.0)),
        ("in the cavity", held, Some(0.0)),
        ("filling the cavity", filling, Some(0.0)),
        ("touching", touching, Some(0.0)),
        ("in the material", inside, Some(8.0)),
        ("around", around, Some(7000.0)),
        ("through", through, Some(500.0)),
        ("a ball in the cavity", floating, Some(0.0)),
        ("a ball in the wall", stuck, None),
    ] {
        let both = b.compound(&[hollow, body]).expect("compound");
        let pairs = b.volume_overlaps(both).expect("measured");
        if let Some(shared) = shared {
            assert_eq!(pairs.len(), usize::from(shared > 0.0), "{name}: {pairs:?}");
            for p in &pairs {
                assert!((p.volume - shared).abs() <= p.error, "{name}: {p:?}");
                assert!(p.error < 1e-2 && p.unknown.is_none(), "{name}: {p:?}");
            }
            continue;
        }
        let smaller = b.volume(body).expect("volume");
        let [pair] = &pairs[..] else {
            panic!("{name}: {pairs:?}");
        };
        if !cfg!(feature = "opencascade") && pair.unknown.is_none() {
            // (The solid with its cavity: then all of the ball is known to be in the wall.)
            assert!((pair.volume - smaller).abs() < 1e-6, "{name}: {pair:?}");
            continue;
        }
        let why = pair.unknown.as_deref().unwrap_or_default();
        assert!(why.contains("a cavity"), "{name}: {pair:?}");
        assert!((pair.volume - pair.error).abs() < 1e-9, "{name}: {pair:?}");
        let most = pair.volume + pair.error;
        assert!((most - smaller).abs() < 1e-6, "{name}: {pair:?}");
        refused(b.interference_within(both), "a cavity");
    }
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

/// What the volume of `x` and `y` together counts twice, and how far that may be off.
fn twice(b: &mut OcctBackend, x: Handle, y: Handle) -> (f64, f64) {
    let both = b.compound(&[x, y]).expect("compound");
    let pairs = b.volume_overlaps(both).expect("measured");
    assert!(pairs.len() < 2, "{pairs:?}");
    pairs.first().map_or((0.0, 0.0), |p| (p.volume, p.error))
}

// Value: protects=the volume of two curved solids that cross never counts what they share twice;
// fails_when=the kernel loses the line in which they cross and an empty common is believed (two
// rings: 0 of 312 mm³), or the nearest points it finds pass for a gap (two spheres 0.5 mm off
// centre: 8 µm); why_new=the checks of a common asked only what it holds, never what it lacks;
// seam=Overlap in solid_common; no_claim=that such a common can be measured closely (most are a
// range), `interference` and `clearance` (they take the kernel's answer)
#[test]
fn the_volume_of_curved_solids_that_cross_misses_nothing() {
    let mut b = OcctBackend::new();
    for (name, x, y, shared) in crossing_pairs(&mut b) {
        let holds = |v: f64, off: f64| (v - shared).abs() < off + 0.01 * shared;
        for (x, y) in [(x, y), (y, x)] {
            let (v, off) = twice(&mut b, x, y);
            assert!(holds(v, off), "{name}: {v} give or take {off}");
        }
    }
}

// Value: protects=a common that lacks a part of what two solids share, or has too much, is not
// believed; fails_when=the kernel splits only some of the faces (a ball with a hollow, in a cone:
// the hollow's part of it counts as material), or gives a corner a tolerance of 1 mm instead of an
// end to a wall (two rods side by side: 30.5 of 34.1 mm³), and only half an operand's volume is asked
// about; why_new=the pairs above lose all they share; seam=Overlap in checked_common;
// no_claim=a part thinner than about a micrometre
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
        let (v, off) = twice(&mut b, x, y);
        assert!(
            (v - shared).abs() < off + 0.05,
            "{name}: {v} give or take {off}"
        );
    }
}

// Value: protects=the check of a common leaves tight fits as they were decided; fails_when=walls in
// one place, a line contact or a clearance of a hundredth reads as a contradiction, or an edge that
// the kernel calls good to 0.27 mm, and that is closed to 0.1, counts as open by the former;
// why_new=the check measures near the faces, where these differ least; seam=Overlap, in_tolerances;
// no_claim=threads (printed_thread.rs)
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
            let (v, _) = twice(&mut b, x, y);
            assert!((v - want).abs() < 1e-3, "{name}: {v} (want {want})");
        }
    }
    let ring = torus(&mut b, 6.0, 2.0);
    let ring = b.translate(ring, -3.25, -7.0, 3.0).expect("moved");
    let ball = b.sphere(8.0).expect("sphere");
    let (v, error) = twice(&mut b, ring, ball);
    // (Integrated in slices.)
    let want = 34.886225543;
    assert!((v - want).abs() < 0.001, "{v}");
    assert!(
        (v - want).abs() < error + 1e-8 && error < 0.02,
        "{v}: {error}"
    );
}

// Value: protects=the measurement that what a volume counts twice is held against: it finds the
// known volume to within the error it reports, and that error is small; fails_when=the bulge of a
// curved face over its triangles is left out (a ball reads its polyhedron), surfaces that coincide count as open or not at all, a cavity counts as
// material, or where the shapes stand changes what they share; why_new=the booleans it judges have no
// other judge; seam=Overlap; no_claim=meshes, and pairs the kernel gets wrong (discharge.rs)
#[test]
fn what_two_solids_share_is_measured_without_a_boolean() {
    use std::f64::consts::PI;
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0; 3], [10.0; 3]);
    let half = block(&mut b, [5.0, 0.0, 0.0], [10.0; 3]);
    let beside = block(&mut b, [10.0, 0.0, 0.0], [10.0; 3]);
    let ball = b.sphere(20.0).expect("sphere");
    let moved = b.translate(ball, 0.0, 12.0, 0.0).expect("moved");
    let touching = b.translate(ball, 0.0, 0.0, 20.0).expect("moved");
    let core = b.sphere(8.0).expect("sphere");
    let void = b.sphere(12.0).expect("sphere");
    let hollow = b.cut(ball, void).expect("hollow");
    let rod = b.cylinder(10.0, 40.0).expect("cylinder");
    let rod = b.translate(rod, 0.0, 0.0, -20.0).expect("moved");
    let across = b.rotate(rod, 1.0, 0.0, 0.0, PI / 2.0).expect("turned");
    let turned = b.rotate(rod, 0.0, 0.0, 1.0, 0.3).expect("turned");
    let sleeve = b.cylinder(16.0, 20.0).expect("cylinder");
    let sleeve = b.cut(sleeve, rod).expect("bored");
    let ring = torus(&mut b, 12.0, 3.0);
    let ring_turned = b.rotate(ring, 0.0, 0.0, 1.0, 0.7).expect("turned");
    let table = block(&mut b, [-30.0, -30.0, 9.0], [60.0, 60.0, 5.0]);
    let large = b.sphere(200.0).expect("sphere");
    let large_moved = b.translate(large, 0.0, 0.0, 190.0).expect("moved");
    let room = block(&mut b, [-150.0; 3], [300.0; 3]);
    let whole = |r: f64| 4.0 / 3.0 * PI * r * r * r;
    for (name, x, y, want) in [
        ("boxes", cube, half, 500.0),
        ("face on face", cube, beside, 0.0),
        ("balls", ball, moved, PI * 64.0 * (144.0 + 480.0) / 144.0),
        ("balls in a point", ball, touching, 0.0),
        ("one inside", ball, core, whole(4.0)),
        ("in a hollow", hollow, core, 0.0),
        ("the hollow filled", hollow, void, 0.0),
        (
            "a hollow and all of it",
            hollow,
            ball,
            whole(10.0) - whole(6.0),
        ),
        ("rods across", rod, across, 16.0 / 3.0 * 125.0),
        ("one rod turned", rod, turned, PI * 25.0 * 40.0),
        ("a pin in its bore", sleeve, turned, 0.0),
        ("large balls", large, large_moved, PI * 59000.0 / 12.0),
        ("a large ball in a room", large, room, whole(100.0)),
        (
            "one ring turned",
            ring,
            ring_turned,
            2.0 * PI * PI * 12.0 * 9.0,
        ),
        (
            "a ball through a table",
            ball,
            table,
            PI * (30.0 - 1.0) / 3.0,
        ),
    ] {
        let turn = 131f64.to_radians();
        let mut skew = |h| {
            b.locate(h, [3.0, -1.0, 2.0], turn, [50.0, -7.0, 3.0])
                .expect("placed")
        };
        for (x, y) in [(x, y), (skew(y), skew(x))] {
            let (seen, error) = b.overlap(x, y).expect(name);
            assert!(
                (seen - want).abs() <= error,
                "{name}: {seen} give or take {error} (want {want})"
            );
            assert!(error < 4.0 + 2e-5 * want, "{name}: {error}");
        }
    }
}
