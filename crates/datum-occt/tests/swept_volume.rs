//! The volume a solid passes through on a straight move (`swept_volume`): it must have the solid's
//! own surfaces, not a mesh of them, and be exactly that volume.

use std::f64::consts::PI;

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::{OcctBackend, SurfaceType};

/// The solid that `source` emits.
fn built(b: &mut OcctBackend, source: &str) -> Handle {
    let result = compile(source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    lower(&result.design.unwrap(), b).expect("build the design")
}

/// The code and the message with which lowering `source` fails.
fn refused(source: &str) -> (String, String) {
    let result = compile(source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let e = lower(&result.design.unwrap(), &mut OcctBackend::new()).expect_err("must be refused");
    let e = e.into_iter().next().expect("a diagnostic");
    (e.code.unwrap_or_default(), e.message)
}

fn count(b: &mut OcctBackend, h: Handle, kind: SurfaceType) -> usize {
    let types = b.face_surface_types(h).expect("surface types");
    types.into_iter().filter(|t| *t == kind).count()
}

/// Two directions square to `d` and to each other.
fn across(d: [f64; 3]) -> [[f64; 3]; 2] {
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let unit = |a: [f64; 3]| {
        let l = a.iter().map(|x| x * x).sum::<f64>().sqrt();
        a.map(|x| x / l)
    };
    let u = unit(cross(
        d,
        if d[0].abs() < 0.5 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        },
    ));
    [u, unit(cross(d, u))]
}

/// Along `n` x `n` lines through a square of `size` mm round the origin's axis, the swept volume runs
/// from the first place where the line meets `solid` to the last one, `travel` further on. Returns
/// how many lines met it.
fn exact(
    b: &mut OcctBackend,
    solid: Handle,
    swept: Handle,
    d: [f64; 3],
    travel: f64,
    size: f64,
) -> usize {
    const FAR: f64 = 500.0;
    let n = 23;
    let l = d.iter().map(|x| x * x).sum::<f64>().sqrt();
    let d = d.map(|x| x / l);
    let [u, v] = across(d);
    let mut rays = Vec::new();
    for i in 0..n {
        for j in 0..n {
            // Off the symmetry planes, where edges and seams lie.
            let s = size * ((i as f64 + 0.437) / n as f64 - 0.5);
            let t = size * ((j as f64 + 0.391) / n as f64 - 0.5);
            let o: [f64; 3] = std::array::from_fn(|k| s * u[k] + t * v[k] - FAR * d[k]);
            rays.push([o[0], o[1], o[2], d[0], d[1], d[2]]);
        }
    }
    let ends = |hits: &[f64]| {
        let lo = hits.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = hits.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
    };
    let was = b.ray_hits(solid, &rays).expect("lines through the solid");
    let is = b
        .ray_hits(swept, &rays)
        .expect("lines through the swept volume");
    let mut met = 0;
    for (k, (a, c)) in was.iter().zip(&is).enumerate() {
        assert_eq!(a.is_empty(), c.is_empty(), "line {k}: {a:?} against {c:?}");
        if a.is_empty() {
            continue;
        }
        let ((a0, a1), (c0, c1)) = (ends(a), ends(c));
        assert!((a0 - c0).abs() < 1e-6, "line {k} starts at {c0}, not {a0}");
        assert!(
            (a1 + travel - c1).abs() < 1e-6,
            "line {k} ends at {c1}, not {}",
            a1 + travel
        );
        assert!(
            c.iter()
                .all(|t| (t - c0).abs() < 1e-4 || (t - c1).abs() < 1e-4),
            "line {k} meets something inside: {c:?}"
        );
        met += 1;
    }
    met
}

/// `solid` (a datum expression) swept: a valid solid that is exact along every line. Returns the
/// backend and both.
fn swept(solid: &str, d: [f64; 3], travel: f64) -> (OcctBackend, Handle, Handle) {
    let mut b = OcctBackend::new();
    let part = built(
        &mut b,
        &format!("fn main() {{ process fdm; emit {solid}; }}"),
    );
    let s = b.swept_volume(part, d, travel, 0.0).expect("swept volume");
    let survey = b.survey(s).expect("survey");
    assert_eq!(survey.solids, 1);
    assert!(survey.open.is_empty(), "{:?}", survey.open);
    let met = exact(&mut b, part, s, d, travel, 80.0);
    assert!(met > 10, "only {met} lines met {solid}");
    (b, part, s)
}

const DIRECTIONS: [[f64; 3]; 4] = [
    [0.0, 0.0, 1.0],
    [0.0, 0.0, -1.0],
    [1.0, 0.0, 0.0],
    [1.0, 2.0, 3.0],
];

// Value: protects=a sphere sweeps to a capsule of two spheres and one ruled wall with the closed-form volume, whatever the direction; fails_when=the result is a mesh of planes, or a cap or the wall is misplaced; why_new=no test covered swept_volume; seam=GeometryBackend::swept_volume; no_claim=free-form surfaces.
#[test]
fn a_sphere_becomes_a_capsule_of_two_spheres_and_a_wall() {
    for d in DIRECTIONS {
        let (mut b, _, s) = swept("sphere(20mm)", d, 30.0);
        assert_eq!(count(&mut b, s, SurfaceType::Plane), 0, "{d:?}");
        assert!(count(&mut b, s, SurfaceType::Sphere) <= 4, "{d:?}");
        assert!(b.face_count(s).unwrap() <= 7, "{d:?}");
        let want = 4.0 / 3.0 * PI * 1000.0 + PI * 100.0 * 30.0;
        let is = b.volume(s).unwrap();
        assert!((is - want).abs() < 1e-2, "{d:?}: {is}, not {want}");
    }
}

// Value: protects=B-spline faces come out as B-spline faces, not as facets, in a straight and an oblique move; fails_when=a face is triangulated or loses its border; why_new=the closed-form shapes have no free-form surface; seam=GeometryBackend::swept_volume; no_claim=scans of many thousand patches (too slow here).
#[test]
fn spline_faces_stay_spline_faces() {
    let duct = include_str!("fixtures/placed_duct.datum");
    for d in DIRECTIONS {
        let mut b = OcctBackend::new();
        let part = built(&mut b, duct);
        let s = b.swept_volume(part, d, 60.0, 0.0).expect("swept volume");
        assert!(exact(&mut b, part, s, d, 60.0, 90.0) > 20);
        let survey = b.survey(s).unwrap();
        assert!(survey.solids == 1 && survey.open.is_empty());
        // The duct has two planes, its rims. Each can be seen from both ends.
        let planes = count(&mut b, s, SurfaceType::Plane);
        assert!(planes <= 6, "{d:?}: {planes} planes");
        assert!(count(&mut b, s, SurfaceType::BSpline) > 0);
        assert!(b.face_count(s).unwrap() < 40, "{d:?}");
    }
}

// Value: protects=fillets, holes, undercuts and several bodies seen one behind another; fails_when=a hidden border stays, a visible one is lost, or a wall is missing where one part covers another; why_new=the shapes above are convex or tubes; seam=GeometryBackend::swept_volume; no_claim=exact face counts.
#[test]
fn parts_that_cover_each_other_are_exact_along_every_line() {
    let parts = [
        "fillet(box(30mm, 20mm, 14mm), 3mm)",
        "cut(box(30mm, 20mm, 14mm), move(cylinder(8mm, 40mm, datum_z()), 15mm, 10mm, -5mm))",
        "fuse(box(40mm, 30mm, 6mm), move(cylinder(10mm, 30mm, datum_z()), 20mm, 15mm, 0mm), \
         move(sphere(18mm), 20mm, 15mm, 30mm))",
        "rotate(fillet(box(30mm, 20mm, 14mm), 3mm), 1, 0, 0, 20deg)",
        "cone(20mm, 0mm, 25mm, datum_z())",
        // A hole through a ball: the kernel's edge weaves round the hole's own circle.
        "cut(fuse(box(40mm, 30mm, 10mm), move(sphere(20mm), 20mm, 15mm, 10mm)), \
         move(cylinder(7mm, 60mm, datum_z()), 23mm, 15mm, -20mm))",
        // An arc that stands over a flat face.
        "fuse(box(40mm, 30mm, 6mm), move(cylinder(10mm, 20mm, datum_z()), 20mm, 15mm, 0mm), \
         move(cylinder(20mm, 6mm, datum_z()), 36mm, 15mm, 20mm), \
         move(box(20mm, 6mm, 6mm), 18mm, 12mm, 20mm))",
    ];
    std::thread::scope(|scope| {
        for part in parts {
            scope.spawn(move || {
                for d in DIRECTIONS {
                    swept(part, d, 45.0);
                }
            });
        }
    });
}

// Value: protects=the builder in datum source: the swept volume cuts a cavity, leaves as STEP and comes back the same; fails_when=a later boolean or the export does not take the result for a solid; why_new=the tests above stay in the kernel; seam=swept_volume(solid, dx, dy, dz, travel); no_claim=nothing about clearance.
#[test]
fn a_cavity_in_datum_source_survives_step() {
    let mut b = OcctBackend::new();
    let cavity = built(
        &mut b,
        "fn main() { process fdm; let ball = move(sphere(20mm), 20mm, 20mm, 20mm); \
         emit cut(box(40mm, 40mm, 30mm), swept_volume(ball, 0, 0, 2, 25mm)); }",
    );
    // Half a ball at the bottom, a round shaft from its middle up through the top.
    let want = 40.0 * 40.0 * 30.0 - (2.0 / 3.0 * PI * 1000.0 + PI * 100.0 * 10.0);
    let is = b.volume(cavity).unwrap();
    assert!((is - want).abs() < 1e-2, "{is}, not {want}");
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("cavity.step");
    b.write_step(cavity, &path).expect("write STEP");
    let (back, _) = b.import_step(&path).expect("read STEP");
    assert_eq!(b.face_count(back).unwrap(), b.face_count(cavity).unwrap());
    let read = b.volume(back).unwrap();
    assert!((read - is).abs() < 1e-3, "{read} read back, {is} written");
}

// Value: protects=no silent wrong volume: a gap the travel leaves open is refused with the travel that closes it, a zero direction or travel has its own code; fails_when=the hollow is filled without a word; why_new=the refusals are new; seam=E0966 and E0967; no_claim=gaps finer than the search for them.
#[test]
fn a_gap_that_stays_open_is_refused() {
    let part = "cut(box(30mm, 10mm, 30mm), move(box(10mm, 12mm, 10mm), 10mm, -1mm, 10mm))";
    let source = |d: &str| format!("fn main() {{ process fdm; emit swept_volume({part}, {d}); }}");
    let (code, message) = refused(&source("0, 0, 1, 6mm"));
    assert_eq!(code, "E0967", "{message}");
    assert!(message.contains("gap of 10 mm"), "{message}");
    // Along the slot there is no gap, and a longer travel closes it.
    let mut b = OcctBackend::new();
    for (d, want) in [
        ("0, 0, 1, 12mm", 30.0 * 10.0 * 42.0),
        ("0, 1, 0, 6mm", 800.0 * 16.0),
    ] {
        let s = built(&mut b, &source(d));
        let is = b.volume(s).unwrap();
        assert!((is - want).abs() < 1e-3, "{d}: {is}, not {want}");
    }
    for d in [
        "0, 0, 0, 6mm",
        "0, 0, 1, 0mm",
        "0, 0, 1, -3mm",
        "0, 0, 1, 12mm, -0.1mm",
    ] {
        assert_eq!(refused(&source(d)).0, "E0966", "{d}");
    }
}

// Value: protects=the same source gives the same shape, though the work runs on many threads; fails_when=a result depends on which thread was first; why_new=swept_volume brings its own threads; seam=GeometryBackend::swept_volume; no_claim=equality across machines.
#[test]
fn the_same_solid_sweeps_to_the_same_bytes() {
    let duct = include_str!("fixtures/placed_duct.datum");
    // With inner edges: its grown faces are cut against each other, several pairs at a time.
    let post = format!("fn main() {{ process fdm; emit {POST}; }}");
    for source in [duct, post.as_str()] {
        let bytes = || {
            let mut b = OcctBackend::new();
            let part = built(&mut b, source);
            let s = b.swept_volume(part, [1.0, 2.0, 3.0], 60.0, 0.2).unwrap();
            b.exact_brep_bytes(s).unwrap()
        };
        assert!(bytes() == bytes());
    }
}

// Value: protects=a disc with rounded edges sweeps in every direction along its flat ends, and nearly along them; fails_when=the outline of a rounding slides along the flat end it runs into, or the seam of its surface is joined to that end; why_new=the parts above have no torus seen from the side; seam=GeometryBackend::swept_volume; no_claim=directions within 0.05 degrees of a flat end.
#[test]
fn a_rounded_disc_sweeps_sideways() {
    std::thread::scope(|scope| {
        for d in [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [3.0, 4.0, 0.0],
            [-5.0, 2.0, 0.0],
            [1.0, 0.01, 0.0],
            [1.0, 0.001, 0.001],
        ] {
            scope.spawn(move || {
                swept("fillet(cylinder(20mm, 14mm, datum_z()), 3mm)", d, 40.0);
            });
        }
    });
}

/// A post with a ball on it: sharp inner edges, and undercuts from above and from the side.
const POST: &str =
    "fuse(box(40mm, 30mm, 6mm), move(cylinder(10mm, 30mm, datum_z()), 20mm, 15mm, 0mm), \
     move(sphere(18mm), 20mm, 15mm, 30mm))";

// Value: protects=the cavity has no undercut, by the angle of every exact surface against the way in, which is how the owner checks a cavity; fails_when=a surface leans over the part, however small it is; why_new=lines only sample, this covers the whole surface; seam=OcctBackend::face_leans; no_claim=scans of many thousand patches (too slow here).
#[test]
fn nothing_in_a_cavity_leans_over_the_way_in() {
    let duct = include_str!("fixtures/placed_duct.datum");
    let post = format!("fn main() {{ process fdm; emit {POST}; }}");
    for (source, clearance) in [
        (duct, 0.0),
        (duct, 0.3),
        (post.as_str(), 0.0),
        (post.as_str(), 0.3),
    ] {
        let mut b = OcctBackend::new();
        let part = built(&mut b, source);
        let block = b.box3(140.0, 140.0, 44.0).unwrap();
        let block = b.translate(block, -60.0, -60.0, -8.0).unwrap();
        // The outside of a block: its floor alone faces the other way.
        let hooks = |b: &mut OcctBackend, tool: Handle| {
            let cavity = b.cut(block, tool).expect("cut the cavity");
            let mut leans = b.face_leans(cavity, [0.0, 0.0, 1.0]).expect("leans");
            leans.sort_by(f64::total_cmp);
            assert!(leans[0] < -89.9, "the floor");
            leans[1..].iter().filter(|l| **l < -0.2).count()
        };
        assert!(hooks(&mut b, part) > 0, "the part as it is would hook");
        let swept = b
            .swept_volume(part, [0.0, 0.0, 1.0], 90.0, clearance)
            .expect("swept volume");
        assert_eq!(hooks(&mut b, swept), 0, "clearance {clearance}");
    }
}

// Value: protects=the clearance is there on every side and is as wide as asked for, for flat, round and free-form parts; fails_when=the part is not grown, grown too little, or only sideways; why_new=the clearance is new; seam=swept_volume(.., clearance); no_claim=nothing about creases tighter than the clearance.
#[test]
fn the_clearance_is_as_wide_as_asked_for() {
    let duct = include_str!("fixtures/placed_duct.datum");
    let post = format!("fn main() {{ process fdm; emit {POST}; }}");
    for source in [duct, post.as_str()] {
        for way in [[0.0, 0.0, 1.0], [1.0, 2.0, 3.0]] {
            let mut b = OcctBackend::new();
            let part = built(&mut b, source);
            let swept = b.swept_volume(part, way, 200.0, 0.3).expect("swept volume");
            let block = b.box3(160.0, 160.0, 90.0).unwrap();
            let block = b.translate(block, -70.0, -70.0, -20.0).unwrap();
            let cavity = b.cut(block, swept).expect("cut the cavity");
            let play = b.distance(cavity, part).expect("distance");
            assert!((play - 0.3).abs() < 1e-3, "{way:?}: {play} mm of play");
        }
    }
    // Closed forms: a ball grows to a ball, a box to a rounded box.
    let mut b = OcctBackend::new();
    let ball = b.sphere(20.0).unwrap();
    let swept = b.swept_volume(ball, [1.0, 1.0, 0.0], 30.0, 0.5).unwrap();
    let r = 10.5_f64;
    let want = 4.0 / 3.0 * PI * r.powi(3) + PI * r * r * 30.0;
    let is = b.volume(swept).unwrap();
    assert!((is - want).abs() < 1e-2, "{is}, not {want}");
    let (a, c) = (10.0_f64, 0.5_f64);
    let cube = b.box3(a, a, a).unwrap();
    let swept = b.swept_volume(cube, [0.0, 0.0, 1.0], 30.0, c).unwrap();
    let grown = a.powi(3) + 6.0 * a * a * c + 3.0 * PI * a * c * c + 4.0 / 3.0 * PI * c.powi(3);
    let want = grown + (a * a + 4.0 * a * c + PI * c * c) * 30.0;
    let is = b.volume(swept).unwrap();
    assert!((is - want).abs() < 1e-2, "{is}, not {want}");
}

// Value: protects=moves a fraction of a degree off a flat side, where edges and outlines lie within a millionth of a mm of each other; fails_when=their curves are told apart by chords (too many places), or what lies beside them is taken from the wrong sheet; why_new=33 of 579 such cases ran out of time or were refused; seam=swept_volume; no_claim=nothing about how long a scan takes.
#[test]
fn a_hair_off_a_flat_side() {
    let cases = [
        (
            "fuse(cylinder(12mm, 40mm, datum_z()), rotate(cylinder(10mm, 30mm, datum_z()), 1, 0, 0, 90deg))",
            [0.001, 0.002, 1.0],
        ),
        (
            "fuse(sphere(20mm), move(sphere(14mm), 11mm, 0mm, 0mm), cylinder(6mm, 30mm, datum_z()))",
            [0.0, -1.0, 0.0001],
        ),
        (
            "cut(cylinder(40mm, 14mm, datum_z()), move(sphere(34mm), 0mm, 0mm, 18mm))",
            [1.0, 0.001, 0.002],
        ),
        (
            "fillet(cylinder(40mm, 6mm, datum_z()), 2mm)",
            [0.001, 0.002, 1.0],
        ),
        // A ball in a plate, drilled through: seam, rim and outline meet in one place of the map.
        (
            "cut(cut(fuse(box(40mm, 30mm, 10mm), move(sphere(20mm), 20mm, 15mm, 10mm)), \
             move(cylinder(7mm, 60mm, datum_z()), 23mm, 15mm, -20mm)), \
             move(box(60mm, 4mm, 4mm), -5mm, 20mm, 4mm))",
            [0.001, 0.002, 1.0],
        ),
    ];
    std::thread::scope(|scope| {
        for (part, d) in cases {
            scope.spawn(move || {
                swept(part, d, 90.0);
            });
        }
    });
}

// Value: protects=the clearance on the same moves, and on parts whose edges are hard to grow: many inner edges, edges that fade out, poles; fails_when=the grown part is not exact enough, is cut wrongly or not at all; why_new=each of these was refused or ran out of time; seam=swept_volume(.., clearance); no_claim=nothing about gears of thousands of faces (too slow here).
#[test]
fn hard_parts_get_their_clearance() {
    let part = |s: &str| format!("fn main() {{ process fdm; emit {s}; }}");
    let cases = [
        (
            part(
                "cut(cone(40mm, 16mm, 24mm, datum_z()), \
                 move(cone(34mm, 10mm, 26mm, datum_z()), 0mm, 0mm, -1mm))",
            ),
            [0.0, -1.0, 0.0001],
        ),
        (
            part("fuse(fillet(box(40mm, 20mm, 6mm), 2mm), fillet(box(6mm, 20mm, 30mm), 2mm))"),
            [0.0, -1.0, 0.0001],
        ),
        (
            part(
                "cut(fillet(box(40mm, 24mm, 12mm), 3mm), \
                 move(cylinder(8mm, 40mm, datum_z()), 14mm, 12mm, -10mm))",
            ),
            [1.0, 0.001, 0.002],
        ),
        (
            part(
                "cut(fillet(cylinder(40mm, 10mm, datum_z()), 2mm), \
                 move(cylinder(24mm, 30mm, datum_z()), 0mm, 0mm, -10mm))",
            ),
            [0.001, 0.002, 1.0],
        ),
    ];
    std::thread::scope(|scope| {
        // Sharp edges that run out smoothly at the round end. (The kernel measures no distance to a
        // rounding that ends in a point.)
        scope.spawn(|| {
            let mut b = OcctBackend::new();
            let part = built(
                &mut b,
                include_str!("../../../examples/loft_transition.datum"),
            );
            let mut volume = |travel: f64| {
                let swept = b
                    .swept_volume(part, [0.0, 0.0, 1.0], travel, 0.3)
                    .expect("swept volume");
                let survey = b.survey(swept).expect("survey");
                assert_eq!(survey.solids, 1);
                assert!(survey.open.is_empty(), "{:?}", survey.open);
                b.volume(swept).unwrap()
            };
            // Every mm further adds what is seen of it from above: its square foot, 0.3 mm larger
            // all round.
            let (a, c) = (40.0_f64, 0.3_f64);
            let want = 10.0 * (a * a + 4.0 * a * c + PI * c * c);
            let is = volume(60.0) - volume(50.0);
            assert!((is - want).abs() < 1e-2, "{is}, not {want}");
        });
        for (source, way) in &cases {
            scope.spawn(move || {
                let mut b = OcctBackend::new();
                let part = built(&mut b, source);
                let swept = b
                    .swept_volume(part, *way, 120.0, 0.3)
                    .expect("swept volume");
                let block = b.box3(120.0, 120.0, 100.0).unwrap();
                let block = b.translate(block, -60.0, -60.0, -50.0).unwrap();
                let cavity = b.cut(block, swept).expect("cut the cavity");
                let play = b
                    .distance(cavity, part)
                    .unwrap_or_else(|e| panic!("{way:?}: {e:?} for {source}"));
                assert!((play - 0.3).abs() < 1e-3, "{way:?}: {play} mm of play");
            });
        }
    });
}
