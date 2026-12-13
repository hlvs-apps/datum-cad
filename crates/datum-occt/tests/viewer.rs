//! What the viewer asks of the kernel (`datum_core::geom::display`), on real geometry.

use std::collections::BTreeSet;

use datum_core::geom::display::{DisplayMesh, IdColored, RenderView, SubShape};
use datum_core::geom::{GeometryBackend, Handle, ProfileAxis};
use datum_occt::OcctBackend;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}
fn close(a: V3, b: V3, tol: f64) -> bool {
    len(sub(a, b)) <= tol
}

fn fixture(name: &str) -> std::path::PathBuf {
    [env!("CARGO_MANIFEST_DIR"), "tests", "fixtures", name]
        .iter()
        .collect()
}

fn plate_with_bore(b: &mut OcctBackend) -> Handle {
    let plate = b.box3(40.0, 30.0, 6.0).expect("plate");
    let drill = b.cylinder(8.0, 10.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, -2.0).expect("placed");
    b.cut(plate, drill).expect("drilled")
}

fn torus(b: &mut OcctBackend) -> Handle {
    let circle = datum_core::geom::circle_outline((12.0, 0.0), 3.0);
    let face = b.profile_outline(&circle).expect("circle");
    b.revolve_profile(face, ProfileAxis::Y, std::f64::consts::TAU)
        .expect("torus")
}

fn threaded(b: &mut OcctBackend) -> Handle {
    let src = "fn main() { process fdm; emit t(); }\n\
               fn t() -> Solid { return printed_thread(8mm, 1.25mm, 10mm); }\n";
    let design = datum_core::pipeline::compile(src);
    assert!(design.accepted(), "{:?}", design.diagnostics);
    datum_core::geom::lower(design.design.as_ref().expect("a design"), b).expect("lowers")
}

/// One of each: every kind of surface, a moved part, an import, one part in two places.
fn shapes(b: &mut OcctBackend) -> Vec<(&'static str, Handle)> {
    let cube = b.box3(10.0, 20.0, 30.0).expect("box");
    let plate = plate_with_bore(b);
    let moved = b
        .locate(plate, [0.3, 0.5, 0.8], 0.7, [5.0, -9.0, 2.0])
        .expect("moved");
    let x = b.box3(12.0, 10.0, 8.0).expect("box");
    let filleted = b.fillet(x, 2.0).expect("filleted");
    let other = b
        .locate(plate, [0.0, 0.0, 1.0], 0.0, [0.0, 0.0, 50.0])
        .expect("moved");
    vec![
        ("box", cube),
        ("plate with a bore", plate),
        ("the plate moved", moved),
        ("filleted box", filleted),
        ("cone", b.cone(8.0, 3.0, 12.0).expect("cone")),
        ("pointed cone", b.cone(8.0, 0.0, 12.0).expect("cone")),
        ("sphere", b.sphere(14.0).expect("sphere")),
        ("torus", torus(b)),
        ("thread", threaded(b)),
        (
            "imported STEP",
            b.import_step(&fixture("periodic_bspline_cylinder.step"))
                .expect("import")
                .0,
        ),
        (
            "the plate twice",
            b.compound(&[plate, other]).expect("pair"),
        ),
    ]
}

/// What holds for the mesh of any closed shape.
fn check(name: &str, b: &mut OcctBackend, h: Handle, m: &DisplayMesh, deflection: f64) {
    let survey = b.survey(h).expect("survey");
    assert_eq!(m.faces.len(), survey.faces, "{name}: faces");
    assert_eq!(m.edges.len(), survey.edges, "{name}: edges");
    assert_eq!(m.positions.len(), m.normals.len(), "{name}");
    assert_eq!(m.tris.len(), m.tri_face.len(), "{name}");

    let area: f64 = m.faces.iter().map(|f| f.area).sum();
    assert!(
        (area - survey.area).abs() < 1e-6 * survey.area,
        "{name}: {area} and {} mm2",
        survey.area
    );
    for k in 0..3 {
        let lo = m
            .faces
            .iter()
            .map(|f| f.bbox_min[k])
            .fold(f64::MAX, f64::min);
        let hi = m
            .faces
            .iter()
            .map(|f| f.bbox_max[k])
            .fold(f64::MIN, f64::max);
        assert!(
            (lo - survey.bbox_min[k]).abs() < 1e-3 && (hi - survey.bbox_max[k]).abs() < 1e-3,
            "{name}: box {lo}..{hi}, survey {}..{}",
            survey.bbox_min[k],
            survey.bbox_max[k]
        );
    }

    // Every face is drawn, with vertices of its own and normals that go with its triangles.
    let mut owner: Vec<Option<u32>> = vec![None; m.positions.len()];
    let mut meshed = vec![0.0; m.faces.len()];
    let mut volume = 0.0;
    for (t, &f) in m.tris.iter().zip(&m.tri_face) {
        let p = t.map(|v| m.positions[v as usize]);
        let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        meshed[f as usize] += 0.5 * len(n);
        volume += dot(p[0], cross(p[1], p[2])) / 6.0;
        for v in t {
            let was = owner[*v as usize].replace(f);
            assert!(was.is_none_or(|w| w == f), "{name}: faces share a vertex");
            let normal = m.normals[*v as usize];
            assert!((len(normal) - 1.0).abs() < 1e-9, "{name}: {normal:?}");
            assert!(
                dot(normal, n) > 0.0,
                "{name}: face {f} has a normal inwards"
            );
        }
    }
    for (k, (f, drawn)) in m.faces.iter().zip(&meshed).enumerate() {
        assert!(
            *drawn > 0.9 * f.area && *drawn < 1.1 * f.area,
            "{name}: face {k} is {} mm2, its triangles {drawn}",
            f.area
        );
    }
    assert!(
        (volume - survey.volume).abs() < 0.05 * survey.volume,
        "{name}: the triangles enclose {volume} mm3 of {}",
        survey.volume
    );

    // An edge's line runs through vertices of every face it bounds.
    let mut corners: Vec<BTreeSet<[u64; 3]>> = vec![BTreeSet::new(); m.faces.len()];
    for (p, f) in m.positions.iter().zip(&owner) {
        corners[f.expect("used") as usize].insert(p.map(f64::to_bits));
    }
    for (k, e) in m.edges.iter().enumerate() {
        for f in &e.faces {
            for p in &e.points {
                assert!(
                    corners[*f as usize].contains(&p.map(f64::to_bits)),
                    "{name}: edge {k} leaves the mesh of face {f} at {p:?}"
                );
            }
        }
        if e.points.is_empty() {
            assert_eq!(e.faces.len(), 1, "{name}: edge {k} is not drawn");
            continue;
        }
        let drawn: f64 = e.points.windows(2).map(|w| len(sub(w[1], w[0]))).sum();
        assert!(
            drawn <= e.length * (1.0 + 1e-9) && drawn > 0.95 * e.length - deflection,
            "{name}: edge {k} is {} mm, its line {drawn}",
            e.length
        );
    }
}

#[test]
fn a_display_mesh_agrees_with_the_shape() {
    let mut b = OcctBackend::new();
    for (name, h) in shapes(&mut b) {
        let m = b.display_mesh(h, 0.05).expect(name);
        check(name, &mut b, h, &m, 0.05);
    }
}

/// A saved shape read by another backend has the same faces and edges under the same numbers.
#[test]
fn a_saved_shape_keeps_its_ordinals() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut b = OcctBackend::new();
    for (i, (name, h)) in shapes(&mut b).into_iter().enumerate() {
        let path = dir.path().join(format!("{i}.shape"));
        let before = b.display_mesh(h, 0.1).expect(name);
        b.save_shape(h, &path).expect(name);
        let mut other = OcctBackend::new();
        let back = other.load_shape(&path).expect(name);
        assert_eq!(other.display_mesh(back, 0.1).expect(name), before, "{name}");
    }

    let whole = std::fs::read(dir.path().join("0.shape")).expect("read");
    let cut = dir.path().join("cut.shape");
    std::fs::write(&cut, &whole[..whole.len() - 1]).expect("write");
    let e = b.load_shape(&cut).expect_err("half a file");
    assert!(e.message.contains("cut.shape"), "{}", e.message);
    assert!(b.load_shape(&dir.path().join("none.shape")).is_err());
}

/// BRepExtrema alone settles up to 0.15 mm beside the closest place of two curved walls.
#[test]
fn the_closest_points_of_curved_walls_are_exact() {
    let mut b = OcctBackend::new();
    let ellipse = b.profile_ellipse(12.0, 3.0).expect("ellipse");
    let walls = [
        b.extrude(ellipse, 20.0).expect("extruded"),
        b.sphere(10.0).expect("sphere"),
    ];
    let ball = b.sphere(0.5).expect("ball");
    for wall in walls {
        let m = b.display_mesh(wall, 0.05).expect("mesh");
        for k in (0..m.positions.len()).step_by(m.positions.len() / 12) {
            let (p, n) = (m.positions[k], m.normals[k]);
            let at = [0, 1, 2].map(|i| p[i] + n[i] * 0.27);
            let placed = b.locate(ball, [0.3, 0.5, 0.8], 0.9, at).expect("placed");
            let c = b
                .closest_points(SubShape::Whole(wall), SubShape::Whole(placed))
                .expect("measured");
            assert!((c.distance - 0.02).abs() < 1e-9, "{k}: {}", c.distance);
            assert!((len(sub(c.a, c.b)) - c.distance).abs() < 1e-12);
            assert!(close(c.a, p, 1e-5), "{k}: {:?} is not {p:?}", c.a);
        }
    }
}

/// Every pixel of a flat picture has a colour its legend names.
#[test]
fn a_flat_picture_has_only_the_given_colours() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let faces = b.survey(plate).expect("survey").faces;
    let colors: Vec<[u8; 3]> = (0..faces).map(|k| [3 + 31 * k as u8, 200, 77]).collect();
    let view = RenderView {
        direction: [1.0, 1.0, -1.0],
        up: [0.0, 0.0, 1.0],
        frame: None,
        clip: None,
        flat: true,
    };
    let item = IdColored {
        shape: plate,
        colors: colors.clone(),
    };
    let rgb = b.render_ids(&[item], &view, 320, 240).expect("rendered");
    let seen: BTreeSet<[u8; 3]> = rgb.as_chunks::<3>().0.iter().copied().collect();
    let mut given: BTreeSet<[u8; 3]> = colors.into_iter().collect();
    given.insert([255, 255, 255]);
    assert!(seen.is_subset(&given), "{seen:?}");
    assert!(
        seen.len() >= 5,
        "three sides, the bore and the background: {seen:?}"
    );
}

/// A point in a bore, on its axis too, where every point of the wall is equally close.
#[test]
fn a_point_in_a_bore_is_measured_to_its_wall() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    for off in [0.0, 0.001, 0.1, 1.0, 3.0] {
        let p = [20.0 + off, 15.0, 2.5];
        let c = b
            .closest_points(SubShape::Point(p), SubShape::Whole(plate))
            .expect("measured");
        assert!((c.distance - (4.0 - off)).abs() < 1e-9, "{off}: {c:?}");
        assert!((len(sub(c.b, [20.0, 15.0, 2.5])) - 4.0).abs() < 1e-9);
    }
}

#[test]
fn sub_shapes_are_measured_by_their_numbers() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let other = b.box3(2.0, 2.0, 2.0).expect("box");
    let other = b.translate(other, 14.0, 4.0, 4.0).expect("moved");
    let m = b.display_mesh(cube, 0.1).expect("mesh");
    // From each side of the cube to the block, whose near side is at x = 14.
    for (k, f) in m.faces.iter().enumerate() {
        let c = b
            .closest_points(SubShape::Face(cube, k as u32), SubShape::Whole(other))
            .expect("measured");
        let want = match f.centroid.map(|v| v.round() as i32) {
            [10, _, _] => 4.0,
            [0, _, _] => 14.0,
            // 4 mm beside the block, along the far or near end.
            _ => (4.0f64 * 4.0 + 4.0 * 4.0).sqrt(),
        };
        assert!((c.distance - want).abs() < 1e-9, "face {k}: {c:?}");
    }
    for (k, e) in m.edges.iter().enumerate() {
        let c = b
            .closest_points(SubShape::Edge(cube, k as u32), SubShape::Point([5.0; 3]))
            .expect("measured");
        assert!((c.distance - 50f64.sqrt()).abs() < 1e-9, "edge {k}: {c:?}");
        assert!(e.length > 9.9);
    }
    let c = b
        .closest_points(SubShape::Point([0.0; 3]), SubShape::Point([3.0, 4.0, 0.0]))
        .expect("measured");
    assert_eq!(c.distance, 5.0);

    let e = b
        .closest_points(SubShape::Face(cube, 6), SubShape::Whole(other))
        .expect_err("there is no seventh face");
    assert!(e.message.contains("6 faces"), "{}", e.message);

    // Wholly inside, the boundaries 3 mm apart: the two share material.
    let inner = b.translate(other, -11.0, -1.0, -1.0).expect("moved");
    let c = b
        .closest_points(SubShape::Whole(inner), SubShape::Whole(cube))
        .expect("measured");
    assert_eq!((c.distance, c.a), (0.0, c.b));
    // Its faces have no inside.
    let c = b
        .closest_points(SubShape::Face(cube, 0), SubShape::Whole(inner))
        .expect("measured");
    assert!(c.distance > 2.9, "{c:?}");
}
