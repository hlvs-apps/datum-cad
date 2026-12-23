//! What the viewer asks of the kernel (`datum_core::geom::display`), on real geometry.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::geom::display::{
    DisplayEdge, DisplayMesh, EdgeCurve, FaceSurface, IdColored, PlacedMesh, PointRule, RenderView,
    SubShape,
};
use datum_core::geom::{GeometryBackend, GeometryResult, Handle, ProfileAxis};
use datum_occt::OcctBackend;

type V3 = [f64; 3];

/// A mesh where its body stands, as the browser puts it there.
fn in_place(m: &PlacedMesh) -> DisplayMesh {
    let mut out = DisplayMesh::clone(&m.mesh);
    let at = &m.at;
    let (point, turn) = (
        |p: &mut V3| *p = at.apply(*p),
        |d: &mut V3| *d = at.apply_dir(*d),
    );
    let drawn = |p: &mut [f32; 3]| *p = at.apply(p.map(f64::from)).map(|v| v as f32);
    out.positions.iter_mut().for_each(drawn);
    for n in &mut out.normals {
        *n = at.apply_dir(n.map(f64::from)).map(|v| v as f32);
    }
    for (f, b) in out.faces.iter_mut().zip(&m.boxes) {
        (f.bbox_min, f.bbox_max) = (b.min, b.max);
        point(&mut f.centroid);
        match &mut f.surface {
            FaceSurface::Plane {
                origin,
                normal: axis,
            }
            | FaceSurface::Cylinder { origin, axis, .. }
            | FaceSurface::Cone { origin, axis, .. }
            | FaceSurface::Torus {
                center: origin,
                axis,
                ..
            } => {
                point(origin);
                turn(axis);
            }
            FaceSurface::Sphere { center, .. } => point(center),
            FaceSurface::Other { .. } => {}
        }
    }
    for e in &mut out.edges {
        e.points.iter_mut().for_each(drawn);
        match &mut e.curve {
            EdgeCurve::Line { direction } => turn(direction),
            EdgeCurve::Circle { center, axis, .. } => {
                point(center);
                turn(axis);
            }
            // The kernel tells no ends of an edge that is a point.
            EdgeCurve::Other { kind } if kind == "point" => continue,
            EdgeCurve::Other { .. } => {}
        }
        e.ends.iter_mut().for_each(point);
    }
    out
}

trait Mesher {
    fn display_mesh(&mut self, h: Handle, deflection: f64) -> GeometryResult<DisplayMesh>;
}

impl Mesher for OcctBackend {
    /// The mesh of one body where it stands.
    fn display_mesh(&mut self, h: Handle, deflection: f64) -> GeometryResult<DisplayMesh> {
        let made = self.display_meshes(&[h], &|_| deflection).remove(0)?;
        Ok(in_place(&made))
    }
}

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

/// A vertex or normal of a mesh, which is in single precision.
fn wide(p: [f32; 3]) -> V3 {
    p.map(f64::from)
}
fn line(e: &DisplayEdge) -> Vec<V3> {
    e.points.iter().map(|p| wide(*p)).collect()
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
    lowered(b, "printed_thread(8mm, 1.25mm, 10mm)")
}

/// The solid a source expression describes.
fn lowered(b: &mut OcctBackend, solid: &str) -> Handle {
    let src = format!(
        "fn main() {{ process fdm; emit t(); }}\n\
         fn t() -> Solid {{ return {solid}; }}\n"
    );
    let design = datum_core::pipeline::compile(&src);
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
        let p = t.map(|v| wide(m.positions[v as usize]));
        let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
        meshed[f as usize] += 0.5 * len(n);
        volume += dot(p[0], cross(p[1], p[2])) / 6.0;
        for v in t {
            let was = owner[*v as usize].replace(f);
            assert!(was.is_none_or(|w| w == f), "{name}: faces share a vertex");
            let normal = wide(m.normals[*v as usize]);
            assert!((len(normal) - 1.0).abs() < 1e-6, "{name}: {normal:?}");
            assert!(
                dot(normal, n) > 0.0,
                "{name}: face {f} has a normal inwards: {normal:?} on {p:?}"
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
    let mut corners: Vec<BTreeSet<[u32; 3]>> = vec![BTreeSet::new(); m.faces.len()];
    for (p, f) in m.positions.iter().zip(&owner) {
        corners[f.expect("used") as usize].insert(p.map(f32::to_bits));
    }
    for (k, e) in m.edges.iter().enumerate() {
        for f in &e.faces {
            for p in &e.points {
                assert!(
                    corners[*f as usize].contains(&p.map(f32::to_bits)),
                    "{name}: edge {k} leaves the mesh of face {f} at {p:?}"
                );
            }
        }
        if e.points.is_empty() {
            assert_eq!(e.faces.len(), 1, "{name}: edge {k} is not drawn");
            continue;
        }
        let drawn: f64 = (line(e).windows(2)).map(|w| len(sub(w[1], w[0]))).sum();
        // Of the single precision, some 100 mm from the origin.
        let rounding = 1e-5 * e.points.len() as f64;
        assert!(
            drawn <= e.length + rounding && drawn > 0.95 * e.length - deflection,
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

/// The exact surfaces and curves, and which side of a round wall the material is on.
#[test]
fn faces_and_edges_carry_their_exact_geometry() {
    let mut b = OcctBackend::new();
    let mesh = |b: &mut OcctBackend, h| b.display_mesh(h, 0.05).expect("mesh");

    let cube = b.box3(10.0, 20.0, 30.0).expect("box");
    for f in mesh(&mut b, cube).faces {
        let FaceSurface::Plane { origin, normal } = f.surface else {
            panic!("{f:?}");
        };
        let out = sub(f.centroid, [5.0, 10.0, 15.0]);
        assert!(dot(normal, out) > 0.0, "{normal:?} points into the box");
        assert!(dot(sub(f.centroid, origin), normal).abs() < 1e-9);
    }

    let plate = plate_with_bore(&mut b);
    let m = mesh(&mut b, plate);
    let walls: Vec<_> = (m.faces.iter())
        .filter_map(|f| match f.surface {
            FaceSurface::Cylinder {
                origin,
                axis,
                radius,
                internal,
            } => Some((origin, axis, radius, internal)),
            _ => None,
        })
        .collect();
    let [(origin, axis, radius, internal)] = walls[..] else {
        panic!("{walls:?}");
    };
    assert!(internal && (radius - 4.0).abs() < 1e-9 && (axis[2].abs() - 1.0).abs() < 1e-9);
    assert!(close([origin[0], origin[1], 0.0], [20.0, 15.0, 0.0], 1e-9));
    let rims = (m.edges.iter())
        .filter(|e| matches!(e.curve, EdgeCurve::Circle { radius, full: true, .. } if (radius - 4.0).abs() < 1e-9));
    assert_eq!(rims.clone().count(), 2);
    assert!(rims
        .clone()
        .all(|e| (e.length - 8.0 * std::f64::consts::PI).abs() < 1e-6));
    assert!(m.edges.iter().all(|e| !e.smooth));
    assert_eq!(m.edges.iter().filter(|e| e.points.is_empty()).count(), 1);

    // A pin has its material inside, a spherical cavity outside.
    let pin = b.cylinder(8.0, 10.0).expect("pin");
    let m = mesh(&mut b, pin);
    assert!((m.faces.iter()).any(|f| matches!(
        f.surface,
        FaceSurface::Cylinder {
            internal: false,
            ..
        }
    )));
    let ball = b.sphere(6.0).expect("ball");
    let ball = b.translate(ball, 5.0, 10.0, 15.0).expect("moved");
    let hollow = b.cut(cube, ball).expect("hollowed");
    let m = mesh(&mut b, hollow);
    assert!((m.faces.iter()).any(|f| matches!(f.surface,
        FaceSurface::Sphere { center, radius, internal: true }
            if close(center, [5.0, 10.0, 15.0], 1e-9) && (radius - 3.0).abs() < 1e-9)));

    // The radius at any height of a cone follows from its three numbers.
    let cone = b.cone(8.0, 3.0, 12.0).expect("cone");
    let m = mesh(&mut b, cone);
    let side = (m.faces.iter()).find_map(|f| match f.surface {
        FaceSurface::Cone {
            origin,
            axis,
            radius,
            semi_angle,
            internal,
        } => Some((origin, axis, radius, semi_angle, internal)),
        _ => None,
    });
    let (origin, axis, radius, semi_angle, internal) = side.expect("a cone");
    let radius_at = |z: f64| radius + dot(sub([0.0, 0.0, z], origin), axis) * semi_angle.tan();
    let ends: Vec<f64> = (m.edges.iter())
        .filter_map(|e| match e.curve {
            EdgeCurve::Circle { center, radius, .. } => Some(radius - radius_at(center[2])),
            _ => None,
        })
        .collect();
    assert_eq!(ends.len(), 2);
    assert!(!internal && ends.iter().all(|d| d.abs() < 1e-9), "{ends:?}");

    let ring = torus(&mut b);
    let m = mesh(&mut b, ring);
    for f in &m.faces {
        let FaceSurface::Torus {
            major_radius,
            minor_radius,
            ..
        } = f.surface
        else {
            panic!("{f:?}");
        };
        assert!((major_radius - 12.0).abs() < 1e-9 && (minor_radius - 3.0).abs() < 1e-9);
    }

    // Every border of a fillet is a tangent one; a fully filleted box has no other.
    let x = b.box3(12.0, 10.0, 8.0).expect("box");
    let filleted = b.fillet(x, 2.0).expect("filleted");
    let m = mesh(&mut b, filleted);
    assert!(m.edges.iter().all(|e| e.smooth || e.points.is_empty()));

    // One part in two places: its faces count once for each.
    let moved = b.translate(plate, 0.0, 0.0, 50.0).expect("moved");
    let one = mesh(&mut b, plate);
    let pair = b.compound(&[plate, moved]).expect("pair");
    let two = mesh(&mut b, pair);
    let n = one.faces.len();
    assert_eq!(two.faces.len(), 2 * n);
    for (k, f) in two.faces.iter().enumerate() {
        let up = if k < n { 0.0 } else { 50.0 };
        let c = one.faces[k % n].centroid;
        assert!(close(f.centroid, [c[0], c[1], c[2] + up], 1e-6), "face {k}");
    }
}

/// What was looked at before an export never shows in its bytes.
#[test]
fn looking_at_a_shape_leaves_its_export_alone() {
    let dir = tempfile::tempdir().expect("tempdir");
    let stl = |looked: bool| {
        let mut b = OcctBackend::new();
        let h = plate_with_bore(&mut b);
        if looked {
            for deflection in [0.5, 0.001] {
                b.display_mesh(h, deflection).expect("mesh");
            }
            let item = IdColored {
                shape: h,
                colors: vec![[9, 9, 9]],
            };
            b.render_ids(&[item], &FRONT, 64, 48).expect("rendered");
            b.render_shaded(h, 1.0, -1.0, 1.0, 0.0, 0.0, 1.0, 64, 48)
                .expect("rendered");
            b.closest_points(SubShape::Whole(h), SubShape::Point([20.0, 15.0, 3.0]))
                .expect("measured");
        }
        let path = dir.path().join("plate.stl");
        b.write_stl(h, &path, 0.1).expect("written");
        std::fs::read(&path).expect("read")
    };
    assert!(stl(true) == stl(false), "the export changed");
}

/// The viewer and its query process must count faces alike.
#[test]
fn a_display_mesh_is_the_same_in_another_process() {
    use std::hash::{DefaultHasher, Hash, Hasher};
    const CHILD: &str = "DATUM_TEST_DISPLAY_MESH_CHILD";
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let mut digest = DefaultHasher::new();
    for (name, h) in shapes(&mut b) {
        let m = b.display_mesh(h, 0.05).expect(name);
        format!("{m:?}").hash(&mut digest);
    }
    let line = format!("digest {:016x}", digest.finish());
    if std::env::var_os(CHILD).is_some() {
        println!("{line}");
        return;
    }
    let test = std::env::current_exe().expect("this test");
    // On a single processor, where the system can do that: the threads are as many.
    let allowed = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let one = (allowed.lines())
        .find_map(|l| l.strip_prefix("Cpus_allowed_list:"))
        .and_then(|l| l.trim().split([',', '-']).next());
    let mut child = match one {
        Some(cpu) => {
            let mut pinned = std::process::Command::new("taskset");
            pinned.args(["-c", cpu]).arg(&test);
            pinned
        }
        None => std::process::Command::new(&test),
    };
    let out = child
        .args([
            "--exact",
            "--nocapture",
            "a_display_mesh_is_the_same_in_another_process",
        ])
        .env(CHILD, "1")
        .output()
        .expect("runs");
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(said.contains(&line), "{line} here, there: {said}");
}

/// Meshed side by side, each shape has the mesh it has alone, and the one that fails fails
/// alone.
#[test]
fn many_threads_make_the_same_meshes() {
    let mut b = OcctBackend::new();
    let shapes = shapes(&mut b);
    let mut asked: Vec<Handle> = shapes.iter().map(|(_, h)| *h).collect();
    asked.insert(3, Handle(9999));
    let mut together = b.display_meshes(&asked, &|_| 0.02);
    assert!(together.remove(3).is_err());
    for ((name, h), mesh) in shapes.into_iter().zip(together) {
        let mesh = in_place(&mesh.expect(name));
        assert_eq!(mesh, b.display_mesh(h, 0.02).expect(name), "{name}");
    }
}

/// A backend that keeps its display meshes in `dir`.
fn keeping(dir: &std::path::Path) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(Some(dir.to_path_buf()));
    // Nothing but display meshes.
    b.set_geom_cache_min_build(std::time::Duration::MAX);
    b
}

/// The files of a cache in `dir`, by name.
fn entries(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
    let own = dir.join(datum_occt::GEOM_CACHE_ENTRY_DIR);
    let mut files: Vec<_> = (std::fs::read_dir(own).expect("a cache"))
        .map(|e| e.expect("entry").path())
        .collect();
    files.sort();
    files
}

fn meshes(b: &mut OcctBackend, of: &[(&'static str, Handle)]) -> Vec<PlacedMesh> {
    let bodies: Vec<Handle> = of.iter().map(|(_, h)| *h).collect();
    let made = b.display_meshes(&bodies, &|_| 0.05);
    (made.into_iter().zip(of))
        .map(|(m, (name, _))| m.expect(name))
        .collect()
}

// Value: protects=a kept mesh is the mesh made anew, whatever is in the cache; fails_when=a field
// is lost or rounded on the way to disk, a damaged entry or one under a wrong name is served, or
// nothing is kept at all; why_new=display meshes were never kept; seam=display_meshes;
// no_claim=an entry forged with its key and checksum.
#[test]
fn a_kept_display_mesh_is_the_one_made_anew() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut plain = OcctBackend::new();
    plain.set_geom_cache_dir(None);
    let of = shapes(&mut plain);
    let want = meshes(&mut plain, &of);
    assert_eq!(meshes(&mut plain, &of), want);
    let anew = plain.display_mesh_stats();
    assert_eq!((anew.kept, anew.made % 2), (0, 0), "{anew:?}");

    let from_cache = |kept: bool, why: &str| {
        let mut b = keeping(dir.path());
        let of = shapes(&mut b);
        assert_eq!(meshes(&mut b, &of), want, "{why}");
        let stats = b.display_mesh_stats();
        assert_eq!(
            (stats.kept > 0, stats.made > 0),
            (kept, !kept),
            "{why}: {stats:?}"
        );
    };
    from_cache(false, "an empty cache");
    from_cache(true, "a full one");

    // Every entry gets the bytes of its neighbour: sound, but another shape's.
    let files = entries(dir.path());
    assert!(files.len() > 8, "{}", files.len());
    let whole: Vec<Vec<u8>> = files
        .iter()
        .map(|f| std::fs::read(f).expect("read"))
        .collect();
    for (file, other) in files.iter().zip(whole.iter().cycle().skip(1)) {
        std::fs::write(file, other).expect("write");
    }
    from_cache(false, "entries of other shapes");
    for file in &files {
        let bytes = std::fs::read(file).expect("read");
        std::fs::write(file, &bytes[..bytes.len() / 2]).expect("write");
    }
    from_cache(false, "entries cut short");
    from_cache(true, "entries written again");
}

/// Every line between two triangles is there once in each direction: no gap, no overlap, and no
/// corner of one face in the middle of another one's side.
fn watertight(name: &str, m: &DisplayMesh) {
    let mut lines: BTreeMap<[[u32; 3]; 2], i32> = BTreeMap::new();
    for t in &m.tris {
        // Without the sign of a zero.
        let p = t.map(|v| m.positions[v as usize].map(|c| (c + 0.0).to_bits()));
        for k in 0..3 {
            let (a, b) = (p[k], p[(k + 1) % 3]);
            assert_ne!(a, b, "{name}: a side without length");
            let (line, way) = if a < b { ([a, b], 1) } else { ([b, a], -1) };
            *lines.entry(line).or_default() += way;
        }
    }
    let open = lines.values().filter(|n| **n != 0).count();
    assert_eq!(open, 0, "{name}: open lines of {}", lines.len());
}

/// How far the middle and the middles of the sides of every `step`th triangle are from the face
/// they stand for, at most.
fn off_the_surface(b: &mut OcctBackend, h: Handle, m: &DisplayMesh, step: usize) -> f64 {
    let mut worst: f64 = 0.0;
    for (t, f) in m.tris.iter().zip(&m.tri_face).step_by(step) {
        let p = t.map(|v| wide(m.positions[v as usize]));
        let mid = |of: &[V3]| -> V3 {
            std::array::from_fn(|i| of.iter().map(|q| q[i]).sum::<f64>() / of.len() as f64)
        };
        for at in [mid(&p), mid(&p[..2]), mid(&p[1..]), mid(&[p[0], p[2]])] {
            let c = b.closest_points(SubShape::Face(h, *f), SubShape::Point(at));
            worst = worst.max(c.expect("measured").distance);
        }
    }
    worst
}

// Value: protects=every face lies within the tolerance it is asked for, and neighbours meet without
// a gap; fails_when=a face is meshed with border points of its own, or what BRepMesh leaves over
// the tolerance is not split (the pointed cone at 0.01 mm is then refused);
// why_new=the display had the export's meshes; seam=viewer_faces.cpp mesh_face; no_claim=points of
// a triangle other than its middle and the middles of its sides
#[test]
fn every_face_keeps_the_tolerance_and_meets_its_neighbours() {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    for (name, h) in shapes(&mut b) {
        let mut before = 0;
        for deflection in [0.2, 0.05, 0.01] {
            let m = b.display_mesh(h, deflection).expect(name);
            let name = format!("{name} at {deflection}");
            check(&name, &mut b, h, &m, deflection);
            watertight(&name, &m);
            let step = 1 + m.tris.len() / 150;
            let off = off_the_surface(&mut b, h, &m, step);
            assert!(off <= deflection, "{name}: {off} mm off");
            assert!(m.tris.len() >= before, "{name}: coarser");
            before = m.tris.len();
        }
    }
}

// Value: protects=the tip of a cone has no normal of its own, so each triangle there is drawn with
// its own; fails_when=a point on the tip counts as one of the surface, because its parameters were
// rounded (half of these cones were then shaded by one arbitrary normal, up to 180 degrees off);
// why_new=the rounding is new; seam=viewer_mesh.cpp outward_normal; no_claim=none
#[test]
fn every_triangle_at_the_tip_of_a_cone_has_its_own_normal() {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    for (d, height) in [8.0, 13.7, 30.0, 40.0, 99.9, 640.0]
        .into_iter()
        .flat_map(|d| [0.4, 12.0, 25.0, 60.0, 333.3].map(|h| (d, h)))
    {
        let name = format!("cone {d} x {height}");
        let cone = b.cone(d, 0.0, height).expect(&name);
        let m = b.display_mesh(cone, 0.05).expect(&name);
        let mut at_tip: BTreeMap<u32, usize> = BTreeMap::new();
        for t in &m.tris {
            let p = t.map(|v| wide(m.positions[v as usize]));
            let side =
                |from: usize, to: usize| -> V3 { std::array::from_fn(|i| p[to][i] - p[from][i]) };
            let (ab, ac, bc) = (side(0, 1), side(0, 2), side(1, 2));
            let long = |v: &V3| v.iter().map(|c| c * c).sum::<f64>().sqrt();
            let n: V3 = std::array::from_fn(|i| {
                let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                ab[j] * ac[k] - ab[k] * ac[j]
            });
            // One that is thinner than a nanometre faces nowhere, and nobody sees it.
            let longest = long(&ab).max(long(&ac)).max(long(&bc));
            if long(&n) < 1e-6 * longest {
                continue;
            }
            for (at, v) in p.iter().zip(t) {
                if at[0].hypot(at[1]) < 1e-5 && (at[2] - height).abs() < 1e-4 {
                    *at_tip.entry(*v).or_default() += 1;
                    let of = wide(m.normals[*v as usize]);
                    let dot: f64 = n.iter().zip(&of).map(|(a, b)| a * b).sum();
                    let facing = dot / long(&n);
                    assert!(facing > 0.999, "{name}: {of:?} at a triangle facing {n:?}");
                }
            }
        }
        assert!(at_tip.len() > 5, "{name}: {}", at_tip.len());
        assert!(at_tip.values().all(|n| *n == 1), "{name}: a shared normal");
    }
}

// Value: protects=an edited part is meshed only where it was edited, and has bit for bit the mesh
// made from nothing, whichever faces of whichever parts were kept; fails_when=a face is known by
// where it stands, a kept face is taken for another one, or a face's points on the border come
// with it instead of from its edges (a gap); why_new=any change used to mesh the whole part again;
// seam=viewer_faces.cpp local_face, OcctBackend::make_bodies; no_claim=a face whose own geometry
// comes out of a boolean anew (it is made again, which is right as well)
#[test]
fn an_edited_part_keeps_the_meshes_of_its_other_faces() {
    // A block with a threaded hole at (15, `y`), a bore of `d` mm and a rounded pin.
    let part = |b: &mut OcctBackend, y: f64, d: f64| {
        let block = b.box3(60.0, 40.0, 9.0).expect("block");
        let hole = lowered(b, "printed_thread_hole(8mm, 1.25mm, 12mm)");
        let hole = b.translate(hole, 15.0, y, -1.0).expect("placed");
        let drill = b.cylinder(d, 12.0).expect("drill");
        let drill = b.translate(drill, 45.0, 20.0, -1.0).expect("placed");
        let block = b.cut(block, hole).expect("threaded");
        b.cut(block, drill).expect("drilled")
    };
    let mesh = |b: &mut OcctBackend, y: f64, d: f64| {
        let h = part(b, y, d);
        let made = b.display_mesh_stats().faces_made;
        let m = b.display_meshes(&[h], &|_| 0.05).remove(0).expect("mesh");
        (m, b.display_mesh_stats().faces_made - made)
    };
    let anew = |y: f64, d: f64| {
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(None);
        mesh(&mut b, y, d)
    };
    let dir = tempfile::tempdir().expect("tempdir");
    // Each time as another process would: nothing at hand but the cache.
    let kept = |y: f64, d: f64| mesh(&mut keeping(dir.path()), y, d);
    let (first, all) = kept(20.0, 8.0);
    assert_eq!((&first, all), (&anew(20.0, 8.0).0, anew(20.0, 8.0).1));
    let faces = first.mesh.faces.len() as u64;
    assert!(all > 15 && all <= faces, "{all} of {faces}");
    for (y, d, most, why) in [
        // The wall of the bore, and top and bottom, which have its rims.
        (20.0, 8.4, 3, "a wider bore"),
        // The turns of the thread go along, but for those that top and bottom cut.
        (20.3, 8.4, 25, "the threaded hole 0.3 mm further"),
        (20.0, 8.0, 0, "back again"),
    ] {
        let (there, made) = kept(y, d);
        let (want, _) = anew(y, d);
        assert_eq!(there, want, "{why}");
        assert!(made <= most, "{why}: {made} of {faces} faces made");
        assert_eq!(made == 0, most == 0, "{why}");
        watertight(why, &there.mesh);
    }
    // What other parts left behind changes nothing, and neither does losing half of it.
    for file in entries(dir.path()).iter().step_by(2) {
        std::fs::write(file, b"lost").expect("write");
    }
    assert_eq!(kept(20.3, 8.0).0, anew(20.3, 8.0).0);
}

/// Every fact of `a` is that of `b`, up to rounding; their triangles may differ.
fn same_facts(name: &str, a: &DisplayMesh, b: &DisplayMesh) {
    let near = |a: V3, b: V3, what: &str| assert!(close(a, b, 1e-6), "{name}: {what} {a:?} {b:?}");
    assert_eq!(
        (a.faces.len(), a.edges.len()),
        (b.faces.len(), b.edges.len())
    );
    for (f, g) in a.faces.iter().zip(&b.faces) {
        near(f.centroid, g.centroid, "centroid");
        near(f.bbox_min, g.bbox_min, "box");
        near(f.bbox_max, g.bbox_max, "box");
        assert!((f.area - g.area).abs() < 1e-6 * g.area, "{name}: area");
        let frame = |s: &FaceSurface| match *s {
            FaceSurface::Plane { origin, normal } => (0, origin, normal, [0.0; 2], false),
            FaceSurface::Cylinder {
                origin,
                axis,
                radius,
                internal,
            } => (1, origin, axis, [radius, 0.0], internal),
            FaceSurface::Cone {
                origin,
                axis,
                radius,
                semi_angle,
                internal,
            } => (2, origin, axis, [radius, semi_angle], internal),
            FaceSurface::Sphere {
                center,
                radius,
                internal,
            } => (3, center, [0.0; 3], [radius, 0.0], internal),
            FaceSurface::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => (4, center, axis, [major_radius, minor_radius], false),
            FaceSurface::Other { .. } => (5, [0.0; 3], [0.0; 3], [0.0; 2], false),
        };
        let (f, g) = (frame(&f.surface), frame(&g.surface));
        near(f.1, g.1, "origin");
        near(f.2, g.2, "axis");
        assert_eq!((f.0, f.4), (g.0, g.4), "{name}: surface");
        assert!(
            (0..2).all(|i| (f.3[i] - g.3[i]).abs() < 1e-9),
            "{name}: radius"
        );
    }
    for (e, g) in a.edges.iter().zip(&b.edges) {
        near(e.ends[0], g.ends[0], "end");
        near(e.ends[1], g.ends[1], "end");
        assert!((e.length - g.length).abs() < 1e-6, "{name}: length");
        assert_eq!((&e.faces, e.smooth), (&g.faces, g.smooth), "{name}: edge");
        match (&e.curve, &g.curve) {
            (EdgeCurve::Line { direction: d }, EdgeCurve::Line { direction: f }) => {
                near(*d, *f, "direction")
            }
            (
                EdgeCurve::Circle {
                    center,
                    axis,
                    radius,
                    full,
                },
                EdgeCurve::Circle {
                    center: c,
                    axis: a,
                    radius: r,
                    full: f,
                },
            ) => {
                near(*center, *c, "center");
                near(*axis, *a, "axis");
                assert!((radius - r).abs() < 1e-9 && full == f, "{name}: circle");
            }
            (e, g) => assert_eq!(e, g, "{name}: curve"),
        }
    }
}

// Value: protects=a body that only stands elsewhere has the mesh of the body that did not move,
// with the facts of the place where it stands; fails_when=a move changes the key or the
// triangles, a fact is left behind in the own frame, turned twice or a turned box is taken for the
// box of the turned face; why_new=meshes used to be made where the body stands;
// seam=OcctBackend::own_frame, PlacedMesh::placed; no_claim=a shape saved and read back, which has
// no history (its own frame is where it stands).
#[test]
fn a_moved_body_keeps_its_mesh_and_has_the_facts_of_its_place() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let quarter = std::f64::consts::FRAC_PI_2;
    for (name, h) in shapes(&mut b) {
        let home = b.display_meshes(&[h], &|_| 0.05).remove(0).expect(name);
        let shifted = b.translate(h, 0.1, -7.3, 1.013).expect("moved");
        let turned = b.rotate_z(h, quarter).expect("turned");
        let tipped = b.rotate(turned, 1.0, 0.0, 0.0, -quarter).expect("turned");
        let anyhow = b.rotate(h, 0.3, -0.5, 0.8, 0.45).expect("turned");
        let anyhow = b.translate(anyhow, 30.0, 0.7, -11.0).expect("moved");
        let located = b
            .locate(anyhow, [0.1, 0.9, 0.2], 1.1, [3.0, 2.0, 1.0])
            .expect("located");
        for (how, placed) in [
            ("shifted", shifted),
            ("turned", turned),
            ("tipped", tipped),
            ("anyhow", anyhow),
            ("located", located),
        ] {
            let name = format!("{name}, {how}");
            let there = b
                .display_meshes(&[placed], &|_| 0.05)
                .remove(0)
                .expect(&name);
            assert_eq!(there.key, home.key, "{name}");
            assert_eq!(there.mesh, home.mesh, "{name}");
            assert_ne!(there.at, home.at, "{name}");
            let there = in_place(&there);
            check(&name, &mut b, placed, &there, 0.05);
            // Read back, it is a shape that never stood anywhere else.
            let path = dir.path().join("placed.shape");
            b.save_shape(placed, &path).expect(&name);
            let mut other = OcctBackend::new();
            other.set_geom_cache_dir(None);
            let back = other.load_shape(&path).expect(&name);
            same_facts(&name, &there, &other.display_mesh(back, 0.05).expect(&name));
        }
    }
}

// Value: protects=equal parts are meshed once and anything that changes a mesh changes its key;
// fails_when=each body is meshed for itself, or the shape or the deflection is left out of the
// key; why_new=new keys; seam=DisplayMeshStats, PlacedMesh::key; no_claim=none
#[test]
fn equal_parts_share_a_mesh_and_different_ones_do_not() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut b = keeping(dir.path());
    let plates: Vec<Handle> = (0..4)
        .map(|k| {
            let plate = plate_with_bore(&mut b);
            b.translate(plate, 0.0, 0.0, 10.1 * f64::from(k))
                .expect("placed")
        })
        .collect();
    let mut seen = b.display_meshes(&plates, &|_| 0.05);
    assert_eq!(b.display_mesh_stats().made, 1);
    let first = seen.remove(0).expect("mesh");
    for m in seen {
        assert_eq!(m.expect("mesh").key, first.key);
    }
    let drill = b.cylinder(8.001, 10.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, -2.0).expect("placed");
    let plate = b.box3(40.0, 30.0, 6.0).expect("plate");
    let wider = b.cut(plate, drill).expect("drilled");
    let mut key = |h: Handle, deflection: f64| {
        let m = b.display_meshes(&[h], &|_| deflection).remove(0);
        m.expect("mesh").key
    };
    assert_ne!(key(wider, 0.05), first.key);
    assert_ne!(key(plates[0], 0.02), first.key);
    assert_eq!(key(plates[0], 0.05), first.key);
}

#[test]
fn a_shape_that_does_not_mesh_is_an_error() {
    let mut b = OcctBackend::new();
    let cube = b.box3(1.0, 1.0, 1.0).expect("box");
    for deflection in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(b.display_mesh(cube, deflection).is_err(), "{deflection}");
    }
    assert!(b.display_mesh(Handle(9999), 0.1).is_err());
}

// Value: protects=shapes saved side by side are, file by file, those saved one after another, and
// one that cannot be written leaves the others alone; fails_when=a file gets another shape, or a
// failure is another shape's or stops the rest; why_new=save_shapes is new;
// seam=GeometryBackend::save_shapes; no_claim=how much faster it is
#[test]
fn shapes_saved_together_are_those_saved_alone() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut b = OcctBackend::new();
    let mut all: Vec<Handle> = shapes(&mut b).into_iter().map(|(_, h)| h).collect();
    // The same shape several times, and one that is not there.
    all.extend(all.clone());
    all.insert(3, Handle(9999));
    let to: Vec<_> = (all.iter().enumerate())
        .map(|(i, h)| (*h, dir.path().join(format!("{i}.shape"))))
        .collect();
    let written = b.save_shapes(&to);
    assert_eq!(written.len(), all.len());
    let alone = dir.path().join("alone.shape");
    for (i, ((h, path), written)) in to.iter().zip(&written).enumerate() {
        assert_eq!(written.is_err(), i == 3, "{i}: {written:?}");
        if i != 3 {
            b.save_shape(*h, &alone).expect("saved");
            let read = |p| std::fs::read(p).expect("read");
            assert!(read(path) == read(&alone), "{i}");
        }
    }
    assert!(!to[3].1.exists());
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
            // The vertex on the wall itself, not as rounded for drawing.
            let near = SubShape::Point(wide(m.positions[k]));
            let at = m.tris.iter().position(|t| t.contains(&(k as u32)));
            let face = m.tri_face[at.expect("used")];
            let on = (b.closest_points(SubShape::Face(wall, face), near)).expect("measured");
            let (p, n) = (on.a, wide(m.normals[k]));
            let n = n.map(|v| v / len(n));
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

/// The Bernstein-like weights of a clamped uniform cubic spline of `n` control points at `t`
/// (0..1), and the first control point they are for: how `surface_patch` reads its net.
fn cubic_weights(n: usize, t: f64) -> (usize, [f64; 4]) {
    let spans = n - 3;
    let knot = |i: usize| i.saturating_sub(3).min(spans) as f64 / spans as f64;
    let k = ((t * spans as f64) as usize).min(spans - 1) + 3;
    let mut w = [1.0, 0.0, 0.0, 0.0];
    for degree in 1..=3 {
        let mut next = [0.0; 4];
        for (j, v) in next.iter_mut().enumerate().take(degree + 1) {
            let i = k - degree + j;
            if j > 0 {
                *v += (t - knot(i)) / (knot(i + degree) - knot(i)) * w[j - 1];
            }
            if j < degree {
                *v += (knot(i + degree + 1) - t) / (knot(i + degree + 1) - knot(i + 1)) * w[j];
            }
        }
        w = next;
    }
    (k - 3, w)
}

/// Many waves are nearly as close to a plate as the closest one. These four patches were up to
/// 0.02 mm too long as long as the search passed over waves beside one it had tried, and tried
/// no more than 64.
#[test]
fn the_closest_of_many_waves_is_found() {
    let mut b = OcctBackend::new();
    for (size, n, height, seed) in [
        (100.0, 40, 0.2, 2),
        (200.0, 60, 0.3, 8),
        (200.0, 60, 0.3, 17),
        (60.0, 60, 0.1, 39),
    ] {
        // A net of control points at random heights of up to `height`.
        let mut state: u64 = seed * 7919;
        let mut roll = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 33) as f64 / (1u64 << 31) as f64
        };
        let step = size / (n - 1) as f64;
        let net: Vec<V3> = (0..n * n)
            .map(|i| {
                let (x, y) = ((i % n) as f64 * step, (i / n) as f64 * step);
                [x, y, height * (2.0 * roll() - 1.0)]
            })
            .collect();
        let face = b.surface_patch(n, &net).expect("patch");
        let plate = b.box3(size + 20.0, size + 20.0, 5.0).expect("plate");
        let plate = b.translate(plate, -10.0, -10.0, 1.0).expect("placed");

        // The highest point of a fine grid on the patch: the true distance is no longer.
        let grid: Vec<_> = (0..=1500)
            .map(|i| cubic_weights(n, f64::from(i) / 1500.0))
            .collect();
        let mut top = f64::MIN;
        for (row, wv) in &grid {
            let across: Vec<f64> = (0..n)
                .map(|x| (0..4).map(|q| wv[q] * net[(row + q) * n + x][2]).sum())
                .collect();
            for (x, wu) in &grid {
                top = top.max((0..4).map(|p| wu[p] * across[x + p]).sum());
            }
        }
        let c = b
            .closest_points(SubShape::Whole(face), SubShape::Whole(plate))
            .expect("measured");
        let long = c.distance - (1.0 - top);
        assert!(long < 1e-6, "{size} mm, {n} points, seed {seed}: {long}");
        assert!(long > -5e-4, "{size} mm, {n} points, seed {seed}: {long}");
        assert!((len(sub(c.a, c.b)) - c.distance).abs() < 1e-12);
    }
}

fn built(b: &mut OcctBackend, solid: &str) -> Handle {
    let src = format!("fn main() {{ process fdm; emit {solid}; }}");
    let design = datum_core::pipeline::compile(&src);
    assert!(design.accepted(), "{solid}: {:?}", design.diagnostics);
    datum_core::geom::lower(design.design.as_ref().expect("a design"), b).expect("lowers")
}

/// Two coils come close in many places at once, and the closest one is not where their meshes
/// are: this pair read 0.0002 mm too long.
#[test]
fn the_closest_place_of_two_coils_is_found() {
    let mut b = OcctBackend::new();
    let wide = built(
        &mut b,
        "sweep(circle_profile(3mm), helix_path(30mm, 4mm, 6))",
    );
    let narrow = built(
        &mut b,
        "sweep(circle_profile(2mm), helix_path(10mm, 3mm, 8))",
    );
    let axis = [-0.1392116923816502, 0.218044004868716, -0.4907827526330948];
    let at = [-23.26328158378601, -1.034943163394928, 7.910339962691069];
    let narrow = b
        .locate(narrow, axis, 0.111596743343398, at)
        .expect("placed");
    let c = b
        .closest_points(SubShape::Whole(wide), SubShape::Whole(narrow))
        .expect("measured");
    let apart = b.separation(wide, narrow).expect("separation");
    assert!(
        (c.distance - apart).abs() < 1e-6,
        "{} and {apart}",
        c.distance
    );
}

/// Walls that keep one distance over a whole area have no closest place to find, only one to
/// prove: that has to come to an end, for a shaft in its bore, a ball in its socket, a cone in
/// its seat and a rounded rim in its groove.
#[test]
fn walls_that_run_side_by_side_are_measured() {
    let mut b = OcctBackend::new();
    // The gap of the cones is 0.2 mm level, across walls that lean 10 mm over 20 mm.
    let cones = 0.2 * 20.0 / 10f64.hypot(20.0);
    for (what, hole, body, at, gap) in [
        (
            "bore",
            "cut(box(40mm, 40mm, 60mm), move(cylinder(20.4mm, 80mm, datum_z()), 20mm, 20mm, -10mm))",
            "cylinder(20mm, 60mm, datum_z())",
            [20.0, 20.0, 0.0],
            0.2,
        ),
        (
            "socket",
            "cut(box(30mm, 30mm, 15mm), move(sphere(20.4mm), 15mm, 15mm, 15mm))",
            "sphere(20mm)",
            [15.0, 15.0, 15.0],
            0.2,
        ),
        (
            "seat",
            "cut(box(60mm, 60mm, 20mm), move(cone(50.4mm, 30.4mm, 20mm, datum_z()), 30mm, 30mm, 0mm))",
            "cone(50mm, 30mm, 20mm, datum_z())",
            [30.0, 30.0, 0.0],
            cones,
        ),
        (
            "groove",
            "cut(box(30mm, 30mm, 8mm), move(revolve(circle_profile(4.4mm), 360deg, 10mm), 15mm, 15mm, 8mm))",
            "revolve(circle_profile(4mm), 360deg, 10mm)",
            [15.0, 15.0, 8.0],
            0.2,
        ),
    ] {
        let (hole, body) = (built(&mut b, hole), built(&mut b, body));
        let body = b.translate(body, at[0], at[1], at[2]).expect("placed");
        let c = b
            .closest_points(SubShape::Whole(hole), SubShape::Whole(body))
            .unwrap_or_else(|e| panic!("{what}: {}", e.message));
        assert!((c.distance - gap).abs() < 1e-6, "{what}: {}", c.distance);
    }
}

/// Looking along +Y with Z up.
const FRONT: RenderView = RenderView {
    direction: [0.0, 1.0, 0.0],
    up: [0.0, 0.0, 1.0],
    frame: None,
    clip: None,
    flat: true,
};
const WHITE: [u8; 3] = [255, 255, 255];

/// How many pixels of each colour a picture has.
fn colors_of(rgb: &[u8]) -> BTreeMap<[u8; 3], usize> {
    let mut out = BTreeMap::new();
    for p in rgb.as_chunks::<3>().0 {
        *out.entry(*p).or_default() += 1;
    }
    out
}

/// Every pixel of a flat picture has a colour its legend names.
#[test]
fn a_flat_picture_has_only_the_given_colours() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let thread = threaded(&mut b);
    let thread = b.translate(thread, 8.0, 8.0, 6.0).expect("placed");
    let faces = b.survey(plate).expect("survey").faces;
    // Neighbouring numbers, as a picture that tells faces apart by colour uses them.
    let mut given: Vec<[u8; 3]> = (0..faces).map(|k| [0, 0, 1 + k as u8]).collect();
    let items = [
        IdColored {
            shape: plate,
            colors: given.clone(),
        },
        IdColored {
            shape: thread,
            colors: vec![[200, 101, 3]],
        },
    ];
    let view = RenderView {
        direction: [1.0, 1.0, -1.0],
        ..FRONT
    };
    for clip in [None, Some(([0.0, -1.0, 0.0], -15.0))] {
        let rgb = b
            .render_ids(&items, &RenderView { clip, ..view }, 320, 240)
            .expect("rendered");
        let seen = colors_of(&rgb);
        given.extend([[200, 101, 3], WHITE]);
        assert!(seen.keys().all(|c| given.contains(c)), "{seen:?}");
        // Three sides, or two and the bore; the screw and the background.
        assert!(seen.len() >= 5, "{seen:?}");
    }
}

#[test]
fn a_frame_sets_the_scale_of_a_picture() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let item = IdColored {
        shape: cube,
        colors: vec![[10, 20, 30]],
    };
    // 40 mm high: 0.2 mm a pixel across the wide picture, 0.1 mm across the tall one.
    for (w, h, side) in [(400u32, 200u32, 50usize), (200, 400, 100)] {
        let view = RenderView {
            // The cube is 5 mm left of the middle.
            frame: Some(([10.0, 5.0, 5.0], 40.0)),
            ..FRONT
        };
        let rgb = b
            .render_ids(std::slice::from_ref(&item), &view, w, h)
            .expect("rendered");
        let drawn: Vec<(usize, usize)> = (rgb.as_chunks::<3>().0.iter().enumerate())
            .filter(|(_, p)| **p != WHITE)
            .map(|(i, _)| (i % w as usize, i / w as usize))
            .collect();
        let range = |v: &dyn Fn(&(usize, usize)) -> usize| {
            let all = drawn.iter().map(v);
            (all.clone().min().expect("drawn"), all.max().expect("drawn"))
        };
        let ((x0, x1), (y0, y1)) = (range(&|p| p.0), range(&|p| p.1));
        let near = |a: usize, b: usize| a.abs_diff(b) <= 1;
        assert!(
            near(x1 - x0 + 1, side) && near(y1 - y0 + 1, side),
            "{w}x{h}"
        );
        assert!(near(x1 + 1, w as usize / 2), "{w}x{h}: {x0}..{x1}");
        assert!(near(y0 + side / 2, h as usize / 2), "{w}x{h}: {y0}..{y1}");
    }
}

#[test]
fn a_cut_shows_the_inside() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let m = b.display_mesh(plate, 0.1).expect("mesh");
    let bore = (m.faces.iter())
        .position(|f| matches!(f.surface, FaceSurface::Cylinder { .. }))
        .expect("a bore");
    let mut each = vec![[200, 0, 0]; m.faces.len()];
    each[bore] = [0, 0, 200];
    // 48 x 12 mm at 10 pixels per mm around the 40 x 6 mm plate.
    let frame = Some(([20.0, 15.0, 3.0], 12.0));
    let half = Some(([0.0, -1.0, 0.0], -15.0));
    let mut draw = |colors: &[[u8; 3]], clip| {
        let item = IdColored {
            shape: plate,
            colors: colors.to_vec(),
        };
        let view = RenderView {
            frame,
            clip,
            ..FRONT
        };
        colors_of(&b.render_ids(&[item], &view, 480, 120).expect("rendered"))
    };
    let near = |n: usize, want: usize| n.abs_diff(want) * 50 < want;

    let whole = draw(&each, None);
    assert!(near(whole[&[200, 0, 0]], 24000) && !whole.contains_key(&[0, 0, 200]));
    // Cut through the middle, the bore's far half is all there is of a face; the material
    // beside it belongs to none.
    let cut = draw(&each, half);
    assert!(near(cut[&[0, 0, 200]], 4800), "{cut:?}");
    assert!(cut.get(&[200, 0, 0]).is_none_or(|n| *n < 100), "{cut:?}");
    // A shape of one colour fills the cut with it.
    let cut = draw(&[[7, 8, 9]], half);
    assert!(near(cut[&[7, 8, 9]], 24000), "{cut:?}");
}

/// Meshes are kept from one picture to the next, and never show in it.
#[test]
fn a_picture_does_not_depend_on_the_ones_before() {
    let far = RenderView {
        direction: [1.0, 1.0, -1.0],
        ..FRONT
    };
    let near = RenderView {
        frame: Some(([20.0, 11.0, 6.0], 2.0)),
        ..far
    };
    let draw = |views: &[RenderView]| {
        let mut b = OcctBackend::new();
        let item = IdColored {
            shape: plate_with_bore(&mut b),
            colors: vec![[1, 2, 3]],
        };
        let mut draw = |v| b.render_ids(std::slice::from_ref(&item), v, 160, 120);
        let mut pictures = views.iter().map(|v| draw(v).expect("rendered"));
        pictures.next_back().expect("a picture")
    };
    assert!(draw(&[near, far]) == draw(&[far]));
    assert!(draw(&[far, far, near]) == draw(&[near]));
}

#[test]
fn a_shaded_picture_has_light_and_lines() {
    let mut b = OcctBackend::new();
    let ball = b.sphere(10.0).expect("ball");
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let cube = b.translate(cube, 10.0, -5.0, -5.0).expect("moved");
    let items = [(ball, [200, 60, 60]), (cube, [60, 60, 200])].map(|(shape, c)| IdColored {
        shape,
        colors: vec![c],
    });
    let view = RenderView {
        flat: false,
        ..FRONT
    };
    let seen = colors_of(&b.render_ids(&items, &view, 320, 240).expect("rendered"));
    let reds = seen
        .keys()
        .filter(|c| c[0] > c[2].saturating_add(40))
        .count();
    assert!(reds > 20, "the ball has {reds} shades");
    assert!(seen[&[0, 0, 0]] > 200, "the box has an outline");
}

#[test]
fn a_picture_that_cannot_be_drawn_is_an_error() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let item = |n: usize| IdColored {
        shape: cube,
        colors: vec![[1, 2, 3]; n],
    };
    let mut fails = |items: &[IdColored], view: RenderView, w| {
        b.render_ids(items, &view, w, 48)
            .expect_err("refused")
            .message
    };
    assert!(fails(&[item(5)], FRONT, 64).contains("6 faces but 5 colours"));
    fails(&[item(0)], FRONT, 64);
    fails(&[], FRONT, 64);
    fails(&[item(1)], FRONT, 0);
    let none = [0.0; 3];
    for view in [
        RenderView {
            direction: none,
            ..FRONT
        },
        RenderView {
            frame: Some((none, 0.0)),
            ..FRONT
        },
        RenderView {
            clip: Some((none, 1.0)),
            ..FRONT
        },
    ] {
        fails(&[item(1)], view, 64);
    }
}

/// A point in a bore, on its axis too, where every point of the wall is equally close: to the
/// whole plate, and to each face alone, as a lookup asks it. Of the flat sides the rim is
/// closest, which their meshes only follow in chords.
#[test]
fn a_point_in_a_bore_is_measured_to_every_face() {
    let dir = tempfile::tempdir().expect("tempdir");
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let path = dir.path().join("plate.shape");
    b.save_shape(plate, &path).expect("saved");
    let plate = b.load_shape(&path).expect("loaded");
    let m = b.display_mesh(plate, 0.1).expect("mesh");
    for off in [0.0, 0.001, 0.1, 1.0, 3.0] {
        // Off the axis along both sides, towards no edge of the mesh in particular.
        let p = [20.0 - 0.6 * off, 15.0 + 0.8 * off, 2.5];
        let wall = 4.0 - off;
        let mut measure = |of: SubShape| {
            let c = b.closest_points(of, SubShape::Point(p)).expect("measured");
            let back = b.closest_points(SubShape::Point(p), of).expect("measured");
            assert!((c.distance - back.distance).abs() < 1e-9);
            assert!((len(sub(c.a, p)) - c.distance).abs() < 1e-9);
            c.distance
        };
        let d = measure(SubShape::Whole(plate));
        assert!((d - wall).abs() < 1e-9, "{off}: {d}");
        for (k, f) in m.faces.iter().enumerate() {
            let want = match f.surface {
                FaceSurface::Cylinder { .. } => wall,
                FaceSurface::Plane { normal, .. } if normal[2] > 0.5 => wall.hypot(3.5),
                FaceSurface::Plane { normal, .. } if normal[2] < -0.5 => wall.hypot(2.5),
                FaceSurface::Plane { origin, normal } => dot(sub(origin, p), normal).abs(),
                _ => panic!("{f:?}"),
            };
            let d = measure(SubShape::Face(plate, k as u32));
            assert!((d - want).abs() < 1e-9, "{off}, face {k}: {d}, not {want}");
        }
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

/// Every edge of a turned and moved body begins and ends where its curve does, and an arc runs
/// counter-clockwise about its axis: half its length from the first end is its middle.
#[test]
fn edges_know_their_exact_ends() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let wedge = b.cylinder(20.0, 5.0).expect("disc");
    let corner = b.box3(30.0, 30.0, 30.0).expect("box");
    let wedge = b.intersect(wedge, corner).expect("a quarter of the disc");
    for shape in [plate, wedge] {
        let turned = b.rotate(shape, 0.3, -0.5, 0.8, 0.45).expect("turned");
        let placed = b.translate(turned, 1000.0, -300.0, 70.0).expect("placed");
        let m = b.display_mesh(placed, 0.1).expect("mesh");
        let mut arcs = 0;
        for (k, e) in m.edges.iter().enumerate() {
            if e.points.is_empty() {
                continue;
            }
            for (end, drawn) in e.ends.iter().zip([e.points.first(), e.points.last()]) {
                let drawn = wide(*drawn.expect("a point"));
                // The polyline may run the other way round.
                let other = if close(*end, e.ends[0], 0.0) {
                    e.ends[1]
                } else {
                    e.ends[0]
                };
                assert!(
                    close(*end, drawn, 1e-4) || close(other, drawn, 1e-4),
                    "edge {k}"
                );
            }
            let middle = b
                .point_on(
                    SubShape::Edge(placed, k as u32),
                    PointRule::Middle,
                    e.ends[0],
                )
                .expect("a middle");
            let want = match &e.curve {
                EdgeCurve::Line { .. } => {
                    std::array::from_fn(|i| 0.5 * (e.ends[0][i] + e.ends[1][i]))
                }
                EdgeCurve::Circle {
                    center,
                    axis,
                    radius,
                    ..
                } => {
                    arcs += 1;
                    let out = sub(e.ends[0], *center);
                    let side = cross(*axis, out);
                    let (s, c) = (0.5 * e.length / radius).sin_cos();
                    std::array::from_fn(|i| center[i] + out[i] * c + side[i] * s)
                }
                EdgeCurve::Other { kind } => panic!("{kind}"),
            };
            assert!(
                close(middle, want, 1e-9),
                "edge {k}: {middle:?}, not {want:?}"
            );
        }
        assert!(arcs >= 2);
    }
}

/// On the flank of a real thread, which has no formula: every answer lies on the surface (or the
/// edge), keeps its other condition, and is the one near the point that was asked with.
#[test]
fn points_of_free_form_faces_and_edges_are_exact() {
    let mut b = OcctBackend::new();
    let thread = threaded(&mut b);
    let m = b.display_mesh(thread, 0.05).expect("mesh");
    let (normal, offset) = ([0.6, 0.8, 0.0], 0.25);
    let from = [9.0, 11.0, 4.3];
    let mut seen = [0; 7];
    for (k, e) in m.edges.iter().enumerate() {
        if !matches!(e.curve, EdgeCurve::Other { .. }) || e.points.len() < 3 {
            continue;
        }
        let on = SubShape::Edge(thread, k as u32);
        let off = |b: &mut OcctBackend, p: V3| {
            let c = b.closest_points(on, SubShape::Point(p)).expect("measured");
            c.distance
        };
        let middle = b
            .point_on(on, PointRule::Middle, [0.0; 3])
            .expect("a middle");
        assert!(off(&mut b, middle) < 1e-9);
        // Each crossing of the polyline with the plane stands for one of the curve.
        for w in line(e).windows(2) {
            let h = [0, 1].map(|i| dot(w[i], normal) - offset);
            if h[0] * h[1] >= 0.0 {
                continue;
            }
            let t = h[0] / (h[0] - h[1]);
            let near: V3 = std::array::from_fn(|i| w[0][i] + t * (w[1][i] - w[0][i]));
            let rule = PointRule::OnPlane { normal, offset };
            let p = b.point_on(on, rule, near).expect("a crossing");
            assert!(
                close(p, near, 0.2) && off(&mut b, p) < 1e-9,
                "{p:?} near {near:?}"
            );
            assert!((dot(p, normal) - offset).abs() < 1e-9);
            seen[0] += 1;
        }
        // The nearest point of all is the foot of a perpendicular, unless it is an end.
        let found = b
            .closest_points(on, SubShape::Point(from))
            .expect("measured");
        if !e.ends.iter().any(|end| close(*end, found.a, 1e-6)) {
            let p = (b.point_on(on, PointRule::Foot { from }, found.a)).expect("a foot");
            assert!(close(p, found.a, 1e-6), "{p:?}, not {:?}", found.a);
            seen[1] += 1;
        }
    }
    for (k, f) in m.faces.iter().enumerate() {
        if !matches!(f.surface, FaceSurface::Other { .. }) {
            continue;
        }
        let on = SubShape::Face(thread, k as u32);
        for (t, _) in m
            .tris
            .iter()
            .zip(&m.tri_face)
            .filter(|(_, f)| **f == k as u32)
            .step_by(40)
        {
            let c = t.map(|v| wide(m.positions[v as usize]));
            let mid: V3 = std::array::from_fn(|i| (c[0][i] + c[1][i] + c[2][i]) / 3.0);
            // A plane through the middle of the triangle cuts the face there.
            let offset = dot(mid, normal);
            let p = b
                .point_on(on, PointRule::OnPlane { normal, offset }, mid)
                .expect("a point of the cut");
            let d = b
                .closest_points(on, SubShape::Point(p))
                .expect("measured")
                .distance;
            assert!(d < 1e-8 && (dot(p, normal) - offset).abs() < 1e-9, "{d}");
            assert!(close(p, mid, 0.1), "{p:?} near {mid:?}");
            seen[2] += 1;
            // Beside a corner of the triangle, most of them on the border: the cut ends there, and
            // only the surface goes on.
            let beside: V3 = std::array::from_fn(|i| c[0][i] + 0.05 * (c[0][i] - mid[i]));
            let offset = dot(beside, normal);
            let rule = PointRule::OnPlane { normal, offset };
            if let Ok(p) = b.point_on(on, rule, beside) {
                let d = b
                    .closest_points(on, SubShape::Point(p))
                    .expect("measured")
                    .distance;
                assert!(d < 1e-6 && (dot(p, normal) - offset).abs() < 1e-9, "{d}");
                seen[6] += 1;
            }
            let offset = dot(mid, normal);
            // Seen from straight above a place of the face, the foot is that place.
            let up = b
                .closest_points(on, SubShape::Point(mid))
                .expect("measured")
                .a;
            let n = wide(m.normals[t[0] as usize]);
            let off: V3 = std::array::from_fn(|i| up[i] + 0.05 * n[i]);
            let foot = b
                .closest_points(on, SubShape::Point(off))
                .expect("measured");
            if let Ok(p) = b.point_on(on, PointRule::Foot { from: off }, foot.a) {
                assert!(close(p, foot.a, 1e-7), "{p:?}, not {:?}", foot.a);
                seen[3] += 1;
            }
            let rule = PointRule::FootOnPlane {
                from,
                normal,
                offset,
            };
            if let Ok(p) = b.point_on(on, rule, mid) {
                let d = b
                    .closest_points(on, SubShape::Point(p))
                    .expect("measured")
                    .distance;
                assert!(d < 1e-8 && (dot(p, normal) - offset).abs() < 1e-9);
                seen[4] += 1;
            }
            let e = b
                .point_on(on, PointRule::Middle, mid)
                .expect_err("a face has no middle");
            assert!(e.message.contains("no such point"), "{}", e.message);
            seen[5] += 1;
        }
    }
    assert!(seen.iter().all(|n| *n > 0), "{seen:?}");
}

#[test]
fn crossing_edges_meet_where_they_cross() {
    let mut b = OcctBackend::new();
    // The rim of a disc on a plate runs over two of the plate's edges.
    let plate = b.box3(20.0, 20.0, 4.0).expect("plate");
    let disc = b.cylinder(20.0, 2.0).expect("disc");
    let disc = b.translate(disc, 20.0, 8.0, 4.0).expect("placed");
    let (mp, md) = (
        b.display_mesh(plate, 0.1).expect("mesh"),
        b.display_mesh(disc, 0.1).expect("mesh"),
    );
    let edge = |m: &DisplayMesh, at: &dyn Fn(V3) -> bool| {
        let all = |e: &DisplayEdge| !e.points.is_empty() && line(e).iter().all(|p| at(*p));
        m.edges.iter().position(all).expect("the edge") as u32
    };
    let side = edge(&mp, &|p| {
        (p[0] - 20.0).abs() < 1e-9 && (p[2] - 4.0).abs() < 1e-9
    });
    let rim = edge(&md, &|p| (p[2] - 4.0).abs() < 1e-9);
    let top = edge(&md, &|p| (p[2] - 6.0).abs() < 1e-9);
    let mut cross = |other: u32, near: V3| {
        let rule = PointRule::Crossing(SubShape::Edge(disc, other));
        b.point_on(SubShape::Edge(plate, side), rule, near)
    };
    let p = cross(rim, [19.9, 17.9, 4.02]).expect("they cross");
    assert!(close(p, [20.0, 18.0, 4.0], 1e-9), "{p:?}");
    let e = cross(top, [19.9, 17.9, 5.0]).expect_err("2 mm apart");
    assert!(e.message.contains("pass each other"), "{}", e.message);
}
