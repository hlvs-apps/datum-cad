//! The kernel-neutral B-rep description (`GeometryBackend::describe_brep`) is COMPLETE: a
//! shape rebuilt from nothing but its description (`OcctBackend::brep_rebuild`) measures
//! like the original — volume and area within 1e-6 relative, the same centroid and tight
//! box, the same solids / shells / faces / edges and face kinds — and is as valid
//! (`BRepCheck_Analyzer`). Run over simple primitives (every surface kind, mirrored and
//! moved frames, a printed thread, a helical sweep) and over EVERY example that builds
//! (gears, point-path sweeps, imported STEP / STL parts). The description is deterministic,
//! and every one becomes a Fusion frozen body (`datum-param`) deterministically.

use std::path::{Path, PathBuf};

use datum_core::geom::{lower, BrepCurve, BrepDesc, BrepSurface, GeometryBackend, Handle};
use datum_core::inspect::Survey;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use datum_param::targets::fusion::brep::frozen_body_ts;

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every example (each file, each sub-directory as a module), as the memo gate walks them.
fn example_paths() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            if p.is_dir() {
                out.push(p.clone());
                walk(&p, out);
            } else if p.extension().and_then(|e| e.to_str()) == Some("datum") {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(&workspace_root().join("examples"), &mut out);
    out
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

fn build(b: &mut OcctBackend, body: &str) -> Handle {
    let src = format!("fn main() {{ process fdm; emit t(); }}\nfn t() -> Solid {{ {body} }}\n");
    let design = compile(&src);
    assert!(
        design.accepted(),
        "compile {body}: {:?}",
        design.diagnostics
    );
    lower(design.design.as_ref().unwrap(), b).expect("lowers")
}

/// The kinds a description uses, for the report: `plane 6, cylinder 1, … | line 12, …`.
fn kinds(d: &BrepDesc) -> String {
    let mut s = std::collections::BTreeMap::<&str, usize>::new();
    for f in &d.faces {
        *s.entry(f.surface.kind()).or_default() += 1;
        if let BrepSurface::BSpline(b) = &f.surface {
            if b.u_periodic || b.v_periodic {
                *s.entry("periodic bspline").or_default() += 1;
            }
            if b.weights.is_some() {
                *s.entry("rational bspline").or_default() += 1;
            }
        }
        if f.loops
            .iter()
            .flat_map(|l| &l.coedges)
            .any(|c| c.pcurve.is_none())
        {
            *s.entry("no pcurves").or_default() += 1;
        }
    }
    let mut c = std::collections::BTreeMap::<&str, usize>::new();
    for e in &d.edges {
        *c.entry(e.curve.as_ref().map_or("degenerate", BrepCurve::kind))
            .or_default() += 1;
        if let Some(BrepCurve::BSpline(b)) = &e.curve {
            if b.weights.is_some() {
                *c.entry("rational bspline").or_default() += 1;
            }
        }
    }
    let j = |m: std::collections::BTreeMap<&str, usize>| {
        m.into_iter()
            .map(|(k, n)| format!("{k} {n}"))
            .collect::<Vec<_>>()
            .join(", ")
    };
    format!("{} | {}", j(s), j(c))
}

/// The deviations of `b` from `a`, empty when within the tolerances.
fn compare(a: &Survey, b: &Survey) -> Vec<String> {
    let mut out = Vec::new();
    let rel = |x: f64, y: f64| (x - y).abs() / x.abs().max(y.abs()).max(1e-300);
    if rel(a.volume, b.volume) > 1e-6 {
        out.push(format!("volume {} vs {}", a.volume, b.volume));
    }
    if rel(a.area, b.area) > 1e-6 {
        out.push(format!("area {} vs {}", a.area, b.area));
    }
    let diag = (0..3)
        .map(|i| (a.bbox_max[i] - a.bbox_min[i]).powi(2))
        .sum::<f64>()
        .sqrt();
    let tol = 1e-6 * diag.max(1.0);
    for i in 0..3 {
        if (a.centroid[i] - b.centroid[i]).abs() > tol {
            out.push(format!("centroid {:?} vs {:?}", a.centroid, b.centroid));
            break;
        }
    }
    for i in 0..3 {
        if (a.bbox_min[i] - b.bbox_min[i]).abs() > tol
            || (a.bbox_max[i] - b.bbox_max[i]).abs() > tol
        {
            out.push(format!(
                "box {:?}..{:?} vs {:?}..{:?}",
                a.bbox_min, a.bbox_max, b.bbox_min, b.bbox_max
            ));
            break;
        }
    }
    if (a.solids, a.shells, a.faces, a.edges) != (b.solids, b.shells, b.faces, b.edges) {
        out.push(format!(
            "topology {}/{}/{}/{} vs {}/{}/{}/{}",
            a.solids, a.shells, a.faces, a.edges, b.solids, b.shells, b.faces, b.edges
        ));
    }
    // The exact conversions (Bézier, surface of revolution / extrusion -> B-spline; an offset
    // surface -> its elementary equivalent) are the only kind changes allowed.
    let mut ka = a.face_kinds;
    for k in [5, 7, 8] {
        ka[6] += std::mem::take(&mut ka[k]);
    }
    let offsets = std::mem::take(&mut ka[9]);
    let kb = b.face_kinds;
    let same = if offsets == 0 {
        ka == kb
    } else {
        ka[6..].iter().eq(kb[6..].iter())
            && ka[..5].iter().sum::<usize>() + offsets == kb[..5].iter().sum::<usize>()
    };
    if !same {
        out.push(format!(
            "face kinds {:?} vs {:?}",
            a.face_kinds, b.face_kinds
        ));
    }
    out
}

/// Describe `h`, rebuild it, compare. `Ok(report line)` or `Err(what differs)`.
fn round_trip(b: &mut OcctBackend, name: &str, h: Handle) -> Result<String, String> {
    let d = b
        .describe_brep(h)
        .map_err(|e| format!("{name}: describe: {e} ({:?})", e.code))?;
    let again = b.describe_brep(h).expect("second description");
    if again != d {
        return Err(format!("{name}: two descriptions of one shape differ"));
    }
    // Every description is also a Fusion frozen body (the writer refuses nothing datum
    // builds), byte for byte the same each time.
    let ts = frozen_body_ts(&d, name).map_err(|e| format!("{name}: Fusion writer: {e}"))?;
    if frozen_body_ts(&again, name).ok().as_ref() != Some(&ts) {
        return Err(format!("{name}: the Fusion writer is not deterministic"));
    }
    let r = b
        .brep_rebuild(&d)
        .map_err(|e| format!("{name}: rebuild: {e}"))?;
    let (sa, sb) = (b.survey(h), b.survey(r));
    let (sa, sb) = match (sa, sb) {
        (Ok(a), Ok(b)) => (a, b),
        // An empty shape (nothing to measure) rebuilds as an empty shape.
        (Err(_), Err(_)) if d.faces.is_empty() => {
            return Ok(format!("{name}: no faces (nothing to measure)"));
        }
        (a, b) => return Err(format!("{name}: survey {:?} / {:?}", a.err(), b.err())),
    };
    let mut diffs = compare(&sa, &sb);
    let (va, vb) = (
        b.brep_check_valid(h).unwrap(),
        b.brep_check_valid(r).unwrap(),
    );
    if va && !vb {
        diffs.push("the original is valid, the rebuild is not".into());
    }
    if !diffs.is_empty() {
        return Err(format!("{name}: {}", diffs.join("; ")));
    }
    let dv = (sa.volume - sb.volume).abs() / sa.volume.abs().max(1e-300);
    let da = (sa.area - sb.area).abs() / sa.area.abs().max(1e-300);
    Ok(format!(
        "{name}: {} faces, {} edges, valid {va}/{vb}, dV {dv:.1e}, dA {da:.1e} [{}]",
        d.faces.len(),
        d.edges.len(),
        kinds(&d)
    ))
}

/// Every analytic surface kind and frame handedness datum builds, a printed thread and a
/// helical sweep: all round-trip, and each kind really occurs.
#[test]
fn primitives_round_trip_exactly() {
    let mut b = backend();
    let cases: &[(&str, &str)] = &[
        ("box", "return move(box(12mm, 8mm, 5mm), 3mm, 4mm, 0mm);"),
        ("cylinder", "return cylinder(6mm, 5mm, datum_z());"),
        ("frustum", "return cone(10mm, 4mm, 8mm, datum_z());"),
        ("point cone", "return cone(10mm, 0mm, 8mm, datum_z());"),
        ("sphere", "return move(sphere(9mm), 1mm, 2mm, 3mm);"),
        ("torus rounds", "return fillet(cylinder(20mm, 6mm, datum_z()), 2mm);"),
        ("revolved wedge", "return revolve(10mm, 4mm, 120deg, datum_z());"),
        (
            "plate with a bore, turned",
            "return rotate(move(bore_hole(box(30mm, 20mm, 6mm), 8mm, datum_z()), -15mm, -10mm, 0mm), 1, 1, 0, 33deg);",
        ),
        (
            "mirrored cone and sphere",
            "return mirror(fuse(cone(10mm, 4mm, 8mm, datum_z()), move(sphere(6mm), 0mm, 0mm, 8mm)), 1, 0.3, 0.2);",
        ),
        ("printed M6 screw", "return printed_thread(6mm, 1mm, 12mm);"),
        ("printed M8 hole cutter", "return printed_thread_hole(8mm, 1.25mm, 10mm);"),
        (
            "helix sweep",
            "return sweep(polygon_profile([(0mm, -0.4mm), (0.6mm, -0.1mm), (0.6mm, 0.1mm), (0mm, 0.4mm)]), helix_path(3mm, 1mm, 3));",
        ),
        (
            "extruded closed spline",
            "return extrude(spline_profile([(6mm, 0mm), (2mm, 4mm), (-5mm, 2mm), (-4mm, -2mm), (0mm, -3mm)]), 5mm, datum_z());",
        ),
        (
            "lofted closed splines",
            "return loft([spline_profile([(6mm, 0mm), (2mm, 4mm), (-5mm, 2mm), (-4mm, -2mm), (0mm, -3mm)]), spline_profile([(4mm, 0mm), (1mm, 3mm), (-3mm, 2mm), (-3mm, -1mm), (0mm, -2mm)])], 8mm, datum_z());",
        ),
    ];
    let mut report = Vec::new();
    let mut fails = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for (name, body) in cases {
        let h = build(&mut b, body);
        match round_trip(&mut b, name, h) {
            Ok(line) => report.push(line),
            Err(e) => fails.push(e),
        }
        if let Ok(d) = b.describe_brep(h) {
            for f in &d.faces {
                seen.insert(f.surface.kind());
                if let BrepSurface::Plane { frame } | BrepSurface::Cylinder { frame, .. } =
                    &f.surface
                {
                    seen.insert(if frame.right_handed() {
                        "right-handed"
                    } else {
                        "left-handed"
                    });
                }
            }
        }
    }
    eprintln!("{}", report.join("\n"));
    assert!(
        fails.is_empty(),
        "round trips failed:\n{}",
        fails.join("\n")
    );
    for kind in [
        "plane",
        "cylinder",
        "cone",
        "sphere",
        "torus",
        "bspline",
        "left-handed",
    ] {
        assert!(
            seen.contains(kind),
            "no primitive exercised a {kind} face: {seen:?}"
        );
    }
}

/// An imported STL mesh (a shell or compound of triangle faces) round-trips too.
#[test]
fn an_imported_stl_round_trips() {
    let dir = std::env::temp_dir().join(format!("datum_brep_desc_stl_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut b = backend();
    let solid = build(
        &mut b,
        "return fuse(box(10mm, 8mm, 6mm), move(cylinder(6mm, 9mm, datum_z()), 5mm, 4mm, 0mm));",
    );
    let path = dir.join("part.stl");
    b.write_stl(solid, &path, 0.1).expect("write the STL");
    let (h, _) = b.import_stl(&path).expect("import the STL");
    let line = round_trip(&mut b, "STL import", h);
    let _ = std::fs::remove_dir_all(&dir);
    let line = line.unwrap_or_else(|e| panic!("{e}"));
    eprintln!("{line}");
}

/// A STEP whose face lies on a PERIODIC B-spline surface (a closed NURBS face as Rhino and
/// other CAD tools write it; the fixture's side face reads back `IsUPeriodic`) is described
/// as a clamped B-spline over the face's own parameter range, keeping the parameter values
/// so its pcurves stay valid: it round-trips and is a Fusion frozen body, which takes
/// clamped NURBS only.
#[test]
fn an_imported_periodic_bspline_face_round_trips() {
    let mut b = backend();
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/periodic_bspline_cylinder.step");
    let (h, _) = b.import_step(&path).expect("import the STEP");
    let d = b.describe_brep(h).expect("describe");
    let mut bsplines = 0;
    for f in &d.faces {
        if let BrepSurface::BSpline(s) = &f.surface {
            bsplines += 1;
            assert!(
                !s.u_periodic && !s.v_periodic,
                "a periodic surface was described"
            );
        }
    }
    assert_eq!(bsplines, 1, "the fixture's side face is a B-spline");
    let line = round_trip(&mut b, "periodic B-spline STEP", h).unwrap_or_else(|e| panic!("{e}"));
    eprintln!("{line}");
}

/// Every example that builds round-trips — gears, point-path sweeps, imported STEP / STL.
#[test]
fn every_example_round_trips_exactly() {
    let mut report = Vec::new();
    let mut fails = Vec::new();
    for path in example_paths() {
        let Some(design) = compile_path(&path).design else {
            continue;
        };
        let name = path
            .strip_prefix(workspace_root().join("examples"))
            .unwrap_or(&path)
            .to_string_lossy()
            .into_owned();
        let mut b = backend();
        let Ok(h) = lower(&design, &mut b) else {
            continue;
        };
        match round_trip(&mut b, &name, h) {
            Ok(line) => report.push(line),
            Err(e) => fails.push(e),
        }
    }
    eprintln!("{}", report.join("\n"));
    assert!(
        fails.is_empty(),
        "round trips failed:\n{}",
        fails.join("\n")
    );
    assert!(
        report.len() > 30,
        "too few examples built: {}",
        report.len()
    );
}
