//! What a STEP file holds is what was built: every kind of profile, offset outward and inward,
//! made into a body in every way, written and read back with the same bodies, faces, volume,
//! area and box.

mod common;

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::inspect::Survey;
use datum_core::pipeline::compile;
use datum_core::step_names::NamedNode;
use datum_occt::OcctBackend;
use std::path::Path;

/// How far (mm) a written face may lie from the one that was built.
const WITHIN_MM: f64 = 1.0e-4;

/// Every kind of profile, by name. All of them fit into a square of 26 mm around the origin and
/// can be offset by 1 mm inward.
const PROFILES: [(&str, &str); 11] = [
    ("circle", "circle_profile(18mm)"),
    ("ellipse", "ellipse_profile(20mm, 12mm)"),
    ("upright ellipse", "ellipse_profile(12mm, 20mm)"),
    (
        "spline",
        "spline_profile([(9mm, 0mm), (5mm, 7mm), (-6mm, 6mm), (-9mm, -3mm), (0mm, -8mm)])",
    ),
    ("rectangle", "rect_profile(20mm, 12mm)"),
    ("hexagon", "regular_profile(6, 16mm)"),
    ("rounded rectangle", "rounded_rect_profile(20mm, 12mm, 3mm)"),
    (
        "polygon",
        "polygon_profile([(-9mm, -8mm), (9mm, -8mm), (9mm, 0mm), (0mm, 0mm), (0mm, 8mm), (-9mm, 8mm)])",
    ),
    (
        "outline",
        "outline_profile([line_to((8mm, -7mm)), arc_through((11mm, 0mm), (8mm, 7mm)), line_to((-8mm, 7mm)), line_to((-8mm, -7mm))])",
    ),
    ("sector", "sector_profile(4mm, 12mm, 20deg, 160deg)"),
    ("filleted", "fillet_profile(rect_profile(18mm, 14mm), [3mm, 0mm, 2mm, 4mm])"),
];

/// Every way to make a body of the profile `P`. The first [`PLAIN`] are tried with every profile, the
/// others with an ellipse and a spline, whose offsets are curves of a kind of their own.
const BODIES: [(&str, &str); 8] = [
    ("extruded", "return extrude(P, 7mm, datum_z());"),
    (
        "ring",
        "return cut(extrude(offset_profile(P, 1.1mm), 7mm, datum_z()), move(extrude(P, 9mm, datum_z()), 0mm, 0mm, -1mm));",
    ),
    ("turned", "return revolve(P, 360deg, 25mm);"),
    ("turned a part of the way", "return revolve(P, 75deg, 25mm);"),
    ("swept", "return sweep(P, arc_path(40mm, 70deg));"),
    (
        "lofted",
        "return loft([P, offset_profile(P, 1.5mm)], 9mm, datum_z());",
    ),
    (
        "drilled",
        "return cut(extrude(P, 7mm, datum_z()), move(cylinder(3mm, 9mm, datum_z()), 0mm, 6mm, -1mm));",
    ),
    (
        "turned over",
        "return mirror(rotate(move(extrude(P, 7mm, datum_z()), 3mm, 4mm, 5mm), 1, 2, 3, 40deg), 0, 1, 1);",
    ),
];

const PLAIN: usize = 3;

fn built(b: &mut OcctBackend, body: &str) -> Result<Handle, String> {
    let src = format!("fn main() {{ process fdm; emit p(); }}\nfn p() -> Solid {{ {body} }}");
    let result = compile(&src);
    if !result.accepted() {
        return Err(format!("{:?}", result.diagnostics));
    }
    let design = result.design.as_ref().ok_or("no design")?;
    lower(design, b).map_err(|d| format!("{d:?}"))
}

/// What is different about `h` once it was written and read back.
fn lost(b: &mut OcctBackend, h: Handle, dir: &Path) -> Option<String> {
    let file = dir.join("part.step");
    let before = b.survey(h).expect("survey");
    if let Err(e) = b.write_step(h, &file) {
        return Some(format!("not written: {}", e.message));
    }
    match b.import_step(&file) {
        Ok((back, _)) => difference(&before, &b.survey(back).expect("survey what came back")),
        Err(e) => Some(format!("not read back: {}", e.message)),
    }
}

/// What differs between two bodies that should be the same to within [`WITHIN_MM`].
fn difference(a: &Survey, b: &Survey) -> Option<String> {
    let mut out = Vec::new();
    for (what, x, y) in [
        ("solids", a.solids, b.solids),
        ("shells", a.shells, b.shells),
        ("faces", a.faces, b.faces),
    ] {
        if x != y {
            out.push(format!("{what} {x} -> {y}"));
        }
    }
    let within = [
        ("volume", a.volume, b.volume, a.area * WITHIN_MM),
        ("area", a.area, b.area, a.area.sqrt() * 8.0 * WITHIN_MM),
    ];
    let corners = [
        ("box min", a.bbox_min, b.bbox_min),
        ("box max", a.bbox_max, b.bbox_max),
    ];
    let corners = (corners.into_iter())
        .flat_map(|(what, p, q)| (0..3).map(move |k| (what, p[k], q[k], WITHIN_MM)));
    for (what, x, y, within) in within.into_iter().chain(corners) {
        if (x - y).abs() > within {
            out.push(format!("{what} {x} -> {y}"));
        }
    }
    (!out.is_empty()).then(|| out.join(", "))
}

// Value: protects=a STEP file holds the bodies that were built, for every kind of profile, offset and body; fails_when=the writer meets a curve it cannot translate and leaves the face, the hole or the whole solid out; why_new=an extruded offset of an ellipse was written as a file without a solid and reported OK; seam=none; no_claim=how another program reads the file.
#[test]
fn every_profile_offset_and_body_comes_back_from_step() {
    let dir = common::scratch("holds");
    let mut wrong = Vec::new();
    let mut compared = 0;
    for (profile, p) in PROFILES {
        for offset in ["", "1.3mm", "-0.9mm"] {
            let p = match offset {
                "" => p.to_string(),
                by => format!("offset_profile({p}, {by})"),
            };
            let all = ["ellipse", "spline"].contains(&profile);
            for (body, form) in BODIES.iter().take(if all { BODIES.len() } else { PLAIN }) {
                let what = format!("{profile}, offset {offset:?}, {body}");
                let mut b = OcctBackend::new();
                let h = match built(&mut b, &form.replace('P', &p)) {
                    Ok(h) => h,
                    Err(e) => {
                        eprintln!("not built: {what}: {}", &e[..e.len().min(400)]);
                        continue;
                    }
                };
                compared += 1;
                if let Some(d) = lost(&mut b, h, &dir) {
                    wrong.push(format!("{what}: {d}"));
                }
            }
        }
    }
    // Ten offsets of an ellipse or a spline do not build, or not into every body.
    assert!(compared >= 119, "only {compared} bodies were compared");
    assert!(
        wrong.is_empty(),
        "{} of {compared}:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// A round wall that touches a flat one from within. The kernel draws the line of contact into the
/// flat face: an outline that bounds nothing, and the STEP writer leaves it out.
const TOUCHING: [&str; 5] = [
    "return fuse(box(30mm, 10mm, 5mm), move(cylinder(10mm, 10mm, datum_z()), 15mm, 5mm, 2mm));",
    "return cut(box(20mm, 20mm, 10mm), move(cylinder(10mm, 6mm, datum_z()), 5mm, 10mm, 2mm));",
    "return cut(box(40mm, 40mm, 10mm), move(rotate(cylinder(10mm, 20mm, datum_z()), 1, 0, 0, 90deg), 20mm, 30mm, 5mm));",
    "return fuse(box(20mm, 20mm, 10mm), move(rotate(cylinder(6mm, 10mm, datum_z()), 1, 0, 0, 90deg), 10mm, 15mm, 13mm));",
    "return union(box(5mm, 5mm, 5mm), move(fuse(box(30mm, 10mm, 5mm), move(cylinder(10mm, 10mm, datum_z()), 15mm, 5mm, 2mm)), 0mm, 20mm, 0mm));",
];

// Value: protects=a line of contact inside a face does not keep a part from being written; fails_when=the count of what a file has to hold takes an outline that bounds nothing for a missing one; why_new=a boss as wide as its plate was refused with E0518; seam=none; no_claim=the lines themselves, which are not in the file.
#[test]
fn a_line_that_bounds_nothing_is_not_missed() {
    let dir = common::scratch("touching");
    let mut left_out = 0;
    for body in TOUCHING {
        let mut b = OcctBackend::new();
        let h = built(&mut b, body).expect(body);
        let drawn = b.survey(h).expect("survey").edges;
        assert_eq!(lost(&mut b, h, &dir), None, "{body}");
        let (back, _) = b.import_step(&dir.join("part.step")).expect("read it back");
        let written = b.survey(back).expect("survey").edges;
        left_out += usize::from(written < drawn);
    }
    assert!(left_out >= 2, "no line was left out: the kernel draws none");
    // Boxes and cylinders on whole millimetres, whose walls often touch.
    let mut r = common::Numbers(13);
    let mut compared = 0;
    for _ in 0..60 {
        let mut whole = |low: i32, high: i32| {
            low + ((r.next() + 1.0) / 2.0 * f64::from(high - low + 1)).min(f64::from(high - low))
                as i32
        };
        let mut piece = || {
            let (x, y, z) = (2 * whole(2, 8), 2 * whole(2, 8), whole(2, 12));
            let shape = match whole(0, 2) {
                0 => format!("box({x}mm, {y}mm, {z}mm)"),
                1 => format!("cylinder({x}mm, {z}mm, datum_z())"),
                _ => format!("rotate(cylinder({x}mm, {z}mm, datum_z()), 1, 0, 0, 90deg)"),
            };
            let at = [whole(-6, 6), whole(-6, 6), whole(-6, 6)];
            format!("move({shape}, {}mm, {}mm, {}mm)", at[0], at[1], at[2])
        };
        let mut body = piece();
        for _ in 0..2 {
            let next = piece();
            let how = if body.len() % 2 == 0 { "fuse" } else { "cut" };
            body = format!("{how}({body}, {next})");
        }
        let mut b = OcctBackend::new();
        let Ok(h) = built(&mut b, &format!("return {body};")) else {
            continue; // (a cut that misses)
        };
        compared += 1;
        assert_eq!(lost(&mut b, h, &dir), None, "{body}");
    }
    assert!(compared >= 30, "only {compared} bodies were compared");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The sheet `offset_spline_wall.step`, extruded from the offset of a spline, and the same one as the
/// offset (by nothing) of that surface.
fn walls(dir: &Path) -> [std::path::PathBuf; 2] {
    let extruded = include_str!("fixtures/offset_spline_wall.step");
    let face = "ADVANCED_FACE('',(#18),#32,.T.);";
    assert!(extruded.contains(face), "the fixture is another one");
    let offset = extruded
        .replace(face, "ADVANCED_FACE('',(#18),#900,.T.);")
        .replace(
            "\n#32 = ",
            "\n#900 = OFFSET_SURFACE('',#32,0.,.F.);\n#32 = ",
        );
    [("extruded", extruded), ("offset", &offset)].map(|(name, text)| {
        let file = dir.join(format!("{name}.step"));
        std::fs::write(&file, text).expect("write the wall");
        file
    })
}

// Value: protects=imported offset geometry is written too: on splines where the writer has no word for it, and as it is where it has one; fails_when=a surface that is no simple extrusion of the curve is left out, or an exact offset surface is approximated; why_new=datum builds no such surfaces itself; seam=none; no_claim=lines on curved faces that are offsets themselves.
#[test]
fn imported_offset_geometry_comes_back() {
    let dir = common::scratch("imported");
    for file in walls(&dir) {
        let mut b = OcctBackend::new();
        let (h, _) = b.import_step(&file).expect("import");
        assert_eq!(lost(&mut b, h, &dir), None, "{file:?}");
    }
    let mut dome = Vec::new();
    let packed = include_bytes!("fixtures/offset_dome.step.gz");
    std::io::Read::read_to_end(&mut flate2::read::GzDecoder::new(&packed[..]), &mut dome)
        .expect("unpack");
    let file = dir.join("dome.step");
    std::fs::write(&file, dome).expect("write the dome");
    let mut b = OcctBackend::new();
    let (h, _) = b.import_step(&file).expect("import");
    assert_eq!(lost(&mut b, h, &dir), None, "the dome");
    let text = std::fs::read_to_string(dir.join("part.step")).expect("read");
    assert!(
        text.contains("OFFSET_SURFACE("),
        "the dome is exact as it is"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=copies stay one product in the file though each is put on splines, writing twice gives the same bytes, and the body itself keeps its exact curves; fails_when=each copy is approximated on its own, the result depends on a run, or the writer changes the shape it is given; why_new=the splines are made while writing; seam=none; no_claim=the names of the products.
#[test]
fn copies_on_splines_are_written_once_and_the_body_stays_exact() {
    let dir = common::scratch("copies");
    let wall = "extrude(offset_profile(ellipse_profile(20mm, 12mm), 1.3mm), 7mm, datum_z())";
    let body = format!(
        "let w = {wall}; return union(w, move(w, 40mm, 0mm, 0mm), move(rotate(w, 0, 0, 1, 35deg), 0mm, 50mm, 0mm));"
    );
    let mut b = OcctBackend::new();
    let h = built(&mut b, &body).expect("build");
    let before = b.survey(h).expect("survey");
    assert_eq!(before.face_kinds[8], 12, "extruded surfaces: {before:?}");
    let leaf = |name: &str| NamedNode {
        name: name.into(),
        children: Vec::new(),
    };
    let tree = NamedNode {
        name: "walls".into(),
        children: vec![leaf("wall 1"), leaf("wall 2"), leaf("wall 3")],
    };
    let mut written = Vec::new();
    for named in [false, true, false, true] {
        let file = dir.join("part.step");
        match named {
            true => b.write_step_named(h, &tree, &file).expect("write"),
            false => b.write_step(h, &file).expect("write"),
        }
        let text = std::fs::read_to_string(&file).expect("read");
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 1);
        let (back, _) = b.import_step(&file).expect("read it back");
        let after = b.survey(back).expect("survey");
        assert_eq!(difference(&before, &after), None, "named: {named}");
        written.push(text);
    }
    assert_eq!(written[0], written[2]);
    assert_eq!(written[1], written[3]);
    assert_eq!(before, b.survey(h).expect("survey"), "the body itself");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=an STL covers every face of a body, also one the mesher gives up on at first; fails_when=such a face is left out of the mesh, which then has a hole; why_new=the file was written with 14 mm² missing and reported OK; seam=none; no_claim=bodies that are broken themselves.
#[test]
fn a_mesh_has_no_hole_where_the_mesher_gave_up_at_first() {
    // A frame, cut by a pipe that is swept along an arc and mirrored.
    let frame = "offset_profile(rounded_rect_profile(32.668mm, 16.184mm, 3.656mm), -1.055mm)";
    let body = format!(
        "let frame = cut(extrude({frame}, 14.971mm, datum_z()), move(extrude(offset_profile({frame}, -1.229mm), 60mm, datum_z()), 0mm, 0mm, -5mm));
        let pipe = sweep(offset_profile(circle_profile(24.675mm), 3.950mm), arc_path(143.350mm, 18.07deg));
        return cut(frame, mirror(pipe, -0.784, -0.709, 0.416));"
    );
    let dir = common::scratch("mesh");
    let mut b = OcctBackend::new();
    let h = built(&mut b, &body).expect("build");
    let solid = b.survey(h).expect("survey");
    for deflection in [0.1, 0.05, 0.01] {
        let file = dir.join("part.stl");
        b.write_stl(h, &file, deflection).expect("write");
        let (mesh, _) = b.import_stl(&file).expect("read it back");
        let mesh = b.survey(mesh).expect("survey");
        assert!(mesh.open.is_empty(), "{deflection}: {:?}", mesh.open);
        let off = (mesh.volume - solid.volume).abs();
        assert!(off < deflection * solid.area, "{deflection}: {off} mm³ off");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
