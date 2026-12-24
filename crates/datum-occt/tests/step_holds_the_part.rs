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

// Value: protects=a face without triangles is a hole in the mesh however small it is, unless its edges fall together; fails_when=faces are left out by their area, one by one: the floor of a small hole, or a wall of a thousand small ones, is missing and the file reported OK; why_new=what is smaller than 0.0001 mm² was; seam=missing_without_small_faces takes the triangles away, as no part is known that the mesher does it to; no_claim=which faces the mesher gives up on.
#[test]
fn a_small_face_without_triangles_is_a_hole_unless_it_is_a_sliver() {
    let chamfered = |by: f64, height: f64| {
        format!(
            "return extrude(polygon_profile([(0mm, 0mm), (10mm, 0mm), (10mm, 10mm), ({by}mm, 10mm), (0mm, 10mm - {by}mm)]), {height}mm, datum_z());"
        )
    };
    let holed =
        |tool: &str| format!("return cut(box(10mm, 10mm, 10mm), move({tool}, 5mm, 5mm, 8mm));");
    for (body, area, missing) in [
        // The floor of a hole.
        (holed("box(0.009mm, 0.009mm, 5mm)"), 1e-4, 1),
        (holed("cylinder(0.01mm, 5mm, datum_z())"), 1e-4, 1),
        // A small ball beside a block, all of it.
        (
            "return union(box(1mm, 1mm, 1mm), move(sphere(0.005mm), 5mm, 0mm, 0mm));".into(),
            1e-4,
            1,
        ),
        // The wall round a pin, in a thousand faces 0.00006 mm wide: each of them could be left out.
        (
            "return extrude(regular_profile(1000, 0.02mm), 0.1mm, datum_z());".into(),
            1e-4,
            1000,
        ),
        // A chamfer 0.0007 mm wide, and two that nobody could find.
        (chamfered(5e-4, 0.1), 1e-4, 1),
        (chamfered(1e-5, 5.0), 1e-4, 0),
        (chamfered(5e-5, 100.0), 1e-2, 0),
    ] {
        let mut b = OcctBackend::new();
        let h = built(&mut b, &body).expect("build");
        let whole = b.missing_without_small_faces(h, 0.0).expect("mesh");
        assert_eq!(whole, 0, "{body}");
        let without = b.missing_without_small_faces(h, area).expect("mesh");
        assert_eq!(without, missing, "{body}");
    }
}

/// The points and the spans of the wall below.
const POINTS: usize = 300;
const SPAN: f64 = 60.0 / (POINTS - 5) as f64;

/// A STEP sheet, 60 mm long and 10 mm high: the offset by 2 mm of a straight line that rises by
/// `height` and falls again within six of its 295 spans, about its point number `at`. Between any two
/// spans it is four times smooth. It is there from one of `ends` to the other.
fn bumped_wall(at: usize, height: f64, ends: [f64; 2]) -> String {
    use std::fmt::Write;
    let sheet = include_str!("fixtures/offset_spline_wall.step");
    let (head, rest) = sheet.split_once("#17 = ").expect("its face");
    let (_, units) = rest.split_once("#141 = ").expect("its units");
    let (units, _) = units.split_once("#33 = ").expect("its curves");
    let mut knots = vec![0.0; 6];
    knots.extend((1..POINTS - 5).map(|k| SPAN * k as f64));
    knots.extend([60.0; 6]);
    let list = |of: &mut dyn Iterator<Item = String>| of.collect::<Vec<_>>().join(",");
    let times = list(&mut (0..=POINTS - 5).map(|k| {
        let end = k == 0 || k == POINTS - 5;
        if end { "6" } else { "1" }.into()
    }));
    let values = list(&mut knots[5..=POINTS].iter().map(|k| format!("{k:.12}")));
    let mut out = format!(
        "{head}#17 = ADVANCED_FACE('',(#18),#32,.T.);\n#18 = FACE_BOUND('',#19,.T.);\n\
         #19 = EDGE_LOOP('',(#20,#21,#22,#23));\n#20 = ORIENTED_EDGE('',*,*,#24,.T.);\n\
         #21 = ORIENTED_EDGE('',*,*,#25,.T.);\n#22 = ORIENTED_EDGE('',*,*,#26,.F.);\n\
         #23 = ORIENTED_EDGE('',*,*,#27,.F.);\n#24 = EDGE_CURVE('',#40,#41,#33,.T.);\n\
         #25 = EDGE_CURVE('',#41,#43,#50,.T.);\n#26 = EDGE_CURVE('',#42,#43,#34,.T.);\n\
         #27 = EDGE_CURVE('',#40,#42,#51,.T.);\n\
         #32 = SURFACE_OF_LINEAR_EXTRUSION('',#33,#57);\n#57 = VECTOR('',#13,1.);\n\
         #50 = LINE('',#45,#57);\n#51 = LINE('',#44,#57);\n"
    );
    for (n, z) in [(0, 0.0), (1, 10.0)] {
        let first = 1000 * (n + 1);
        let points = list(&mut (0..POINTS).map(|k| format!("#{}", first + k)));
        writeln!(
            out,
            "#{} = OFFSET_CURVE_3D('',#{},2.,.F.,#13);\n\
             #{} = B_SPLINE_CURVE_WITH_KNOTS('',5,({points}),.UNSPECIFIED.,.F.,.F.,({times}),({values}),.UNSPECIFIED.);",
            33 + n, 35 + n, 35 + n
        )
        .expect("write");
        for k in 0..POINTS {
            let x = knots[k + 1..k + 6].iter().sum::<f64>() / 5.0;
            let y = if k == at { height } else { 0.0 };
            let id = first + k;
            writeln!(out, "#{id} = CARTESIAN_POINT('',({x:.12},{y:.12},{z:.1}));").expect("write");
        }
        for (m, x) in ends.into_iter().enumerate() {
            let v = 40 + 2 * n + m;
            writeln!(out, "#{v} = VERTEX_POINT('',#{});", v + 4).expect("write");
            writeln!(out, "#{} = CARTESIAN_POINT('',({x:.15},2.,{z:.1}));", v + 4).expect("write");
        }
    }
    format!("{out}#141 = {units}ENDSEC;\nEND-ISO-10303-21;\n")
}

/// How long that wall is.
fn length_of_the_bumped_wall(height: f64) -> f64 {
    // The bump is `height` times the uniform B-spline of degree 5, over spans of one.
    let bump = |t: f64, power: i32| -> f64 {
        let terms = [1.0, -6.0, 15.0, -20.0, 15.0, -6.0];
        let terms = terms.iter().enumerate();
        height
            * terms
                .map(|(j, c)| c * (t - j as f64).max(0.0).powi(power))
                .sum::<f64>()
    };
    let at = |t: f64| {
        let (y, slope) = (bump(t, 5) / 120.0, bump(t, 4) / 24.0 / SPAN);
        let along = (1.0 + slope * slope).sqrt();
        (t * SPAN - 2.0 * slope / along, y + 2.0 / along)
    };
    const STEPS: usize = 60000;
    let places: Vec<_> = (0..=STEPS)
        .map(|k| at(6.0 * k as f64 / STEPS as f64))
        .collect();
    let bump: f64 = (places.windows(2))
        .map(|p| (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1))
        .sum();
    60.0 - 6.0 * SPAN + bump
}

// Value: protects=the spline that stands in for an offset curve follows it everywhere, also where a bump is a hundred times shorter than the curve; fails_when=the two are compared at places that the kernel picked, or only where the curve is not smooth; why_new=the wall was written flat and reported OK; seam=none; no_claim=what the design itself measures of such a wall.
#[test]
fn a_narrow_bump_in_an_offset_is_written() {
    let dir = common::scratch("bump");
    let length = length_of_the_bumped_wall(0.02);
    assert!(length > 60.0003, "{length} mm: there is no bump");
    let mut b = OcctBackend::new();
    for at in [20, 50, 80, 170, 230] {
        let (from, to) = (dir.join("wall.step"), dir.join("part.step"));
        std::fs::write(&from, bumped_wall(at, 0.02, [0.0, 60.0])).expect("write the wall");
        let (h, _) = b.import_step(&from).expect("import");
        b.write_step(h, &to).expect("write");
        let (back, _) = b.import_step(&to).expect("read it back");
        let area = b.surface_area(back).expect("area");
        assert!(
            (area - 10.0 * length).abs() < 2e-4,
            "bump at {at}: {area} mm², not {}",
            10.0 * length
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=an offset curve that ends next to a knot is written, however near; fails_when=the stretch between the two is made a spline of its own, which the kernel cannot; why_new=such a wall was refused with E0518; seam=none; no_claim=a curve that is as short as such a stretch.
#[test]
fn an_offset_that_ends_beside_a_knot_is_written() {
    let dir = common::scratch("beside");
    let (from, to) = (dir.join("wall.step"), dir.join("part.step"));
    let is = 10.0 * (287.0 * SPAN + length_of_the_bumped_wall(0.02) - 60.0);
    let mut b = OcctBackend::new();
    // (Without the bump, or with it elsewhere, the kernel needs no joint.)
    for at in [80, 230] {
        for off in [1e-7, 1e-9, 1e-10, 1e-12] {
            for (before, after) in [(off, 0.0), (0.0, off)] {
                let ends = [3.0 * SPAN - before, 290.0 * SPAN + after];
                std::fs::write(&from, bumped_wall(at, 0.02, ends)).expect("write the wall");
                let (h, _) = b.import_step(&from).expect("import");
                let what = format!("{at}: {before} before a knot, {after} after one");
                let written = b.write_step(h, &to);
                written.unwrap_or_else(|e| panic!("{what}: {e:?}"));
                let (back, _) = b.import_step(&to).expect("read it back");
                let area = b.surface_area(back).expect("area");
                assert!((area - is).abs() < 2e-4, "{what}: {area} mm², not {is}");
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}
