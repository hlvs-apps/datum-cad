// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Files that say something wrong or absurd. What is right comes from formulas; the bodies are made by the kernel, their files
//! are changed as text. (`oracle/step_check.cpp`, `oracle/step_check_mutate.py` and `examples/step_check.rs` hold many more
//! bodies and files made by chance against OCCT.)

use std::f64::consts::PI;
use std::sync::mpsc::channel;
use std::time::Duration;

use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder2::modifier::nurbs_convert::gtransform;
use occt_check::Analyzer;
use occt_geom::{Curve, Ellipse};
use occt_gp::{Ax1, Ax2, Dir, GTrsf, Pnt, Trsf, Vec3};
use occt_gprop::volume_properties;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_step::for_datum::{import_step, write_step};
use occt_testkit::golden;
use occt_topo::{Location, Shape};

fn boxed(size: [f64; 3], at: [f64; 3]) -> Shape {
    let body = MakeBox::new(size[0], size[1], size[2]).solid().unwrap().into_shape();
    body.moved(&Location::new(&Trsf::translation(&Vec3::new(at[0], at[1], at[2]))))
}

fn cut(a: Shape, b: Shape) -> Shape {
    let mut m = BooleanOperation::with_shapes(a, b, Operation::Cut);
    m.build();
    m.shape().clone()
}

fn text_of(shape: &Shape) -> String {
    String::from_utf8(write_step(shape, "part.stp").unwrap()).unwrap()
}

/// The records of a file, each on one line.
fn records(text: &str) -> Vec<String> {
    text.split_inclusive(';').map(|r| r.split_whitespace().collect::<Vec<_>>().join(" ")).collect()
}

fn read(text: &str) -> Option<Shape> {
    import_step("part.stp", text.as_bytes().to_vec(), &mut |s, _| Ok(s.clone())).ok()
}

/// The edges know their curve in space only, as in the files of many programs.
fn without_pcurves(text: &str) -> String {
    let all = records(text);
    let mut out = all.join("\n");
    for r in &all {
        let Some((number, rest)) = r.split_once(" = ") else { continue };
        if rest.starts_with("SURFACE_CURVE(") || rest.starts_with("SEAM_CURVE(") {
            let basis = rest.split(',').nth(1).unwrap();
            for (from, to) in [(format!(",{number},.T.)"), format!(",{basis},.T.)")), (format!(",{number},.F.)"), format!(",{basis},.F.)"))] {
                out = out.replace(&from, &to);
            }
        }
    }
    out
}

/// A ball of radius 4 of which a plane through its pole cuts off a cap, and the volume of what is left. The plane leans by
/// `lean` against the plane that touches the ball there.
fn ball_cut_at_its_pole(lean: f64) -> (Shape, f64) {
    let ball = MakeOneAxis::sphere(4.).solid().unwrap().as_shape().clone();
    let turn = Trsf::rotation(&Ax1::new(Pnt::new(0., 0., 4.), Dir::new(0., 1., 0.).unwrap()), lean);
    let half = boxed([60., 60., 40.], [-30., -30., 4.]).moved(&Location::new(&turn));
    let h = 4. - 4. * lean.cos();
    (cut(ball, half), 4. / 3. * PI * 64. - PI * h * h * (12. - h) / 3.)
}

fn volume(s: &Shape) -> f64 {
    volume_properties(s, false, false).unwrap().mass()
}

fn is_valid(s: &Shape) -> bool {
    Analyzer::new(s, true).unwrap().is_valid_shape().unwrap()
}

/// Balls cut by a plane through their pole, which leans by 5 to 85 degrees.
#[test]
fn a_ball_cut_at_its_pole_is_valid() {
    let mut wrong = Vec::new();
    for degrees in (5..90).step_by(5) {
        let (body, truth) = ball_cut_at_its_pole(f64::from(degrees).to_radians());
        let text = text_of(&body);
        for (what, file) in [("", text.clone()), (", without curves on the surfaces", without_pcurves(&text))] {
            let back = read(&file).unwrap();
            if (volume(&back) - truth).abs() > 1e-2 || !is_valid(&back) {
                wrong.push(format!("{degrees}{what}: {} for {truth}, valid {}", volume(&back), is_valid(&back)));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The face of the ball says that it is on the other side of its surface. The cap and the rest are both bodies with these borders,
/// if the file has no curves on the surface. (OCCT makes the cap of all of these, the port sees by the seam that it is the rest.)
#[test]
fn a_wrong_flag_at_a_pole_gives_one_of_the_two_sides() {
    let mut wrong = Vec::new();
    for lean in [0.3, 0.6, 0.9, 1.2] {
        let (body, truth) = ball_cut_at_its_pole(lean);
        assert!((volume(&body) - truth).abs() < 1e-3, "{} {truth}", volume(&body));
        let text = without_pcurves(&text_of(&body));
        if let Ok(folder) = std::env::var("STEP_CHECK_OUT") {
            std::fs::write(format!("{folder}/lean{lean}.stp"), &text).unwrap();
        }
        let ball = records(&text).into_iter().find(|r| r.contains("= ADVANCED_FACE")).unwrap();
        let turned = if ball.ends_with(".T.);") { ball.replace(".T.);", ".F.);") } else { ball.replace(".F.);", ".T.);") };
        for (what, file) in [("right", text.clone()), ("wrong", text.replace(&ball, &turned))] {
            if let Ok(folder) = std::env::var("STEP_CHECK_OUT") {
                std::fs::write(format!("{folder}/lean{lean}{what}.stp"), &file).unwrap();
            }
            let back = read(&file).unwrap();
            let cap = 4. / 3. * PI * 64. - truth;
            let is_right = |v: f64| (v - truth).abs() < 1e-2 || (what == "wrong" && (v - cap).abs() < 1e-2);
            if !is_right(volume(&back)) || !is_valid(&back) {
                wrong.push(format!("lean {lean}, flag {what}: {} for {truth}, valid {}", volume(&back), is_valid(&back)));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Whether the surface of a face is a ball.
fn is_on_ball(all: &[String], face: &str) -> bool {
    let surface = face.rsplit(',').nth(1).unwrap();
    all.iter().any(|r| r.starts_with(&format!("{surface} = SPHERICAL_SURFACE(")))
}

/// A ball of radius 4 without an eighth, whose corner is in the middle of the ball and one of whose edges goes to the pole, and
/// that eighth. In the files, which have no curves on the surface, one flag of one face or loop is wrong at a time. Four faces
/// say what the body is, so that the wrong flag cannot mislead. Only if the ball's face of the first body has the wrong flag, its
/// file is to the letter that of the eighth whose faces all look inward, and the eighth is as right.
#[test]
fn one_wrong_flag_of_many_is_found() {
    let eighth = 4. / 3. * PI * 64. / 8.;
    let ball = || MakeOneAxis::sphere(4.).solid().unwrap().as_shape().clone();
    let mut common = BooleanOperation::with_shapes(ball(), boxed([9., 9., 9.], [0.; 3]), Operation::Common);
    common.build();
    let mut wrong = Vec::new();
    for (body, truth) in [(common.shape().clone(), eighth), (cut(ball(), boxed([9., 9., 9.], [0.; 3])), 7. * eighth)] {
        assert!((volume(&body) - truth).abs() < 1e-3, "{} {truth}", volume(&body));
        let text = without_pcurves(&text_of(&body));
        let all = records(&text);
        let flags: Vec<String> = all.iter().filter(|r| r.contains("= ADVANCED_FACE") || r.contains("= FACE_BOUND")).cloned().collect();
        assert_eq!(flags.len(), 8);
        for flag in flags {
            let turned = if flag.ends_with(".T.);") { flag.replace(".T.);", ".F.);") } else { flag.replace(".F.);", ".T.);") };
            let back = read(&text.replace(&flag, &turned)).unwrap();
            let is_eighth_inside_out = truth > eighth && turned.contains("= ADVANCED_FACE") && is_on_ball(&all, &turned);
            let is_right = |v: f64| (v - truth).abs() < 1e-2 || (is_eighth_inside_out && (v - eighth).abs() < 1e-2);
            if !is_right(volume(&back)) || !is_valid(&back) {
                wrong.push(format!("{turned}: {} for {truth}, valid {}", volume(&back), is_valid(&back)));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Two balls, of which one goes through a pole of the other. The curves on the surfaces are in the files; some of them lie whole
/// turns away from their neighbours.
#[test]
fn a_ball_through_the_pole_of_another_one() {
    let ball = |r: f64, at: [f64; 3]| {
        let made = MakeOneAxis::sphere(r).solid().unwrap().into_shape();
        made.moved(&Location::new(&Trsf::translation(&Vec3::new(at[0], at[1], at[2]))))
    };
    let whole = |r: f64| 4. / 3. * PI * r.powi(3);
    let (big, small) = (9_f64, 7_f64);
    let (mut wrong, mut nb) = (Vec::new(), 0);
    for i in 0..16 {
        // From the pole of the big one to the middle of the small one.
        let (round, up) = (f64::from(i) * PI / 4., 0.3 * f64::from(i % 5));
        let at = [small * round.cos() * up.cos(), small * round.sin() * up.cos(), -big - small * up.sin()];
        let d = at.iter().map(|x| x * x).sum::<f64>().sqrt();
        let both = PI * (big + small - d).powi(2) * (d * d + 2. * d * (big + small) - 3. * (big - small).powi(2)) / (12. * d);
        for (operation, truth) in [
            (Operation::Fuse, whole(big) + whole(small) - both),
            (Operation::Cut, whole(big) - both),
            (Operation::Common, both),
        ] {
            let mut m = BooleanOperation::with_shapes(ball(big, [0.; 3]), ball(small, at), operation);
            m.build();
            let body = m.shape().clone();
            if (volume(&body) - truth).abs() > 1e-2 {
                // What the boolean operation has wrong says nothing about reading.
                continue;
            }
            nb += 1;
            let text = text_of(&body);
            for (what, file) in [("", text.clone()), (", without curves on the surfaces", without_pcurves(&text))] {
                let back = read(&file).unwrap();
                if (volume(&back) - truth).abs() > 1e-1 {
                    wrong.push(format!("{operation:?} {i}{what}: {} for {truth}", volume(&back)));
                }
            }
        }
    }
    assert!(nb >= 40, "{nb}");
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The top of a ball, a cone and half of a turned ellipse, in files that know no seam: the border of the round face is one
/// circle, and the pole is somewhere inside.
#[test]
fn a_circle_round_a_pole_is_a_border() {
    let bodies = [
        ("cone", MakeOneAxis::cone(3., 0., 2.).unwrap().solid().unwrap().into_shape(), PI * 9. * 2. / 3.),
        ("cone on its tip", MakeOneAxis::cone(0., 3., 2.).unwrap().solid().unwrap().into_shape(), PI * 9. * 2. / 3.),
        ("half a ball", cut(MakeOneAxis::sphere(4.).solid().unwrap().into_shape(), boxed([9., 9., 9.], [-4.5, -4.5, -9.])), PI * 64. * 2. / 3.),
        ("half an egg", half_egg(), PI * 9. * 5. * 2. / 3.),
    ];
    let mut wrong = Vec::new();
    for (what, body, truth) in bodies {
        assert!((volume(&body) - truth).abs() < 1e-3, "{what}: {} {truth}", volume(&body));
        let (text, nb_seams) = without_seams(&without_pcurves(&text_of(&body)));
        assert_eq!(nb_seams, 1, "{what}");
        let back = read(&text).unwrap();
        if (volume(&back) - truth).abs() > 1e-2 || !is_valid(&back) {
            wrong.push(format!("{what}: {} for {truth}, valid {}", volume(&back), is_valid(&back)));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The records of a file whose loops leave out the edges that they go to and back, as programs write it that know no seams.
/// None of the loops falls into several, and as many as were changed are counted.
fn without_seams(text: &str) -> (String, usize) {
    let all = records(text);
    let edge_of = |oriented: &str| {
        let r = all.iter().find(|r| r.starts_with(&format!("{oriented} = "))).unwrap();
        r.split(',').nth(3).unwrap().to_owned()
    };
    let (mut text, mut nb_seams) = (text.to_owned(), 0);
    for l in all.iter().filter(|r| r.contains("= EDGE_LOOP(")) {
        let list = l.split_once(",(").unwrap().1.trim_end_matches("));");
        let edges: Vec<&str> = list.split(',').collect();
        let once: Vec<&str> = edges.iter().copied().filter(|e| edges.iter().filter(|f| edge_of(f) == edge_of(e)).count() == 1).collect();
        nb_seams += usize::from(once.len() < edges.len());
        text = text.replace(&format!(",({list}));"), &format!(",({}));", once.join(",")));
    }
    (text, nb_seams)
}

/// An egg that is a spline, of which a plane through its pole cuts off a cap, in a file that knows no seams: the border goes once
/// round the egg and through its pole. (It is a spline that keeps to the plane only roughly.) OCCT makes a sliver of the egg.
#[test]
fn an_egg_cut_at_its_pole_needs_no_seam() {
    let mut wide = GTrsf::new();
    wide.set_value(1, 1, 1.5).unwrap();
    let mut wrong = Vec::new();
    for lean in [0.2, 0.5, 0.9, 1.3] {
        let (ball, volume_of_ball) = ball_cut_at_its_pole(lean);
        let (body, truth) = (gtransform(&ball, &wide).unwrap(), 1.5 * volume_of_ball);
        let (text, nb_seams) = without_seams(&without_pcurves(&text_of(&body)));
        assert_eq!(nb_seams, 1);
        let back = read(&text).unwrap();
        if (volume(&back) - truth).abs() > 1e-2 * truth || !is_valid(&back) {
            wrong.push(format!("lean {lean}: {} for {truth}, valid {}", volume(&back), is_valid(&back)));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// An ellipse, 10 high and 6 wide, turned about its long axis, from its middle to the pole.
fn half_egg() -> Shape {
    let (side, up) = (Dir::new(0., -1., 0.).unwrap(), Dir::new(0., 0., 1.).unwrap());
    let ellipse = Ellipse::new(Ax2::new(Pnt::new(0., 0., 0.), side, up).unwrap(), 5., 3.).unwrap();
    let made = MakeOneAxis::revolution(None, Curve::Ellipse(ellipse).into(), Some((-PI / 2., 0.)), None);
    made.unwrap().solid().unwrap().into_shape()
}

/// Whether reading comes to an end within 20 seconds, with whatever result, and without a panic.
fn ends(text: String) -> Result<(), &'static str> {
    let (done, wait) = channel();
    std::thread::spawn(move || {
        read(&text);
        let _ = done.send(());
    });
    wait.recv_timeout(Duration::from_secs(20)).map_err(|e| match e {
        std::sync::mpsc::RecvTimeoutError::Timeout => "no end within 20 seconds",
        std::sync::mpsc::RecvTimeoutError::Disconnected => "a panic",
    })
}

/// Blocks whose corner a large cone cuts out.
fn blocks_beside_a_cone() -> impl Iterator<Item = Shape> {
    (0..36).map(|i| {
        let at = [f64::from(i % 6) - 5., f64::from(i / 6) - 5., 1.];
        cut(boxed([7., 5., 5.], at), MakeOneAxis::cone(5., 6., 11.).unwrap().solid().unwrap().as_shape().clone())
    })
}

/// One millimetre of the file is nothing: every length becomes 0.
#[test]
fn a_unit_without_length_is_no_panic() {
    let mut wrong = Vec::new();
    for (i, body) in blocks_beside_a_cone().enumerate() {
        let all = records(&text_of(&body));
        let Some(unit) = all.iter().find(|r| r.contains("LENGTH_UNIT()")) else { continue };
        let number = unit.split_once(" = ").unwrap().0;
        let zero = format!(
            "{number} = ( CONVERSION_BASED_UNIT('INCH',#90002) LENGTH_UNIT() NAMED_UNIT(#90003) );\n\
             #90001 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
             #90002 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#90001);\n\
             #90003 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
        );
        if let Err(e) = ends(all.join("\n").replace(unit, &zero)) {
            wrong.push((i, e));
        }
    }
    assert!(wrong.is_empty(), "{wrong:?}");
}

/// The length of a vector that is too large for a double, or for its square. OCCT reads infinity and walks along the line for
/// ever. Only the direction counts, so the body is as it was.
#[test]
fn an_endless_number_comes_to_an_end() {
    let text = text_of(MakeOneAxis::cone(3., 0., 2.).unwrap().solid().unwrap().as_shape());
    let vectors: Vec<String> = records(&text).into_iter().filter(|r| r.contains("= VECTOR(")).collect();
    assert!(!vectors.is_empty());
    let mut wrong = Vec::new();
    for vector in vectors {
        for length in ["1.E400", "1.E300"] {
            let far = format!("{},{length});", vector.rsplit_once(',').unwrap().0);
            let file = records(&text).join("\n").replace(&vector, &far);
            if let Err(e) = ends(file.clone()) {
                wrong.push((far, e));
            } else if read(&file).is_none_or(|s| (volume(&s) - 6. * PI).abs() > 1e-6) {
                wrong.push((far, "another body"));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Representations that hold the next one twice by mapped items, 40 deep, are 2^40 bodies in a file of a few lines.
#[test]
fn mapped_items_that_explode_are_refused() {
    let text = text_of(&boxed([1., 2., 3.], [0.; 3]));
    let all = records(&text);
    let number = |what: &str| all.iter().find(|r| r.contains(what)).unwrap().split_once(" = ").unwrap().0.to_owned();
    let representation = all.iter().find(|r| r.contains("= ADVANCED_BREP_SHAPE_REPRESENTATION(")).unwrap();
    let context = representation.trim_end_matches(");").rsplit_once(',').unwrap().1;
    let (own, axes) = (number("= ADVANCED_BREP_SHAPE_REPRESENTATION("), number("= AXIS2_PLACEMENT_3D("));
    let mut chain = String::new();
    let mut last = own.clone();
    for i in 0..40 {
        let n = 90000 + 10 * i;
        chain += &format!(
            "#{} = REPRESENTATION_MAP({axes},{last});\n#{} = MAPPED_ITEM('',#{},{axes});\n#{} = MAPPED_ITEM('',#{},{axes});\n\
             #{n} = SHAPE_REPRESENTATION('',({axes},#{},#{}),{context});\n",
            n + 1, n + 2, n + 1, n + 3, n + 1, n + 2, n + 3
        );
        last = format!("#{n}");
    }
    let defined = all.iter().find(|r| r.contains("SHAPE_DEFINITION_REPRESENTATION(")).unwrap();
    let text = all.join("\n").replace(defined, &format!("{chain}{}", defined.replace(&format!(",{own})"), &format!(",{last})"))));
    assert_eq!(ends(text), Ok(()));
}

/// A patch between two by two points whose file says degree 4 or 8: its knots look like those of a periodic surface
/// (`should_be_periodic`), but do not go round far enough. OCCT reads beyond the end of the knots and makes something else of
/// the file each time.
#[test]
fn a_spline_of_another_degree_is_no_panic() {
    let mut wide = GTrsf::new();
    wide.set_value(1, 1, 1.5).unwrap();
    let text = records(&text_of(&gtransform(&boxed([1., 2., 3.], [0.; 3]), &wide).unwrap())).join("\n");
    assert!(text.contains("B_SPLINE_SURFACE_WITH_KNOTS('',1,1,"));
    let mut wrong = Vec::new();
    for degree in 2..=26 {
        for degrees in [format!("{degree},1"), format!("1,{degree}")] {
            let other = text.replace("B_SPLINE_SURFACE_WITH_KNOTS('',1,1,", &format!("B_SPLINE_SURFACE_WITH_KNOTS('',{degrees},"));
            if let Ok(folder) = std::env::var("STEP_CHECK_OUT") {
                std::fs::write(format!("{folder}/degree{degrees}.stp"), &other).unwrap();
            }
            if let Err(e) = ends(other) {
                wrong.push((degrees, e));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:?}");
}

/// Files in which a number or two are absurd (`oracle/step_check_mutate.py --far`). OCCT reads the first two and crashes on the
/// others.
#[test]
fn absurd_numbers_are_no_panic() {
    let mut wrong = Vec::new();
    for case in golden("step_check").iter().filter(|c| c["text"].is_string()) {
        if let Err(e) = ends(case["text"].as_str().unwrap().into()) {
            wrong.push(format!("{}: {e}, OCCT: {}", case["what"], case["occt"]));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Half of an ellipse, 8 long and 5 wide, turned about its long axis, with a bore of radius 1 beside the axis whose wall goes
/// through both poles. The bodies differ only in which way the ellipse was drawn and where its parameters begin: the file names
/// the whole ellipse, and only the curves on the surface tell which half of it was turned.
#[test]
fn a_turned_ellipse_with_a_bore_stays_what_it_is() {
    let n = 2000;
    let mut bore = 0.;
    for i in 0..n {
        // Rings about the axis: the part of each that lies in the circle about (1, 0) is 2 acos(r / 2).
        let r = 2. * (f64::from(i) + 0.5) / f64::from(n);
        bore += 2. * (r / 2.).acos() * r * 16. * (1. - r * r / 25.).sqrt() * 2. / f64::from(n);
    }
    let truth = 4. / 3. * PI * 200. - bore;
    let mut wrong = Vec::new();
    for case in golden("step_check").iter().filter(|c| c["brep"].is_string()) {
        let body = occt_topo::brep_tools::read(case["brep"].as_str().unwrap()).unwrap().shape;
        assert!((volume(&body) - truth).abs() < 1e-2, "{} {truth}", volume(&body));
        let back = read(&text_of(&body)).unwrap();
        if (volume(&back) - truth).abs() > 1e-2 || !is_valid(&back) {
            let occt = case["volume_of_occt"].as_f64().unwrap();
            wrong.push(format!("{}: {:.3} for {truth:.3}, valid {}, OCCT {occt:.3}", case["what"], volume(&back), is_valid(&back)));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// A corner of a turned ellipse whose edges meet at its pole, written without curves on the surface. The file names the whole
/// ellipse, so that the flag of the face means nothing: with one half it is the corner, with the other one the rest, turned inside
/// out against what the plane faces say.
#[test]
fn a_corner_of_a_turned_ellipse_is_valid() {
    for case in golden("step_check").iter().filter(|c| c["file"].is_string()) {
        let body = read(case["file"].as_str().unwrap()).unwrap();
        assert!((volume(&body) - case["volume"].as_f64().unwrap()).abs() < 1e-2, "{}", volume(&body));
        assert!(is_valid(&body), "{}", case["what"]);
    }
}

/// The numbers of the points, directions, surfaces and circles with so many decimals, as many programs write them.
fn rounded(text: &str, decimals: usize) -> String {
    let kinds = ["= CARTESIAN_POINT(", "= DIRECTION(", "_SURFACE(", "= CIRCLE("];
    let round = |r: &String| {
        let (head, list) = r.split_once("('',").filter(|_| kinds.iter().any(|k| r.contains(k)))?;
        let number = |part: &str| {
            let digits = part.trim_matches(|c: char| !(c.is_ascii_digit() || "+-.E".contains(c)));
            match digits.parse::<f64>() {
                Ok(x) if digits.contains('.') => part.replace(digits, &format!("{x:.decimals$}")),
                _ => part.to_owned(),
            }
        };
        Some(format!("{head}('',{}", list.split(',').map(number).collect::<Vec<_>>().join(",")))
    };
    let all: Vec<String> = records(text).iter().map(|r| round(r).unwrap_or_else(|| r.clone())).collect();
    all.join("\n")
}

fn fuse(a: Shape, b: Shape) -> Shape {
    let mut m = BooleanOperation::with_shapes(a, b, Operation::Fuse);
    m.build();
    m.shape().clone()
}

/// A shape turned about an axis through the origin and moved.
fn placed(s: &Shape, axis: [f64; 3], angle: f64, to: [f64; 3]) -> Shape {
    let turn = Trsf::rotation(&Ax1::new(Pnt::new(0., 0., 0.), Dir::new(axis[0], axis[1], axis[2]).unwrap()), angle);
    let there = Location::new(&Trsf::translation(&Vec3::new(to[0], to[1], to[2]))).multiplied(&Location::new(&turn));
    s.moved(&there)
}

/// Of so many bodies, those that come back from their file with six decimals wrong or not valid.
fn wrong_with_six_decimals(bodies: impl Iterator<Item = (String, Shape, f64)>) -> (usize, Vec<String>) {
    let (mut nb, mut wrong) = (0, Vec::new());
    for (what, body, truth) in bodies {
        if (volume(&body) - truth).abs() > 1e-4 * truth || !is_valid(&body) {
            continue;
        }
        nb += 1;
        let file = rounded(&text_of(&body), 6);
        if let Ok(folder) = std::env::var("STEP_CHECK_OUT") {
            std::fs::write(format!("{folder}/{}.stp", what.replace([' ', '/', ','], "_")), &file).unwrap();
        }
        match read(&file) {
            Some(back) if (volume(&back) - truth).abs() < 1e-3 * truth && is_valid(&back) => {}
            Some(back) => wrong.push(format!("{what}: {:.3} for {truth:.3}, valid {}", volume(&back), is_valid(&back))),
            None => wrong.push(format!("{what}: nothing")),
        }
    }
    (nb, wrong)
}

/// Pins with two round ends, whose balls lie with their axes in the six directions. The files have six decimals. OCCT reads all
/// of them right.
#[test]
fn pins_with_round_ends_and_six_decimals() {
    let turns = [([1., 0., 0.], 0.), ([1., 0., 0.], PI), ([1., 0., 0.], PI / 2.), ([1., 0., 0.], -PI / 2.), ([0., 1., 0.], PI / 2.), ([0., 1., 0.], -PI / 2.)];
    let bodies = (0..72_u32).map(|i| {
        let (r, h) = (4. + f64::from(i / 36), 6.);
        let ball = MakeOneAxis::sphere(r).solid().unwrap().into_shape();
        let ((a, by), (b, on)) = (turns[i as usize % 6], turns[i as usize / 6 % 6]);
        let pin = MakeOneAxis::cylinder(r, h).solid().unwrap().into_shape();
        let body = fuse(fuse(pin, placed(&ball, a, by, [0.; 3])), placed(&ball, b, on, [0., 0., h]));
        (format!("pin {r}, {a:?} {by:.2}, {b:?} {on:.2}"), body, PI * r * r * h + 4. / 3. * PI * r.powi(3))
    });
    let (nb, wrong) = wrong_with_six_decimals(bodies);
    assert!(nb >= 60, "{nb}");
    assert!(wrong.is_empty(), "{} of {nb}: {wrong:#?}", wrong.len());
}

/// Blocks with the hole of a pointed tool, which lie any way. The files have six decimals. OCCT reads all of them right.
#[test]
fn pointed_holes_and_six_decimals() {
    let bodies = (0..300_u32).map(|i| {
        let (r, h) = (1. + f64::from(i % 7) * 0.5, 2. + f64::from(i % 5));
        let tool = MakeOneAxis::cone(r, 0., h).unwrap().solid().unwrap().into_shape();
        let block = cut(boxed([20., 20., 8.], [-10., -10., 0.]), tool);
        let axis = [f64::from(i % 3) - 1., f64::from(i % 4) - 1.5, 1.];
        let body = placed(&block, axis, f64::from(i) * 0.21, [f64::from(i % 11), f64::from(i % 13), 3.]);
        (format!("hole {r} {h} no {i}"), body, 3200. - PI * r * r * h / 3.)
    });
    let (nb, wrong) = wrong_with_six_decimals(bodies);
    assert!(nb >= 290, "{nb}");
    assert!(wrong.is_empty(), "{} of {nb}: {wrong:#?}", wrong.len());
}

/// Files whose points lie a little beside the edges (`oracle/step_check2.cpp`, `oracle/step_check_mutate.py`). OCCT reads them right.
#[test]
fn points_a_little_beside_a_pole() {
    let wrong = wrong_files(|case| case["is_inside_out"].is_null());
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// As above, but every face of the file looks inward. OCCT turns the solids round.
#[test]
fn rounded_solids_that_are_inside_out() {
    let wrong = wrong_files(|case| case["is_inside_out"] == true);
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Those files of `step_check2` that do not give a valid body of the right volume.
fn wrong_files(is_asked: impl Fn(&serde_json::Value) -> bool) -> Vec<String> {
    let mut wrong = Vec::new();
    for case in golden("step_check2").iter().filter(|c| is_asked(c)) {
        let truth = case["volume"].as_f64().unwrap();
        let back = read(case["text"].as_str().unwrap()).unwrap();
        if (volume(&back) - truth).abs() > 1e-3 * truth || !is_valid(&back) {
            wrong.push(format!("{}: {:.3} for {truth:.3}, valid {}", case["what"], volume(&back), is_valid(&back)));
        }
    }
    wrong
}

/// A plate with a hundred pointed holes, without curves on the surfaces. That two faces, which are no cones, say the wrong side
/// is no reason to heal all of it again for each cone.
#[test]
fn two_wrong_flags_do_not_make_reading_slow() {
    let hole = |i: u32| {
        let at = [2. + 4. * f64::from(i % 10), 2. + 4. * f64::from(i / 10), 5.];
        placed(MakeOneAxis::cone(1., 0., 3.).unwrap().solid().unwrap().as_shape(), [1., 0., 0.], PI, at)
    };
    let plate = (0..100).fold(boxed([40., 40., 5.], [0.; 3]), |plate, i| cut(plate, hole(i)));
    let text = without_pcurves(&text_of(&plate));
    let planes: Vec<String> = records(&text).into_iter().filter(|r| r.contains("= PLANE(")).map(|r| format!(",{},.", r.split_once(" = ").unwrap().0)).collect();
    let turned = |r: &String| if r.ends_with(".T.);") { r.replace(".T.);", ".F.);") } else { r.replace(".F.);", ".T.);") };
    let faces = records(&text).into_iter().filter(|r| r.contains("= ADVANCED_FACE") && planes.iter().any(|p| r.contains(p)));
    let wrong = faces.take(2).fold(text.clone(), |t, face| t.replace(&face, &turned(&face)));
    assert!(wrong != text);
    let seconds = |text: &str| {
        let times = (0..5).map(|_| {
            let start = std::time::Instant::now();
            let back = read(text).unwrap();
            let time = start.elapsed().as_secs_f64();
            assert!((volume(&back) - (8000. - 100. * PI)).abs() < 1e-1, "{}", volume(&back));
            time
        });
        times.fold(f64::INFINITY, f64::min)
    };
    let (right, wrong) = (seconds(&text), seconds(&wrong));
    assert!(wrong < 8. * right, "{wrong:.3} s with two wrong flags, {right:.3} s without");
}

/// Files whose faces all look inward: the solid is turned round.
#[test]
fn solids_that_are_inside_out() {
    let ball = || MakeOneAxis::sphere(6.).solid().unwrap().into_shape();
    let mut wrong = Vec::new();
    let mut nb = 0;
    for i in 0..60_u32 {
        // Planes through the pole, which lean by 0 to 75 degrees to three sides.
        let half = |k: u32| {
            let lean = f64::from((i * 7 + k * 5) % 6) * PI / 12.;
            let block = boxed([60., 60., 40.], [-30., -30., 0.]);
            let leaning = placed(&block, [0., 1., 0.], lean, [0.; 3]);
            placed(&leaning, [0., 0., 1.], f64::from(k * (1 + i % 3)) * PI / 2., [0., 0., 6.])
        };
        let body = (0..=i % 3).fold(ball(), |b, k| cut(b, half(k)));
        let truth = volume(&body);
        if truth < 1. || !is_valid(&body) {
            continue;
        }
        nb += 1;
        let text = without_pcurves(&text_of(&body));
        let turned = |r: &String| if r.ends_with(".T.);") { r.replace(".T.);", ".F.);") } else { r.replace(".F.);", ".T.);") };
        let all = records(&text);
        let inside_out: Vec<String> = all.iter().map(|r| if r.contains("= ADVANCED_FACE") { turned(r) } else { r.clone() }).collect();
        let back = read(&inside_out.join("\n")).unwrap();
        if (volume(&back) - truth).abs() > 1e-3 * truth || !is_valid(&back) {
            wrong.push(format!("{i}: {:.3} for {truth:.3}, valid {}", volume(&back), is_valid(&back)));
        }
    }
    assert!(nb >= 30, "{nb}");
    assert!(wrong.is_empty(), "{} of {nb}: {wrong:#?}", wrong.len());
}
