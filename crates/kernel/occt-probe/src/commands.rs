// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What a case can ask for.

use crate::measure::{measure, measure_mesh, say_box, TEST_POINTS};
use crate::shape_text::parse;
use crate::shapes::{boolean, distinct, strip_of_issue_162};
use crate::truth::{overlap, Body};
use crate::{drawing, say, Outcome};
use occt_bop::Operation;
use occt_brepextrema::nearest::{self, nearest, within};
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::inter::Inter;
use occt_gp::{Dir, Lin, Pln, Pnt, Trsf};
use occt_topo::{Shape, ShapeEnum, State};
use std::fmt::Write;
use std::time::Instant;

pub fn run(arguments: &[String]) -> Outcome<()> {
    let start = Instant::now();
    let text = |i: usize| arguments.get(i).map(String::as_str).ok_or(format!("argument {i} is missing"));
    let number = |i: usize| Outcome::Ok(text(i)?.parse::<f64>()?);
    let numbers = |from: usize| arguments[from..].iter().map(|a| Ok(a.parse()?)).collect::<Outcome<Vec<f64>>>();
    let shape = |i: usize| crate::ds::operand(text(i)?);
    let known = |i: usize| Body::new(&parse(text(i)?)?);
    match text(0)? {
        what @ ("body" | "step" | "mesh") => {
            let s = shape(1)?;
            say!("built {:.2}", start.elapsed().as_secs_f64());
            let formula = known(1).ok();
            let points = formula.as_ref().map(|b| b.test_points(TEST_POINTS));
            measure(&s, "", points.as_deref());
            if what == "body" && arguments.len() > 2 {
                say_box(&s);
            }
            if what == "step" {
                std::fs::write(text(2)?, occt_step::for_datum::write_step(&s, "part.step")?)?;
                say!("written 1");
                measure(&read_step(text(2)?)?, "back_", points.as_deref());
            }
            if what == "mesh" {
                measure_mesh(&s, number(2)?, formula.as_ref())?;
            }
        }
        "whole" => {
            let s = shape(1)?;
            let formula = known(1).ok();
            measure(&s, "", formula.as_ref().map(|b| b.test_points(TEST_POINTS)).as_deref());
            if let Some(v) = formula.map(|b| b.volume(400)) {
                say!("right_volume {} {:.1e}", v.value, v.error);
            }
            crate::whole::check(&s, number(2)?, number(3).unwrap_or(200.0) as usize)?;
        }
        "pair" => {
            let (a, b) = (shape(2)?, shape(3)?);
            say!("built {:.2}", start.elapsed().as_secs_f64());
            say!("faces_a {}", distinct(&a, ShapeEnum::Face).extent());
            let operation = match text(1)? {
                "common" => Operation::Common,
                "fuse" => Operation::Fuse,
                "cut" => Operation::Cut,
                other => return Err(format!("no such operation: {other}").into()),
            };
            let formula = parse(&format!("({} {} {})", text(1)?, text(2)?, text(3)?)).and_then(|n| Body::new(&n));
            let points = formula.map(|b| b.test_points(number(4).map_or(TEST_POINTS, |n| n as usize)));
            measure(&boolean(operation, vec![a, b])?, "", points.ok().as_deref());
        }
        "ds" => crate::ds::run(arguments)?,
        "agree" => crate::agree::run(text(1)?, text(2)?, number(3)? as usize, number(4)? as u64, arguments.len() > 5)?,
        "crosses" => {
            // Whether faces of one body cross each other.
            let mut check = occt_bop::ArgumentAnalyzer::new();
            check.set_shape1(shape(1)?);
            check.self_inter_mode = true;
            check.perform();
            say!("crosses {} {}", check.has_faulty(), check.failure().map(|e| e.to_string()).unwrap_or_default());
        }
        "crossing" => {
            // Where a common of the two says that they share nothing, as datum asks: what that took for one is left out.
            let (a, b) = (shape(1)?, shape(2)?);
            let (x, y) = (nearest::Body::new(&a)?, nearest::Body::new(&b)?);
            let mut made = occt_bop::BooleanOperation::with_shapes(a, b, Operation::Common);
            made.build();
            let number = |body: &nearest::Body, s: &Shape| (0..).map_while(|k| body.part(k)).position(|part| part.is_same(s));
            let known: Vec<_> = made.in_one_place().iter().flat_map(|(p, q)| [(number(&x, p), number(&y, q)), (number(&x, q), number(&y, p))]).collect();
            say!("as_one {}", known.iter().filter(|(p, q)| p.is_some() && q.is_some()).count());
            let start = Instant::now();
            match nearest::crossing(&x, &y, &Trsf::default(), &|p, q| known.contains(&(Some(p), Some(q))))? {
                nearest::Crossing::At(place) => say!("crossing {:.6} {:.6} {:.6}", place.points[0].x(), place.points[0].y(), place.points[0].z()),
                nearest::Crossing::Nowhere => say!("crossing nowhere"),
                nearest::Crossing::Unknown => say!("crossing unknown"),
            }
            say!("crossing_ms {:.2}", start.elapsed().as_secs_f64() * 1e3);
        }
        "itself" => {
            // Whether a face goes through itself.
            let s = shape(1)?;
            for (k, face) in occt_topo::Explorer::find(&s, ShapeEnum::Face).enumerate() {
                let start = Instant::now();
                let found = nearest::crossing_itself(&[occt_topo::Face::from_shape_unchecked(face)])?;
                let ms = start.elapsed().as_secs_f64() * 1e3;
                match found {
                    nearest::Crossing::At(p) => say!("itself {k} at {:.4} {:.4} {:.4} {:?} {ms:.2}", p.points[0].x(), p.points[0].y(), p.points[0].z(), p.parameters),
                    nearest::Crossing::Nowhere => say!("itself {k} nowhere {ms:.2}"),
                    nearest::Crossing::Unknown => say!("itself {k} unknown {ms:.2}"),
                }
            }
        }
        "gap" => {
            let (a, b) = (shape(1)?, shape(2)?);
            let (x, y) = (nearest::Body::new(&a)?, nearest::Body::new(&b)?);
            let start = Instant::now();
            let place = nearest(&x, &y, &Trsf::default())?.ok_or("there is nothing to measure from")?;
            say!("gap {:.9}", place.distance);
            if arguments.len() > 3 {
                // Against the triangles of both, and whether they are nearer than a little less and a little more.
                let off = number(3)?;
                say!("gap_ms {:.2}", start.elapsed().as_secs_f64() * 1e3);
                say!("gap_triangles {:.9}", crate::apart::between(&a, &b, off)?);
                for part in [0.98, 1.02] {
                    let start = Instant::now();
                    let found = within(&x, &y, &Trsf::default(), part * place.distance);
                    let found = found.map_or("unknown".into(), |p| p.is_some().to_string());
                    say!("within_{part} {found} {:.2}", start.elapsed().as_secs_f64() * 1e3);
                }
            }
        }
        "read" => {
            let s = read_step(text(1)?)?;
            measure(&s, "", None);
            say_box(&s);
        }
        "readmesh" => {
            let s = read_step(text(1)?)?;
            measure(&s, "", None);
            measure_mesh(&s, number(2)?, None)?;
        }
        "stl" => {
            std::fs::write(text(2)?, occt_io::write_stl_binary(&shape(1)?, 0.01, 0.5)?)?;
            say!("written 1");
            say!("value {:.9}", occt_io::read_stl(&std::fs::read(text(2)?)?)?.signed_volume().abs());
        }
        "breptext" => {
            std::fs::write(text(2)?, occt_topo::brep_tools::write(&shape(1)?))?;
            let points = known(1).ok().map(|b| b.test_points(TEST_POINTS));
            measure(&occt_shapediff::read_file(std::path::Path::new(text(2)?))?, "", points.as_deref());
        }
        "section" => {
            let lines = section(shape(1)?, number(2)?)?;
            say!("edges {}", distinct(&lines, ShapeEnum::Edge).extent());
            say!("value {:.9}", occt_gprop::brep_gprop::linear_properties(&lines, false)?.mass());
        }
        "classify" => {
            let mut classifier = SolidClassifier::new(&shape(1)?)?;
            let mut found = String::new();
            for p in numbers(2)?.chunks_exact(3) {
                classifier.perform(&Pnt::new(p[0], p[1], p[2]), 1e-7)?;
                found.push(match classifier.state() {
                    State::In => 'i',
                    State::Out => 'o',
                    State::On => 'n',
                    _ => '?',
                });
            }
            say!("text {found}");
        }
        "ray" => {
            let [x, y, z, dx, dy, dz] = numbers(2)?.try_into().map_err(|_| "a ray has six numbers")?;
            let hits = ray(&shape(1)?, &Lin::from_pnt_dir(Pnt::new(x, y, z), Dir::new(dx, dy, dz)?))?;
            let hits: Vec<String> = hits.iter().map(|t| format!("{t:.5}")).collect();
            say!("text {}", if hits.is_empty() { "none".into() } else { hits.join(",") });
        }
        "hlr" => {
            let (seen, hidden) = drawing::lengths(shape(1)?, Dir::new(number(2)?, number(3)?, number(4)?)?)?;
            say!("text {seen:.4}/{hidden:.4}");
        }
        "tightbox" => say_box(&shape(1)?),
        "dump" => dump(&match text(1)? {
            file if file.ends_with(".step") => read_step(file)?,
            _ => shape(1)?,
        }, text(2)?)?,
        "strip" => {
            say!("truth_area 615.677730"); // Its width times the length of its edge, added up from chords.
            let s = strip_of_issue_162()?;
            say!("area_plain {:.6}", occt_gprop::surface_properties(&s, false)?.mass());
            say!("area_eps {:.6}", occt_gprop::brep_gprop::surface_properties_eps(&s, 1e-6, false)?.0.mass());
        }
        "truth" if arguments.len() > 2 && text(2)?.starts_with('(') => {
            let o = overlap(known(1)?, known(2)?);
            say!("depth {:.6}", o.depth);
            say!("volume {} +- {:.1e}", o.volume.value, o.volume.error);
        }
        "truth" => {
            let (b, lines) = (known(1)?, number(2).unwrap_or(1600.0));
            let v = b.volume(lines as usize);
            say!("volume {} +- {:.1e}", v.value, v.error);
            say!("box {}", b.extent(lines as usize).map(|x| format!("{x:.6}")).join(" "));
        }
        "pieces" => say!("solids {}", known(1)?.pieces(200)),
        "points" => {
            for (p, inside) in known(1)?.test_points(TEST_POINTS) {
                say!("p {} {} {} {}", p[0], p[1], p[2], if inside { 'i' } else { 'o' });
            }
        }
        other => return Err(format!("no such command: {other}").into()),
    }
    say!("seconds {:.2}", start.elapsed().as_secs_f64());
    Ok(())
}

pub fn read_step(file: &str) -> Outcome<Shape> {
    Ok(occt_step::for_datum::import_step(file, std::fs::read(file)?, &mut |s, _| Ok(s.clone()))?)
}

/// Everything that datum takes away from a shape, byte for byte: the files `prefix`.tri, .step and .brep.
fn dump(s: &Shape, prefix: &str) -> Outcome<()> {
    let parameters = occt_mesh::Parameters { deflection: 0.05, angle: 0.5, in_parallel: true, ..Default::default() };
    let mesh = occt_mesh::IncrementalMesh::with_parameters(s, parameters).into_result();
    let mut triangles = String::new();
    for f in crate::shapes::each(s, ShapeEnum::Face) {
        match mesh.triangulation_for_face(&occt_topo::Face::try_from(f)?) {
            Some(t) => {
                writeln!(triangles, "face {}", t.triangles.len())?;
                for p in &t.nodes {
                    writeln!(triangles, "{:?} {:?} {:?}", p.x(), p.y(), p.z())?;
                }
                for t in &t.triangles {
                    writeln!(triangles, "{t:?}")?;
                }
            }
            None => triangles.push_str("face without\n"),
        }
    }
    std::fs::write(format!("{prefix}.tri"), triangles)?;
    std::fs::write(format!("{prefix}.step"), occt_step::for_datum::write_step(s, "part.step")?)?;
    std::fs::write(format!("{prefix}.brep"), occt_topo::brep_tools::write(s))?;
    Ok(())
}

/// The lines in which a shape crosses the plane at `x`.
fn section(s: Shape, x: f64) -> Outcome<Shape> {
    let plane = Pln::from_pnt_dir(Pnt::new(x, 0.0, 0.0), Dir::new(1.0, 0.0, 0.0)?);
    let mut m = occt_bop::SectionApi::with_plane(s, &plane, false)?;
    m.set_approximation(true);
    m.build();
    if !m.is_done() || m.has_errors() {
        return Err("section: not done".into());
    }
    Ok(m.shape().clone())
}

/// Where a line crosses a shape: each place once, in order.
fn ray(s: &Shape, line: &Lin) -> Outcome<Vec<f64>> {
    let mut hits = vec![];
    let mut met = Inter::with_line(s, line, 1e-7)?;
    while met.more() {
        hits.push(met.point()?.w);
        met.next()?;
    }
    hits.sort_by(f64::total_cmp);
    hits.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    Ok(hits)
}
