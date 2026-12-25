// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What a case can ask for.

use crate::measure::{measure, measure_mesh, say_box, TEST_POINTS};
use crate::shape_text::parse;
use crate::shapes::{boolean, build, distinct, strip_of_issue_162};
use crate::truth::{overlap, Body};
use crate::{drawing, say, Outcome};
use occt_bop::Operation;
use occt_brepbuilder::MakeFace;
use occt_classify::brep_class3d::SolidClassifier;
use occt_brepextrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_classify::inter::Inter;
use occt_geom::{HSurface, Plane, Surface};
use occt_gp::{Ax2, Ax3, Dir, Lin, Pnt};
use occt_topo::{Shape, ShapeEnum, State};
use std::sync::Arc;
use std::time::Instant;

pub fn run(arguments: &[String]) -> Outcome<()> {
    let start = Instant::now();
    let text = |i: usize| arguments.get(i).map(String::as_str).ok_or(format!("argument {i} is missing"));
    let number = |i: usize| Outcome::Ok(text(i)?.parse::<f64>()?);
    let numbers = |from: usize| arguments[from..].iter().map(|a| Ok(a.parse()?)).collect::<Outcome<Vec<f64>>>();
    let shape = |i: usize| build(&parse(text(i)?)?);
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
                std::fs::write(text(2)?, occt_io::write_step(&s, "part")?)?;
                say!("written 1");
                measure(&read_step(text(2)?)?, "back_", points.as_deref());
            }
            if what == "mesh" {
                measure_mesh(&s, number(2)?, formula.as_ref())?;
            }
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
        "gap" => {
            let gap = DistShapeShape::new(&shape(1)?, &shape(2)?, ExtFlag::MinMax, ExtAlgo::Grad, 1)?.value()?;
            say!("gap {gap:.9}");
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

fn read_step(file: &str) -> Outcome<Shape> {
    let read = occt_io::read_step(&std::fs::read(file)?)?;
    for w in &read.warnings {
        say!("read_warning {w}");
    }
    Ok(read.shape)
}

/// The lines in which a shape crosses the plane at `x`.
fn section(s: Shape, x: f64) -> Outcome<Shape> {
    let frame = Ax2::new(Pnt::new(x, 0.0, 0.0), Dir::new(1.0, 0.0, 0.0)?, Dir::new(0.0, 1.0, 0.0)?)?;
    let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::from_ax2(&frame))));
    let face = MakeFace::surface_bounds(&plane, -500.0, 500.0, -500.0, 500.0, 1e-7)?.face_result()?.clone();
    let mut m = occt_bop::SectionApi::new(s, face.into_shape(), false);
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
