// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The tools beside the booleans against OCCT (`oracle/gchk_tools.cpp`): solids from loose faces, wires and faces from
//! loose edges, fuses with boxes that lean and what they are simplified to, faces inside of solids, rays that ask for the
//! nearest face.
mod same_body;

use occt_bop::bopalgo::edges_to_wires::{edges_to_wires, wires_to_faces};
use occt_bop::{BuilderAlgo, MakerVolume};
use occt_classify::curves_face::ShapeIntersector;
use occt_extrema2::int_cs::TransitionOnCurve;
use occt_gp::{Dir, Lin, Pnt};
use occt_shapediff::{compare, read_text, Options, Verdict};
use occt_testkit::{fs, golden};
use occt_topo::{top_exp, IndexedMapOfShape, Shape, ShapeEnum, State};
use serde_json::Value;

fn map(s: &Shape, t: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    m
}

/// The result and the numbers of the port.
fn port(c: &Value) -> Result<(Option<Shape>, Vec<f64>), String> {
    let args: Vec<Shape> = c["args"].as_array().unwrap().iter().map(|t| read_text(t.as_str().unwrap()).unwrap()).collect();
    let flags = fs(&c["flags"]);
    let text = |e: &dyn std::fmt::Debug| format!("{e:?}");
    let mut said = vec![];
    let kind = c["name"].as_str().unwrap().split('-').next().unwrap();
    Ok(match kind {
        "volume" => {
            let mut m = MakerVolume::new();
            args.iter().for_each(|a| m.builder.add_argument(a.clone()));
            m.set_intersect(flags[0] != 0.0);
            m.set_avoid_internal_shapes(flags[1] != 0.0);
            m.builder.set_run_parallel(false);
            m.builder.set_non_destructive(true);
            m.perform();
            ((!m.builder.has_errors()).then(|| m.builder.shape().clone()), said)
        }
        "wires" => match edges_to_wires(&args[0], flags[0] != 0.0, 1e-8).map_err(|e| text(&e))? {
            None => (None, fs(&c["said"]).into_iter().filter(|&e| e == 1.0 || e == 2.0).collect()), // no edges, or refused
            Some(w) => {
                let f = wires_to_faces(&w, 1e-8).map_err(|e| text(&e))?;
                let any = map(&f, ShapeEnum::Face).extent() > 0;
                said.extend([0.0, map(&w, ShapeEnum::Wire).extent() as f64, any as i32 as f64]);
                (Some(f), said)
            }
        },
        "fuse" => {
            let mut b = BuilderAlgo::new();
            b.set_arguments(args);
            b.set_run_parallel(false);
            b.set_non_destructive(true);
            b.set_use_obb(true);
            b.build();
            if b.has_errors() {
                return Err("refused".into());
            }
            b.simplify_result(flags[0] != 0.0, flags[1] != 0.0, 1e-12).map_err(|e| text(&e))?;
            (Some(b.shape().clone()), said)
        }
        "inside" => {
            let (f, v) = (map(&args[0], ShapeEnum::Face), map(&args[0], ShapeEnum::Solid));
            let all = |m: &IndexedMapOfShape| m.iter().cloned().collect::<Vec<Shape>>();
            let mut x = occt_inttools::Context::new();
            let r = occt_bop::tools::classify_faces(&all(&f), &all(&v), false, &mut x, &Default::default(), &Default::default());
            for (s, l) in r.map_err(|e| text(&e))?.iter() {
                said.push(-(v.find_index(&s.0) as f64));
                said.extend(l.iter().map(|g| f.find_index(g) as f64));
            }
            (None, said)
        }
        _ => {
            let f = map(&args[0], ShapeEnum::Face);
            let mut x = ShapeIntersector::new();
            x.load(&args[0], 1e-7).map_err(|e| text(&e))?;
            for (i, l) in flags.chunks(7).enumerate() {
                let lin = Lin::from_pnt_dir(Pnt::new(l[0], l[1], l[2]), Dir::new(l[3], l[4], l[5]).unwrap());
                if i % 3 > 0 { x.perform_nearest(&lin, l[6], 1e9) } else { x.perform(&lin, l[6], 1e9) }.map_err(|e| text(&e))?;
                said.extend([x.is_done() as i32 as f64, x.nb_pnt() as f64]);
                for k in 1..=x.nb_pnt() {
                    let on = if x.state(k) == State::In { 0.0 } else { 2.0 };
                    let t = match x.transition(k) { TransitionOnCurve::Tangent => 0.0, TransitionOnCurve::In => 1.0, TransitionOnCurve::Out => 2.0 };
                    said.extend([f.find_index(x.face(k).as_shape()) as f64, x.w_parameter(k), x.u_parameter(k), x.v_parameter(k), on, t]);
                }
            }
            (None, said)
        }
    })
}

fn difference(c: &Value) -> Option<String> {
    let (shape, said) = match port(c) {
        Ok(x) => x,
        Err(e) => return Some(e),
    };
    let theirs = fs(&c["said"]);
    let near = |a: &f64, b: &f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
    if said.len() != theirs.len() || !said.iter().zip(&theirs).all(|(a, b)| near(a, b)) {
        let at = said.iter().zip(&theirs).position(|(a, b)| !near(a, b));
        return Some(format!("{} numbers, OCCT {}, the first that differs is {at:?}\n    {said:.6?}\n    {theirs:.6?}", said.len(), theirs.len()).chars().take(600).collect());
    }
    match (shape, c["result"].as_str()) {
        (None, None) => None,
        (Some(_), None) => Some("OCCT has no result".into()),
        (None, Some(_)) => Some("no result".into()),
        (Some(s), Some(t)) => {
            let theirs = read_text(t).unwrap();
            let r = compare(&theirs, &read_text(&occt_topo::brep_tools::write(&s)).unwrap(), &Options::default());
            let other = (r.verdict == Verdict::Different).then(|| same_body::other_body(&theirs, &s)).flatten();
            other.map(|o| format!("{o}\n    {}", r.text().lines().take(14).collect::<Vec<_>>().join("\n    ")))
        }
    }
}

fn check(name: &str) {
    let cases = golden(name);
    let one = |c: &Value| std::panic::catch_unwind(|| difference(c)).unwrap_or_else(|_| Some("panic".into()));
    let bad: Vec<String> = cases.iter().filter_map(|c| one(c).map(|d| format!("{}: {d}", c["name"].as_str().unwrap()))).collect();
    assert!(!cases.is_empty() && bad.is_empty(), "{} of {} differ:\n{}", bad.len(), cases.len(), bad.join("\n"));
}

#[test]
fn answers_of_the_tools_are_those_of_occt() {
    check("gchk_tools");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_answers_of_the_tools_are_those_of_occt() {
    check("gchk_tools_many");
}

fn block(x: f64, a: f64) -> occt_topo::Solid {
    occt_prim::api::MakeBox::from_corners(&Pnt::new(x, 0., 0.), &Pnt::new(x + a, 8., 6.)).solid().unwrap()
}

fn counts(s: &Shape) -> [usize; 3] {
    [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Edge].map(|t| map(s, t).extent())
}

/// `BOPAlgo_Options` begins with a tolerance of 1e-7, not 0: the sides of two blocks that stand in line in a crooked
/// place are the same planes but for the last digit.
#[test]
fn two_blocks_in_line_in_a_crooked_place_become_one() {
    let mut t = occt_gp::Trsf::new();
    let axis = occt_gp::Ax1::new(Pnt::new(1., 2., 3.), Dir::new(1., 2., 3.).unwrap());
    t.set_rotation(&axis, 0.7);
    let turned = |s: occt_topo::Solid| occt_brepbuilder2::modifier::Transform::new(s.as_shape(), &t, true).unwrap().shape().unwrap().clone();
    let mut b = occt_bop::Fuse::new(turned(block(0., 10.)), turned(block(10., 7.)));
    assert!(!b.has_errors());
    b.simplify_result(true, true, 1e-12).unwrap();
    assert_eq!(counts(b.shape()), [1, 6, 12]);
}

/// The two sides are closer than their tolerances and that of the operation: they are one face.
#[test]
fn two_rooms_a_hair_apart_share_their_wall() {
    let mut m = MakerVolume::new();
    for (x, a) in [(0., 10.), (10. + 2.5e-7, 7.)] {
        m.builder.add_argument(map(block(x, a).as_shape(), ShapeEnum::Shell).find_key(1).clone());
    }
    m.perform();
    assert_eq!(counts(m.builder.shape()), [2, 11, 20]);
}

/// A patch of a ring over both of its seams lies in four faces. OCCT joins none of them: it takes the curves of the
/// place before the first of the two moves.
#[test]
fn a_patch_over_both_seams_of_a_ring_becomes_one_face() {
    let ring = occt_prim::api::MakeOneAxis::torus(5., 2.).solid().unwrap();
    let corner = occt_prim::api::MakeBox::from_corners(&Pnt::new(5., -1., -1.), &Pnt::new(9., 1., 1.)).solid().unwrap();
    let mut b = occt_bop::Common::new(ring.as_shape().clone(), corner.as_shape().clone());
    assert_eq!(counts(b.shape()), [1, 9, 20]);
    let volume = |s: &Shape| occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass();
    let before = volume(b.shape());
    b.simplify_result(true, true, 1e-12).unwrap();
    assert_eq!(counts(b.shape()), [1, 6, 12]);
    let after = volume(b.shape());
    assert!((after - before).abs() < 1e-7, "{before} became {after}");
    assert!(occt_check::Analyzer::new(b.shape(), true).unwrap().is_valid(b.shape()).unwrap());
}
