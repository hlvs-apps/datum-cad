// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeFilling against OCCT (oracle/brepfill_filling.cpp). The faces are compared as BRepTools text, number
//! by number.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use occt_brepfill::api::MakeFilling;
use occt_brepfill::filling::FillingSettings;
use occt_brepfill::Result;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, GeomSurface, Shape as GeomShape};
use occt_gp::Pnt;
use occt_shapediff::read_text;
use occt_topo::brep_tools;
use occt_testkit::{fa, fs, golden, Agreement};
use occt_topo::brep::tool;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{top_exp, Edge, Face, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::Value;

#[test]
fn some_fillings() {
    compare("brepfill_filling_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn fillings() {
    compare("brepfill_filling");
}

/// Faces of designs taken away, letters, threads, odd contours, initial surfaces of every kind, settings at their ends
/// (oracle/check_filling.cpp).
#[test]
fn some_more_fillings() {
    compare("check_filling_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn more_fillings() {
    compare("check_filling");
}

/// Fillings whose curves on the plate have corners, which BRepLib::SameParameter makes smooth in their parameter.
#[test]
fn some_fillings_with_corners_in_a_pcurve() {
    compare("check_filling_c0");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn fillings_with_corners_in_a_pcurve() {
    compare("check_filling_c0_all");
}

/// Bodies of booleans, faces beside a filled one, polylines, bodies far from the origin, edges across the contour, outlines
/// on curved surfaces, rational curves, needles (oracle/check2_filling.cpp).
#[test]
fn some_fillings_of_other_shapes() {
    compare("check2_filling_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn fillings_of_other_shapes() {
    compare("check2_filling");
}

fn order(x: f64) -> GeomShape {
    [GeomShape::C0, GeomShape::G1, GeomShape::C1, GeomShape::G2][x as usize]
}

struct Built {
    filling: MakeFilling,
    ret: Vec<f64>,
    bounds: Vec<Edge>,
}

fn build(set: &[f64; 9], ops: &[Vec<f64>], builds: i64, shapes: &[Shape]) -> Result<Built> {
    let [degree, npc, nit, tol2d, tol3d, tol_ang, tol_curv, max_deg, max_segments] = *set;
    let mut filling = MakeFilling::new(FillingSettings {
        degree: degree as i32,
        nb_pts_on_cur: npc as i32,
        nb_iter: nit as i32,
        tol2d,
        tol3d,
        tol_ang,
        tol_curv,
        max_deg: max_deg as usize,
        max_segments: max_segments as usize,
    });
    let edge = |i: f64| Edge::from_shape_unchecked(shapes[i as usize].clone());
    let face = |i: f64| Face::from_shape_unchecked(shapes[i as usize].clone());
    let (mut ret, mut bounds) = (vec![], vec![]);
    for p in ops {
        ret.push(match p[0] as i32 {
            0 => {
                if p[3] != 0. {
                    bounds.push(edge(p[1]));
                }
                filling.add_edge(&edge(p[1]), order(p[2]), p[3] != 0.)
            }
            1 => {
                if p[4] != 0. {
                    bounds.push(edge(p[1]));
                }
                filling.add_edge_on_face(&edge(p[1]), &face(p[2]), order(p[3]), p[4] != 0.)
            }
            2 => filling.add_face(&face(p[1]), order(p[2])),
            3 => filling.add_point(Pnt::new(p[1], p[2], p[3]))?,
            4 => filling.add_point_on_face(p[1], p[2], &face(p[3]), order(p[4]))?,
            _ => {
                filling.load_init_surface(&face(p[1]));
                continue;
            }
        } as f64);
    }
    for _ in 0..builds {
        filling.build()?;
    }
    Ok(Built { filling, ret, bounds })
}

/// Compares two shape texts: the words have to be equal, the numbers are counted.
fn compare_text(agr: &mut Agreement, what: &str, got: &str, want: &str) -> bool {
    let (g, w): (Vec<_>, Vec<_>) = (got.split_whitespace().collect(), want.split_whitespace().collect());
    for (a, b) in g.iter().zip(&w) {
        match (a.parse::<f64>(), b.parse::<f64>()) {
            (Ok(a), Ok(b)) => agr.check(|| what.to_string(), a, b),
            _ if a == b => {}
            _ => return false,
        }
    }
    g.len() == w.len()
}

/// The largest of: distance between the curve in space of an edge of the face and its curve on the surface, over the
/// tolerance of the edge. More than 1 is a face that breaks its own promise.
fn worst_edge(face: &Face) -> f64 {
    let surface = tool::surface_transformed(face).unwrap().unwrap();
    let mut worst: f64 = 0.;
    let mut edges = IndexedMapOfShape::new();
    top_exp::map_shapes_all(face, &mut edges, true, true);
    for s in edges.iter().filter(|s| s.shape_type() == ShapeEnum::Edge) {
        let e = Edge::from_shape_unchecked(s.clone());
        let (Some(c3d), loc, first, last) = tool::curve(&e) else { continue };
        let (Some(c2d), ..) = tool::curve_on_surface(&e, face) else { continue };
        for i in 0..=60 {
            let t = first + (last - first) * f64::from(i) / 60.;
            let q = c2d.d0(t).unwrap();
            let p = c3d.d0(t).unwrap().transformed(&loc.transformation());
            worst = worst.max(p.distance(&surface.d0(q.x(), q.y()).unwrap()) / tool::tolerance_edge(&e));
        }
    }
    worst
}

fn compare(name: &str) {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let (mut loose, mut agr, mut fails, mut thrown, mut undone, mut crashed) = (vec![], Agreement::default(), vec![], 0, 0, 0);
    for c in golden(name) {
        let k = c["c"].as_i64().unwrap();
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let who = format!("case {k} kind {}", c["kind"]);
        let input = read_text(c["in"].as_str().unwrap()).expect("input compound");
        let shapes: Vec<Shape> = TIter::of(&input).collect();
        let ops: Vec<Vec<f64>> = c["ops"].as_array().unwrap().iter().map(fs).collect();
        let start = std::time::Instant::now();
        let built = build(&fa(&c["set"]), &ops, c["n"].as_i64().unwrap(), &shapes);
        if std::env::var_os("GPL_TIME").is_some() {
            eprintln!("{who}: {:.6} s", start.elapsed().as_secs_f64());
        }
        if c.get("crash").is_some() {
            crashed += 1;
            if let Err(e) = built {
                eprintln!("{who}: OCCT crashes, here {e}");
            }
            continue;
        }
        let mut agr_c = Agreement::default();
        // The input shapes, whose vertices the wires can make larger.
        let after = c.get("in2").unwrap_or(&c["in"]).as_str().unwrap();
        if !compare_text(&mut agr_c, "input", &brep_tools::write(&input), after) && c.get("x").is_none() {
            fails.push(format!("{who}: the input differs afterwards"));
        }
        let b = match built {
            Err(_) if c.get("x").is_some() => {
                thrown += 1;
                continue;
            }
            Err(e) => {
                fails.push(format!("{who}: {e}"));
                continue;
            }
            Ok(_) if c.get("x").is_some() => {
                fails.push(format!("{who}: OCCT throws"));
                continue;
            }
            Ok(b) => b,
        };
        agr_c.check_all("returned", &b.ret, &fs(&c["ret"]));
        if b.filling.is_done() != (c["done"] == 1) {
            fails.push(format!("{who}: done {}", b.filling.is_done()));
            continue;
        }
        if !b.filling.is_done() {
            undone += 1;
            continue;
        }
        let f = &b.filling;
        let errors = [f.g0_error().unwrap(), f.g1_error().unwrap(), f.g2_error().unwrap()];
        agr_c.check_all("errors", &errors, &fs(&c["err"]));
        let face = f.shape().unwrap();
        let worst = worst_edge(face);
        if worst > 1.01 {
            loose.push(format!("{who}: an edge is {worst} times its tolerance off, G0 error {:e}", errors[0]));
        }
        if !compare_text(&mut agr_c, "face", &brep_tools::write(face), c["out"].as_str().unwrap()) {
            fails.push(format!("{who}: the faces are not built alike"));
            if only.is_some() {
                eprintln!("{}\n---- OCCT\n{}", brep_tools::write(face), c["out"].as_str().unwrap());
            }
            continue;
        }
        let (mut all, mut old) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
        top_exp::map_shapes_all(face, &mut all, true, true);
        for e in &b.bounds {
            top_exp::map_shapes_all(e, &mut old, true, true);
        }
        let mut gen = vec![];
        for s in old.iter() {
            match f.generated(s) {
                Some(n) => gen.extend([all.find_index(n) as f64, n.orientation() as i32 as f64]),
                None => gen.extend([-1., -1.]),
            }
        }
        agr_c.check_all("generated", &gen, &fs(&c["gen"]));
        agr.compared += agr_c.compared;
        agr.exact += agr_c.exact;
        if agr_c.max_ulps > agr.max_ulps {
            (agr.max_ulps, agr.max_abs, agr.worst) = (agr_c.max_ulps, agr_c.max_abs, format!("{who} {}", agr_c.worst));
        }
        if agr_c.max_ulps > 0 {
            eprintln!("{who}: {} of {} differ, worst {} ulps {}", agr_c.compared - agr_c.exact, agr_c.compared, agr_c.max_ulps, agr_c.worst);
        }
    }
    eprintln!("{thrown} exceptions and {undone} not done on both sides, {crashed} crashes of OCCT");
    eprintln!("{} faces have an edge beyond its tolerance, in OCCT too:\n{}", loose.len(), loose.join("\n"));
    assert!(fails.is_empty(), "{} fail:\n{}", fails.len(), fails.join("\n"));
    agr.assert_within(name, 0);
}

/// The stored inputs with settings and orders that nobody means, with edges twice, left out or null: an answer or an
/// error, no panic and no endless loop.
#[test]
fn wild_settings() {
    let cases: Vec<Value> = ["check_filling_small", "brepfill_filling_small", "check_filling_c0"].iter().flat_map(|n| golden(n)).collect();
    let mut seed = 0x3e77_u64;
    let mut next = move || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) as usize
    };
    let wild: [&[f64]; 9] = [
        &[-1., 0., 1., 2., 3., 9., 10.],
        &[-7., 0., 1., 2., 15., 40.],
        &[-1., 0., 1., 2., 5.],
        &[f64::NAN, -1., 0., 1e-12, 1., 1e9],
        &[f64::NAN, -1., 0., 1e-12, 1., 1e9],
        &[f64::NAN, -1., 0., 1e-12, 1., 1e9],
        &[f64::NAN, -1., 0., 1e9],
        &[0., 1., 2., 14., 15., 40.],
        &[0., 1., 2., 30.],
    ];
    let mut bad = vec![];
    for k in 0..400 {
        let c = cases[next() % cases.len()].clone();
        let mut set = fa::<9>(&c["set"]);
        for _ in 0..1 + next() % 3 {
            let i = next() % 9;
            set[i] = wild[i][next() % wild[i].len()];
        }
        let mut ops: Vec<Vec<f64>> = c["ops"].as_array().unwrap().iter().map(fs).collect();
        match next() % 5 {
            0 => ops.push(ops[0].clone()),
            1 => {
                ops.remove(next() % ops.len());
            }
            2 => ops.iter_mut().filter(|o| o[0] == 1.).for_each(|o| o[3] = (next() % 4) as f64),
            3 => ops.reverse(),
            _ => {}
        }
        let null = (next() % 6 == 0).then(&mut next);
        let (tx, rx) = std::sync::mpsc::channel();
        let what = format!("case {k} from {}: {set:?} {null:?}", c["c"]);
        std::thread::spawn(move || {
            let run = std::panic::AssertUnwindSafe(|| {
                let input = read_text(c["in"].as_str().unwrap()).unwrap();
                let mut shapes: Vec<Shape> = TIter::of(&input).collect();
                if let Some(at) = null {
                    let n = shapes.len();
                    shapes[at % n] = Shape::default();
                }
                build(&set, &ops, 1 + k % 2, &shapes).map(|b| b.filling.shape().map(|f| brep_tools::write(f).len()).unwrap_or(0))
            });
            let _ = tx.send(std::panic::catch_unwind(run).map(|r| r.map_err(|e| e.to_string())).map_err(|_| "panics"));
        });
        match rx.recv_timeout(std::time::Duration::from_secs(100)) {
            Ok(Ok(_)) => {}
            Ok(Err(e)) => bad.push(format!("{what}: {e}")),
            Err(_) => bad.push(format!("{what}: more than 100 s")),
        }
    }
    assert!(bad.is_empty(), "{} of 400:\n{}", bad.len(), bad.join("\n"));
}
