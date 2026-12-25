// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeFilling against OCCT (oracle/brepfill_filling.cpp). The faces are compared as BRepTools text, number
//! by number.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use occt_brepfill::api::MakeFilling;
use occt_brepfill::filling::FillingSettings;
use occt_brepfill::Result;
use occt_geom::Shape as GeomShape;
use occt_gp::Pnt;
use occt_shapediff::read_text;
use occt_topo::brep_tools;
use occt_testkit::{fa, fs, golden, Agreement};
use occt_topo::topods::Iterator as TIter;
use occt_topo::{top_exp, Edge, Face, IndexedMapOfShape, Shape};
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

fn order(x: f64) -> GeomShape {
    [GeomShape::C0, GeomShape::G1, GeomShape::C1, GeomShape::G2][x as usize]
}

struct Built {
    filling: MakeFilling,
    ret: Vec<f64>,
    bounds: Vec<Edge>,
}

fn build(c: &Value, shapes: &[Shape]) -> Result<Built> {
    let [degree, npc, nit, tol2d, tol3d, tol_ang, tol_curv, max_deg, max_segments] = fa::<9>(&c["set"]);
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
    for op in c["ops"].as_array().unwrap() {
        let p = fs(op);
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
    let start = std::time::Instant::now();
    for _ in 0..c["n"].as_i64().unwrap() {
        filling.build()?;
    }
    if std::env::var_os("GPL_TIME").is_some() {
        eprintln!("case {}: {:.6} s", c["c"], start.elapsed().as_secs_f64());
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

fn compare(name: &str) {
    let only: Option<i64> = std::env::var("CASE").ok().map(|c| c.parse().unwrap());
    let (mut agr, mut fails, mut thrown, mut undone, mut crashed) = (Agreement::default(), vec![], 0, 0, 0);
    for c in golden(name) {
        let k = c["c"].as_i64().unwrap();
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let who = format!("case {k} kind {}", c["kind"]);
        let input = read_text(c["in"].as_str().unwrap()).expect("input compound");
        let shapes: Vec<Shape> = TIter::of(&input).collect();
        let built = build(&c, &shapes);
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
    assert!(fails.is_empty(), "{} fail:\n{}", fails.len(), fails.join("\n"));
    agr.assert_within(name, 0);
}
