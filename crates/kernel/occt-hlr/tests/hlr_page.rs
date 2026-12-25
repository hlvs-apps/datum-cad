// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings as datum makes them (oracle/hlr_page.cpp): the lines of each shape, and the points read off them.

mod common;

use common::{bodies_and_cases, first_difference, report};
use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_brepbuilder2::gcpnts::UniformAbscissa;
use occt_geom::CurveType;
use occt_gp::{Ax2, Dir, Pnt, XYZ};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_testkit::{fa, fs};
use occt_topo::brep::tool;
use occt_topo::{top_exp, Edge, Explorer, Shape, ShapeEnum};
use serde_json::Value;
use std::collections::BTreeMap;

const LINES: [(Kind, bool); 6] =
    [(Kind::Sharp, true), (Kind::OutLine, true), (Kind::Sharp, false), (Kind::OutLine, false), (Kind::Rg1Line, true), (Kind::RgNLine, true)];

fn read_off(c: &Shape, out: &mut Vec<f64>) {
    for e in Explorer::find(c, ShapeEnum::Edge).map(Edge::from_shape_unchecked) {
        let mut ac = BRepAdaptorCurve::default();
        if ac.initialize(&e).is_err() {
            continue;
        }
        let mut push = |p: Pnt| out.extend([p.x(), p.y()]);
        if ac.get_type() == CurveType::Line {
            let (v1, v2) = top_exp::vertices(&e, false);
            if !v1.is_null() && !v2.is_null() {
                push(tool::pnt(&v1));
                push(tool::pnt(&v2));
            }
        } else if let Ok(ua) = UniformAbscissa::with_nb_points_all(&CurveAdaptor::from(ac.clone()), 32, -1.0) {
            for i in 1..=ua.nb_points().unwrap_or(0) {
                push(ac.d0(ua.parameter(i).unwrap()).unwrap());
            }
        }
    }
}

fn drawing(c: &Value, on: &[&str], bodies: &BTreeMap<String, Shape>) -> occt_hlr::Result<Algo> {
    let dir = |k: &str| -> Dir {
        let [x, y, z] = fa(&c[k]);
        Dir::from_xyz_unchecked(XYZ::new(x, y, z))
    };
    let mut a = Algo::new();
    for n in on {
        a.add(&bodies[*n], 0);
    }
    a.set_projector(Projector::from_ax2(&Ax2::new(Pnt::new(0.0, 0.0, 0.0), dir("n"), dir("x"))?));
    a.update()?;
    a.hide()?;
    Ok(a)
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn pages() {
    let (bodies, cases) = bodies_and_cases("hlr_page");
    let mut wrong = Vec::new();
    for c in &cases {
        let on: Vec<&str> = c["on"].as_array().unwrap().iter().map(|n| n.as_str().unwrap()).collect();
        let at = format!("{} from {}", on.join("+"), c["n"]);
        let mut a = match drawing(c, &on, &bodies) {
            Ok(a) => a,
            Err(e) => {
                wrong.push(format!("{at}: {e}"));
                continue;
            }
        };
        let Some(by) = c.get("by") else {
            wrong.push(format!("{at}: OCCT throws {}", c["throws"]));
            continue;
        };
        let bad = on.iter().zip(by.as_array().unwrap()).find_map(|(n, want)| {
            let of = (on.len() > 1).then(|| &bodies[*n]);
            let mut points = Vec::new();
            for ((typ, visible), want) in LINES.iter().zip(want["lines"].as_array().unwrap()) {
                let c = match compound_of_edges(&mut a, of, *typ, *visible, false) {
                    Ok(c) => c,
                    Err(e) => return Some(format!("{typ:?} visible {visible} of {n}: {e}")),
                };
                let got = c.as_ref().map_or(String::new(), occt_shapediff::brep_write::write);
                if let Some(d) = first_difference(want.as_str().unwrap_or(""), &got) {
                    return Some(format!("{typ:?} visible {visible} of {n}: {d}"));
                }
                c.iter().for_each(|c| read_off(c, &mut points));
            }
            let want = fs(&want["points"]);
            (points != want).then(|| {
                let i = want.iter().zip(&points).position(|(a, b)| a != b);
                format!("points of {n}: {} and {} numbers, first difference {i:?}", want.len(), points.len())
            })
        });
        if let Some(b) = bad {
            wrong.push(format!("{at}: {b}"));
        }
    }
    report("pages", cases.len(), &wrong);
}

/// Processor time of this thread in ms.
fn cpu_ms() -> f64 {
    let s = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap();
    s.split_whitespace().next().unwrap().parse::<f64>().unwrap() / 1e6
}

/// The processor time each group of bodies takes, Update, Hide and the compounds, in ms for a drawing; `hlr_page time` prints the
/// same for OCCT.
#[test]
#[ignore = "a measurement"]
fn time() {
    let (bodies, cases) = bodies_and_cases("hlr_page");
    let mut groups: Vec<(Vec<&str>, f64, usize)> = Vec::new();
    for c in &cases {
        let on: Vec<&str> = c["on"].as_array().unwrap().iter().map(|n| n.as_str().unwrap()).collect();
        let t = cpu_ms();
        let mut a = drawing(c, &on, &bodies).unwrap();
        for (typ, visible) in &LINES[..4] {
            compound_of_edges(&mut a, None, *typ, *visible, false).unwrap();
        }
        let ms = cpu_ms() - t;
        match groups.last_mut().filter(|g| g.0 == on) {
            Some(g) => (g.1, g.2) = (g.1 + ms, g.2 + 1),
            None => groups.push((on, ms, 1)),
        }
    }
    for (on, ms, n) in groups {
        println!("{} {:.3}", on.join(" "), ms / n as f64);
    }
}
