// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_NormalProjection` against OCCT (`oracle/offset3d_normproj.cpp`).

mod offset3d;

use occt_brepalgo::NormalProjection;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, GeomSurface};
use occt_testkit::{f, golden};
use occt_topo::brep::tool;
use occt_topo::{topods, Explorer, ShapeEnum};
use offset3d::{dump, map, near, read, text, Tally};
use serde_json::{json, Value};

/// Curves that run along the border of a surface cut to less than its period, or end at it: the port projects them, OCCT
/// throws or leaves out the end (`has_seam` in DEPARTURES.md).
const ALONG_A_BORDER: &[&str] = &[
    "box_fillet_all 2",
    "box_fillet_all 3",
    "box_fillet_all 4",
    "box_fillet_all 5",
    "l_fillet 1",
    "l_fillet 4",
    "revolved 2",
    "revolved 3",
    "revolved 5",
];

fn case(t: &mut Tally, name: &str, c: &Value) -> Result<(), Box<dyn std::error::Error>> {
    let body = read(&c["body"]);
    let es = map(&read(&c["in"]), ShapeEnum::Edge);
    let fs = map(&body, ShapeEnum::Face);
    let mut p = NormalProjection::from_shape(&body);
    for e in es.iter() {
        p.add(e)?;
    }
    p.set_max_distance(f(&c["max"]));
    p.compute3d(c["with3d"] != 0);
    p.set_limit(c["limit"] != 0);
    p.build()?;
    if ALONG_A_BORDER.contains(&name) {
        t.check(format!("{name} done"), &json!(p.is_done()), &json!(true));
        return Ok(());
    }
    t.check(format!("{name} done"), &json!(i32::from(p.is_done())), &c["done"]);
    if c["done"] == "x" {
        return Ok(());
    }
    let r = text(p.projection());
    let occt = c["r"].as_str().unwrap();
    if r != occt {
        dump(&name.replace(' ', "_"), &r, occt);
    }
    if r != occt && near(&r, occt, 1.0e-13) {
        t.near += 1;
    } else {
        t.check(format!("{name} projection"), &json!(r), &c["r"]);
    }
    let mut of = Vec::new();
    for e in Explorer::find(p.projection(), ShapeEnum::Edge) {
        let e = topods::edge(&e)?;
        of.push(json!([es.find_index(p.ancestor(&e)?), fs.find_index(p.couple(&e)?)]));
    }
    t.check(format!("{name} ancestors"), &Value::Array(of), &c["of"]);
    let gen = es.iter().map(|e| json!(p.generated(e).unwrap().len())).collect();
    t.check(format!("{name} generated"), &Value::Array(gen), &c["gen"]);
    let mut l = Vec::new();
    let wire = p.build_wire(&mut l).map_or(json!("x"), |b| json!(i32::from(b)));
    t.check(format!("{name} is a wire"), &wire, &c["wire"]);
    t.check(format!("{name} wire"), &json!(l.first().map(text).unwrap_or_default()), &c["w"]);
    Ok(())
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn normal_projection() {
    let mut t = Tally::default();
    for c in golden("offset3d_normproj") {
        let name = format!("{} {}", c["name"].as_str().unwrap(), c["n"]);
        if let Err(e) = case(&mut t, &name, &c) {
            t.check(format!("{name}: {e}"), &json!("x"), &c["done"]);
        }
    }
    t.finish("normal projection");
    assert_eq!(t.near, 0);
}

/// The bodies of `oracle/offset3d_check.cpp`. Where OCCT throws, `offset3d_check.rs` looks whether the port's projection
/// is one.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn projections_on_other_bodies() {
    let mut t = Tally::default();
    for c in golden("offset3d_check_normproj").iter().filter(|c| c["done"] != "x") {
        let name = format!("{} {}", c["name"].as_str().unwrap(), c["n"]);
        if let Err(e) = case(&mut t, &name, c) {
            t.check(format!("{name}: {e}"), &json!("x"), &c["done"]);
        }
    }
    t.finish("normal projection");
    assert!(t.near <= 1, "{} differ in the last digits", t.near);
}

/// Where OCCT throws, the port answers. Each place on such an answer has to be the foot of a normal from the given curve:
/// some point of the curve lies on the normal of the face there. That needs no kernel.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn answers_where_occt_throws() {
    let mut bad = vec![];
    for c in golden("offset3d_normproj").iter().filter(|c| c["done"] == "x") {
        let name = format!("{} {}", c["name"].as_str().unwrap(), c["n"]);
        let body = read(&c["body"]);
        let es = map(&read(&c["in"]), ShapeEnum::Edge);
        let mut p = NormalProjection::from_shape(&body);
        for e in es.iter() {
            p.add(e).unwrap();
        }
        p.set_max_distance(f(&c["max"]));
        p.compute3d(c["with3d"] != 0);
        p.set_limit(c["limit"] != 0);
        if let Err(e) = p.build() {
            eprintln!("{name}: {e}");
            continue;
        }
        let (mut worst, mut edges) = (0.0, 0);
        for e in Explorer::find(p.projection(), ShapeEnum::Edge) {
            let e = topods::edge(&e).unwrap();
            let face = topods::face(p.couple(&e).unwrap()).unwrap();
            let (given, gl, a, b) = tool::curve(&topods::edge(p.ancestor(&e).unwrap()).unwrap());
            let given = given.unwrap();
            let (c2d, first, last, _) = tool::curve_on_surface(&e, &face);
            let (c2d, surface) = (c2d.unwrap(), tool::surface_transformed(&face).unwrap().unwrap());
            edges += 1;
            for i in 0..=20 {
                let q = c2d.d0(first + (last - first) * f64::from(i) / 20.).unwrap();
                let on = surface.d1(q.x(), q.y()).unwrap();
                let normal = on.d1u.crossed(&on.d1v).normalized().unwrap();
                let off = |t: f64| {
                    let g = given.d0(t).unwrap().transformed(&gl.transformation());
                    occt_gp::Vec3::from_points(&on.p, &g).crossed(&normal).magnitude()
                };
                let n = 4000;
                let step = (b - a) / f64::from(n);
                let mut t = (0..=n).map(|k| a + step * f64::from(k)).min_by(|x, y| off(*x).total_cmp(&off(*y))).unwrap();
                let mut h = step;
                while h > 1e-9 * (b - a) {
                    match [t - h, t + h].into_iter().find(|x| *x >= a && *x <= b && off(*x) < off(t)) {
                        Some(x) => t = x,
                        None => h /= 2.,
                    }
                }
                worst = f64::max(worst, off(t));
            }
        }
        eprintln!("{name}: {edges} edges, {worst:e} off the normals");
        if worst > 1e-3 {
            bad.push(format!("{name}: {worst:e}"));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
