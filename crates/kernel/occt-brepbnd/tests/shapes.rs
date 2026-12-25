// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add, AddClose, AddOptimal and AddOBB on whole shapes, meshed and not, against OCCT
//! (oracle/brepbnd.cpp). Every number has to be the same to the last bit, but for two kinds of faces, named in
//! `Expected::of`.
use occt_bnd::{BndBox, BndObb};
use occt_brepbnd::{add, add_close, add_obb, add_optimal, Result};
use occt_gp::{Dir, Pnt};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::{top_exp, Builder, Edge, Face, IndexedMapOfShape, Shape, ShapeEnum, Vertex};
use serde_json::Value;
use std::collections::BTreeMap;
use std::sync::Arc;

fn points(v: &Value) -> Vec<Pnt> {
    fs(v).chunks(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect()
}

/// Lays the meshes of OCCT on the shape.
fn lay_mesh(s: &Shape, c: &Value) {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    let face = |v: &Value| Face::from_shape_unchecked(m.find_key(v.as_u64().unwrap() as usize).clone());
    let edge = |v: &Value| Edge::from_shape_unchecked(m.find_key(v.as_u64().unwrap() as usize).clone());
    let rows = |what: &str| c.get(what).map_or(&[][..], |v| v.as_array().unwrap());
    for t in rows("mesh") {
        let triangles = fs(&t[4]).chunks(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect();
        let mut mesh = Triangulation::from_nodes(points(&t[3]), triangles);
        mesh.deflection = f(&t[1]);
        let range = fs(&t[2]);
        if let [x0, y0, z0, x1, y1, z1] = range[..] {
            mesh.cached_min_max = Some((Pnt::new(x0, y0, z0), Pnt::new(x1, y1, z1)));
        }
        Builder.update_face_triangulation(&face(&t[0]), Some(HTriangulation::new(mesh)), true).unwrap();
    }
    for p in rows("polygons") {
        let polygon = Polygon3D { nodes: points(&p[2]), deflection: f(&p[1]), ..Default::default() };
        let e = edge(&p[0]);
        let at = e.location().clone();
        Builder.update_edge_polygon3d(&e, Some(Arc::new(polygon)), &at).unwrap();
    }
    for p in rows("on_mesh") {
        let (mesh, at) = bt::triangulation(&face(&p[1]));
        let nodes = fs(&p[3]).iter().map(|n| *n as usize).collect();
        let polygon = PolygonOnTriangulation { nodes, deflection: f(&p[2]), ..Default::default() };
        Builder.update_edge_polygon_on_triangulation(&edge(&p[0]), Some(Arc::new(polygon)), mesh.as_ref(), &at).unwrap();
    }
}

fn raw(b: BndBox) -> Vec<f64> {
    let (v, flags) = b.raw();
    v.iter().copied().chain([flags as f64]).collect()
}
fn raw_obb(b: BndObb) -> Vec<f64> {
    let axes = b.directions().iter().flat_map(|d| [d.x, d.y, d.z]);
    let c = b.center();
    [c.x, c.y, c.z].into_iter().chain(axes).chain(b.half_sizes()).chain([f64::from(u8::from(b.is_aa_box()))]).collect()
}

fn measure(s: &Shape, what: &str) -> Result<Vec<f64>> {
    let flag = |i: usize| what.as_bytes()[i] == b'1';
    let mut b = BndBox::new();
    match what {
        "add0" | "add1" => add(s, &mut b, flag(3))?,
        "close" => add_close(s, &mut b)?,
        "obbadd" => {
            let axes = [Dir::new(3., 4., 0.)?, Dir::new(-4., 3., 0.)?, Dir::DZ];
            let mut o = BndObb::from_axes(&Pnt::new(1., 2., 3.), [&axes[0], &axes[1], &axes[2]], [2., 3., 4.]);
            add_obb(s, &mut o, true, false, true)?;
            return Ok(raw_obb(o));
        }
        _ if what.starts_with("opt") => add_optimal(s, &mut b, flag(3), flag(4))?,
        _ => {
            let mut o = BndObb::new();
            add_obb(s, &mut o, flag(3), flag(4), flag(5))?;
            return Ok(raw_obb(o));
        }
    }
    Ok(raw(b))
}

/// What a box has to be to OCCT's.
#[derive(PartialEq)]
enum Expected {
    Same,
    /// OCCT boxes a part of a Bezier surface by points on it, which leaves out what lies between them. The port takes
    /// the poles of the part (DEPARTURES.md): its box holds OCCT's.
    Holds,
    /// The box lies along the axes of inertia. occt-gprop measures swept and offset faces to other last digits, and
    /// finer where OCCT has too few points: the box is about as large as OCCT's.
    AsLarge,
    /// Both: it is as large or larger.
    NotSmaller,
}

impl Expected {
    fn of(name: &str, what: &str) -> Expected {
        let starts = |list: &[&str]| list.iter().any(|n| name.starts_with(n));
        let part_of_bezier = starts(&["part of a Bezier", "piece of a Bezier", "straight Bezier", "piece of an offset sheet"]);
        if part_of_bezier && what == "add0" {
            return Expected::Holds;
        }
        let inertia = part_of_bezier || starts(&["turned spline", "piece of a turned", "piece of a drawn", "offset sheet"]);
        if inertia && what.starts_with("obb") {
            let with_tight_box = matches!(what, "obb010" | "obb011");
            return if part_of_bezier && !with_tight_box { Expected::NotSmaller } else { Expected::AsLarge };
        }
        Expected::Same
    }
    fn is_met(&self, mine: &[f64], occt: &[f64]) -> bool {
        // Half the area of a turned box.
        let size = |v: &[f64]| v[12] * v[13] + v[13] * v[14] + v[12] * v[14];
        match self {
            Expected::Same => mine == occt,
            Expected::Holds => (0..3).all(|k| mine[2 * k] <= occt[2 * k] + 1e-12 && mine[2 * k + 1] >= occt[2 * k + 1] - 1e-12),
            Expected::AsLarge => (size(mine) - size(occt)).abs() <= 0.05 * size(occt),
            Expected::NotSmaller => size(mine) >= 0.95 * size(occt),
        }
    }
}

/// Whether a turned box holds the corners of the shape.
fn holds_corners(s: &Shape, b: &[f64]) -> bool {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Vertex, &mut m);
    (1..=m.extent()).all(|i| {
        let p = bt::pnt(&Vertex::from_shape_unchecked(m.find_key(i).clone()));
        let d = [p.x() - b[0], p.y() - b[1], p.z() - b[2]];
        (0..3).all(|k| (0..3).map(|c| d[c] * b[3 + 3 * k + c]).sum::<f64>().abs() <= b[12 + k] + 1e-6)
    })
}

fn run(name: &str) {
    let mut by_kind: BTreeMap<String, Agreement> = BTreeMap::new();
    let mut bad = Vec::new();
    let (mut boxes, mut departs) = (0, 0);
    for c in golden(name) {
        let id = c["name"].as_str().unwrap();
        let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).expect("read .brep").shape;
        lay_mesh(&s, &c);
        let Some(all) = c.get("boxes") else { continue };
        for row in all.as_array().unwrap() {
            let what = row[0].as_str().unwrap();
            boxes += 1;
            match (measure(&s, what), row[1].is_string()) {
                (Ok(mine), false) => {
                    let occt = fs(&row[1]);
                    let expected = Expected::of(id, what);
                    if !expected.is_met(&mine, &occt) {
                        bad.push(format!("{id}, {what}: {mine:?}, OCCT {occt:?}"));
                    }
                    if what.starts_with("obb") && !holds_corners(&s, &mine) {
                        bad.push(format!("{id}, {what}: a corner of the shape is outside {mine:?}"));
                    }
                    if expected == Expected::Same {
                        by_kind.entry(what.to_string()).or_default().check_all(&format!("{id}, {what}"), &mine, &occt);
                    } else {
                        departs += 1;
                    }
                }
                (Err(_), true) => {}
                (mine, _) => bad.push(format!("{id}, {what}: {mine:?}, OCCT {}", row[1])),
            }
        }
    }
    for (what, a) in &by_kind {
        eprintln!("{what}: {} of {} numbers the same, worst {} ulps, {:.2e}", a.exact, a.compared, a.max_ulps, a.max_abs);
    }
    eprintln!("{name}: {boxes} boxes, {departs} of them on faces the port boxes otherwise, {} wrong", bad.len());
    bad.iter().take(40).for_each(|b| eprintln!("  {b}"));
    assert!(boxes > 0 && bad.is_empty());
}

#[test]
fn few() {
    run("brepbnd_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all() {
    run("brepbnd");
}
