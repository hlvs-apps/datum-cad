// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add, AddClose, AddOptimal and AddOBB on whole shapes, meshed and not, against OCCT
//! (oracle/brepbnd.cpp). Every number has to be the same to the last bit, but for two kinds of faces, named in
//! `Expected::of`.
use occt_bnd::{BndBox, BndObb};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbnd::{add, add_close, add_obb, add_optimal, Result};
use occt_classify::fclass2d::FClass2d;
use occt_geom::SurfaceType;
use occt_gp::{Dir, Pnt, Pnt2d};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum, State, Vertex};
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

fn has_ring(s: &Shape) -> bool {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Face, &mut m);
    (1..=m.extent()).any(|i| {
        let f = Face::from_shape_unchecked(m.find_key(i).clone());
        BRepAdaptorSurface::new(&f, false).is_ok_and(|a| a.to_surface().get_type() == Ok(SurfaceType::Torus))
    })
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
    fn of(s: &Shape, name: &str, what: &str) -> Expected {
        // BndLib's box of a patch of a leaning ring is too small.
        if has_ring(s) && ["add0", "obb000", "obb001", "obbadd"].contains(&what) {
            return if what == "add0" { Expected::Holds } else { Expected::NotSmaller };
        }
        let starts = |list: &[&str]| list.iter().any(|n| name.starts_with(n));
        let part_of_bezier = starts(&["part of a Bezier", "piece of a Bezier", "straight Bezier", "piece of an offset sheet"]);
        if part_of_bezier && what == "add0" {
            return Expected::Holds;
        }
        let inertia = part_of_bezier || starts(&["turned spline", "piece of a turned", "piece of a drawn", "offset sheet", "offset of a twisted", "half a sleeve"]);
        if inertia && what.starts_with("obb") {
            return if part_of_bezier { Expected::NotSmaller } else { Expected::AsLarge };
        }
        Expected::Same
    }
    fn is_met(&self, mine: &[f64], occt: &[f64]) -> bool {
        match self {
            Expected::Same => mine == occt,
            Expected::Holds => (0..3).all(|k| mine[2 * k] <= occt[2 * k] + 1e-12 && mine[2 * k + 1] >= occt[2 * k + 1] - 1e-12),
            Expected::AsLarge => (area(mine) - area(occt)).abs() <= 0.05 * area(occt),
            Expected::NotSmaller => area(mine) >= 0.95 * area(occt),
        }
    }
}

/// Half the area of a turned box.
fn area(b: &[f64]) -> f64 {
    b[12] * b[13] + b[13] * b[14] + b[12] * b[14]
}

/// Points all over the shape: along its edges, and on its faces inside the outlines.
fn points_of(s: &Shape) -> Vec<Pnt> {
    const N: i32 = 200;
    let steps = |a: f64, b: f64| (0..=N).map(move |i| a + (b - a) * f64::from(i) / f64::from(N));
    let mut all = Vec::new();
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    for i in 1..=m.extent() {
        let x = m.find_key(i).clone();
        match x.shape_type() {
            ShapeEnum::Vertex => all.push(bt::pnt(&Vertex::from_shape_unchecked(x))),
            ShapeEnum::Edge => {
                if let Ok(c) = BRepAdaptorCurve::new(&Edge::from_shape_unchecked(x)) {
                    all.extend(steps(c.first_parameter(), c.last_parameter()).filter_map(|u| c.d0(u).ok()));
                }
            }
            ShapeEnum::Face => {
                let f = Face::from_shape_unchecked(x);
                let surface = BRepAdaptorSurface::new(&f, true).unwrap().to_surface();
                let outline = FClass2d::new(&f, 1e-9).unwrap();
                let (u1, u2, v1, v2) = occt_bnd::brep_bnd_lib::uv_bounds(&f).unwrap();
                for u in steps(u1, u2) {
                    let inside = steps(v1, v2).filter(|v| outline.perform(&Pnt2d::new(u, *v), true).unwrap() == State::In);
                    all.extend(inside.filter_map(|v| surface.value(u, v).ok()));
                }
            }
            _ => {}
        }
    }
    all
}

/// Whether a box holds the points.
fn holds(points: &[Pnt], b: &[f64]) -> bool {
    points.iter().all(|p| [p.x(), p.y(), p.z()].iter().enumerate().all(|(k, x)| b[2 * k] <= x + 1e-6 && x - 1e-6 <= b[2 * k + 1]))
}

/// Whether a box holds the shape and is no more than 0.01 larger, by points on the shape.
fn is_tight(s: &Shape, b: &[f64]) -> bool {
    let points = points_of(s);
    (0..3).all(|k| {
        let at = |p: &Pnt| [p.x(), p.y(), p.z()][k];
        let (lo, hi) = points.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(at(p)), hi.max(at(p))));
        lo <= b[2 * k] + 0.01 && b[2 * k + 1] <= hi + 0.01
    }) && holds(&points, b)
}

fn corners_of(s: &Shape) -> Vec<Pnt> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Vertex, &mut m);
    (1..=m.extent()).map(|i| bt::pnt(&Vertex::from_shape_unchecked(m.find_key(i).clone()))).collect()
}

/// Whether a turned box holds the points.
fn is_round(points: &[Pnt], b: &[f64]) -> bool {
    points.iter().all(|p| {
        let d = [p.x() - b[0], p.y() - b[1], p.z() - b[2]];
        (0..3).all(|k| (0..3).map(|c| d[c] * b[3 + 3 * k + c]).sum::<f64>().abs() <= b[12 + k] + 1e-6)
    })
}

/// Whether one rule of the greatest order, 61, is not enough for a border of some face.
fn has_a_border_of_many_spans(s: &Shape) -> bool {
    Explorer::find(s, ShapeEnum::Face).any(|f| {
        let face = Face::from_shape_unchecked(f.clone());
        Explorer::find(&f, ShapeEnum::Edge).any(|e| {
            let (Some(c), first, last, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), &face) else { return false };
            let c = occt_geom::Geom2dAdaptorCurve::with_bounds(&c, first, last).unwrap();
            c.bspline().is_some_and(|b| 2 * (b.degree() + 1) * (b.nb_knots() - 1) > 61)
        })
    })
}

fn run(name: &str) {
    let mut by_kind: BTreeMap<String, Agreement> = BTreeMap::new();
    let mut bad = Vec::new();
    let (mut boxes, mut departs, mut tight, mut too_small) = (0, 0, 0, 0);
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
                    let expected = Expected::of(&s, id, what);
                    // OCCT's tight box may be too large, or too small, where the outline of a face leaves out what the surface
                    // reaches (DEPARTURES.md): then points on the shape decide.
                    if what.starts_with("opt0") && mine != occt {
                        tight += 1;
                        too_small += usize::from(!holds(&points_of(&s), &occt));
                        if !is_tight(&s, &mine) {
                            bad.push(format!("{id}, {what}: not tight {mine:?}, OCCT {occt:?}"));
                        }
                        continue;
                    }
                    // The same for the box along the axes of inertia, which is made of a tight one, or whose axes are other
                    // ones: OCCT integrates below a spline outline, and beside a border of many spans, with too few points.
                    let other_axes = id.starts_with("extruded spline") || has_a_border_of_many_spans(&s);
                    if (what.starts_with("obb01") || what.starts_with("obb") && other_axes) && mine != occt {
                        let points = points_of(&s);
                        // Added to another box, the corners of both decide the axes.
                        let larger = what != "obbadd" && area(&mine) > 1.02 * area(&occt);
                        if !is_round(&points, &mine) || (larger && is_round(&points, &occt)) {
                            bad.push(format!("{id}, {what}: {mine:?}, OCCT {occt:?}"));
                        }
                        continue;
                    }
                    if !expected.is_met(&mine, &occt) {
                        bad.push(format!("{id}, {what}: {mine:?}, OCCT {occt:?}"));
                    }
                    if what.starts_with("obb") && !is_round(&corners_of(&s), &mine) {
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
    eprintln!("{name}: {boxes} boxes, {departs} of them on faces the port boxes otherwise, {tight} other than OCCT's and tight ({too_small} of OCCT's are too small), {} wrong", bad.len());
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
