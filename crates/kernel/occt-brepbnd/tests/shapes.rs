// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add, AddClose, AddOptimal and AddOBB on whole shapes, meshed and not, against OCCT
//! (oracle/brepbnd.cpp). Every number has to be the same to the last bit.
use occt_bnd::{BndBox, BndObb};
use occt_brepbnd::{add, add_close, add_obb, add_optimal, Result};
use occt_gp::{Dir, Pnt};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::{top_exp, Builder, Edge, Face, IndexedMapOfShape, Location, Shape};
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
        Builder.update_edge_polygon3d(&e, Some(Arc::new(polygon)), &at.inverted().multiplied(&at)).unwrap();
    }
    for p in rows("on_mesh") {
        let (mesh, at) = bt::triangulation(&face(&p[1]));
        let nodes = fs(&p[3]).iter().map(|n| *n as usize).collect();
        let polygon = PolygonOnTriangulation { nodes, deflection: f(&p[2]), ..Default::default() };
        Builder.update_edge_polygon_on_triangulation(&edge(&p[0]), Some(Arc::new(polygon)), mesh.as_ref(), &at).unwrap();
    }
    let _ = Location::default();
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

fn run(name: &str) {
    let mut by_kind: BTreeMap<String, Agreement> = BTreeMap::new();
    let mut bad = Vec::new();
    let mut boxes = 0;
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
                    let mut a = Agreement::default();
                    a.check_all(&format!("{id}, {what}"), &mine, &occt);
                    if a.max_ulps > 0 {
                        bad.push(format!("{id}, {what}: {} {:.2e}", a.worst, a.max_abs));
                    }
                    by_kind.entry(what.to_string()).or_default().check_all(&format!("{id}, {what}"), &mine, &occt);
                }
                (Err(_), true) => {}
                (mine, _) => bad.push(format!("{id}, {what}: {mine:?}, OCCT {}", row[1])),
            }
        }
    }
    for (what, a) in &by_kind {
        eprintln!("{what}: {} of {} numbers the same, worst {} ulps, {:.2e}", a.exact, a.compared, a.max_ulps, a.max_abs);
    }
    eprintln!("{name}: {boxes} boxes, {} different", bad.len());
    bad.iter().take(80).for_each(|b| eprintln!("  {b}"));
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
