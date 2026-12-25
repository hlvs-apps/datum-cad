// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Rounded and bevelled edges.

use super::distinct;
use crate::Outcome;
use occt_fillet::{MakeChamfer, MakeFillet};
use occt_topo::brep::tool;
use occt_topo::{top_exp, Edge, Face, Shape, ShapeEnum};

fn edges(s: &Shape, chosen: impl Fn(&Edge) -> bool) -> Outcome<Vec<Edge>> {
    let all = distinct(s, ShapeEnum::Edge);
    let mut edges = vec![];
    for i in 1..=all.extent() {
        let e = Edge::try_from(all.find_key(i).clone())?;
        if chosen(&e) {
            edges.push(e);
        }
    }
    Ok(edges)
}

/// Whether an edge runs along z.
pub fn is_upright(e: &Edge) -> bool {
    let p = tool::pnt(&top_exp::first_vertex(e, false));
    let q = tool::pnt(&top_exp::last_vertex(e, false));
    (p.x() - q.x()).hypot(p.y() - q.y()) <= 1e-6 && (p.z() - q.z()).abs() >= 1e-6
}

pub fn fillet(s: &Shape, r: f64, chosen: impl Fn(&Edge) -> bool) -> Outcome<Shape> {
    let mut m = MakeFillet::new(s.clone());
    for e in edges(s, chosen)? {
        m.add_radius(r, &e);
    }
    m.build();
    if !m.is_done() {
        return Err("fillet: not done".into());
    }
    Ok(m.shape()?.clone())
}

pub fn chamfer(s: &Shape, size: f64, chosen: impl Fn(&Edge) -> bool) -> Outcome<Shape> {
    let mut m = MakeChamfer::new(s.clone());
    for e in edges(s, chosen)? {
        m.add_sym(size, &e);
    }
    m.build();
    if !m.is_done() {
        return Err("chamfer: not done".into());
    }
    Ok(m.shape()?.clone())
}

/// The face with every corner rounded.
pub fn rounded_outline(face: &Shape, radius: f64) -> Outcome<Shape> {
    let face = Face::try_from(face.clone())?;
    let mut rounded = occt_fillet2d::MakeFillet2d::new(&face)?;
    let corners = distinct(face.as_shape(), ShapeEnum::Vertex);
    for corner in corners.iter() {
        rounded.add_fillet(&occt_topo::topods::vertex(corner)?, radius)?;
    }
    Ok(rounded.shape()?.as_shape().clone())
}
