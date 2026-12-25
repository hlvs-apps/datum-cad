// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Flat outlines on the xy plane, and the sheet of issue 162.

use super::{origin, placed};
use crate::Outcome;
use occt_approx::interpolate::GeomApiInterpolate;
use occt_brepbuilder::{MakeEdge, MakeFace, MakePolygon, MakeWire};
use occt_geom::{BSplineSurface, Curve, HCurve, HSurface, Plane, Surface};
use occt_gp::{Ax2, Ax3, Circ, Dir, Elips, Pnt, Trsf, Vec3};
use occt_topo::{Edge, Shape, Wire};
use std::f64::consts::PI;
use std::sync::Arc;

/// A frame at `p` with z upwards.
pub fn level(p: Pnt) -> Outcome<Ax2> {
    Ok(Ax2::new(p, Dir::new(0.0, 0.0, 1.0)?, Dir::new(1.0, 0.0, 0.0)?)?)
}

pub fn wire(edges: &[Edge]) -> Outcome<Wire> {
    Ok(MakeWire::from_edges(edges)?.wire()?.clone())
}

pub fn face(w: &Wire) -> Outcome<Shape> {
    let plane: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::from_ax2(&level(origin())?))));
    Ok(MakeFace::surface_wire(&plane, w, true)?.face_result()?.clone().into_shape())
}

/// Turned from the xy plane onto the xz plane.
pub fn stood_up(s: &Shape) -> Outcome<Shape> {
    let from = Ax3::from_ax2(&level(origin())?);
    let to = Ax3::from_ax2(&Ax2::new(origin(), Dir::new(0.0, -1.0, 0.0)?, Dir::new(1.0, 0.0, 0.0)?)?);
    let mut t = Trsf::translation(&Vec3::new(0.0, 0.0, 0.0));
    t.set_displacement(&from, &to);
    placed(s, &t)
}

/// An ellipse with the half axes `a` (x) and `b` (y).
pub fn ellipse(a: f64, b: f64) -> Outcome<Shape> {
    let long = if a >= b { Dir::new(1.0, 0.0, 0.0)? } else { Dir::new(0.0, 1.0, 0.0)? };
    let frame = Ax2::new(origin(), Dir::new(0.0, 0.0, 1.0)?, long)?;
    let curve = MakeEdge::ellipse(&Elips::new(frame, a.max(b), a.min(b))?);
    let start = if a >= b { 0.0 } else { -PI / 2.0 };
    face(&wire(&[MakeEdge::curve_params(&curve, start, start + 2.0 * PI)?.edge()?.clone()])?)
}

/// A circle of radius `r` about (x, 0), made of two arcs.
pub fn two_arcs(x: f64, r: f64) -> Outcome<Shape> {
    let circle = MakeEdge::circle(&Circ::new(level(Pnt::new(x, 0.0, 0.0))?, r)?);
    let (p, q) = (Pnt::new(x + r, 0.0, 0.0), Pnt::new(x - r, 0.0, 0.0));
    face(&wire(&[
        MakeEdge::curve_points(&circle, &p, &q)?.edge()?.clone(),
        MakeEdge::curve_points(&circle, &q, &p)?.edge()?.clone(),
    ])?)
}

/// A regular polygon with a corner at the top; `inner` is the distance from the middle to a side.
pub fn polygon(n: usize, inner: f64) -> Outcome<Shape> {
    let r = inner / (PI / n as f64).cos();
    let corner = |i: usize| {
        let w = PI / 2.0 + 2.0 * PI * i as f64 / n as f64;
        Pnt::new(r * w.cos(), r * w.sin(), 0.0)
    };
    let corners: Vec<Pnt> = (0..n).map(corner).collect();
    face(&MakePolygon::from_points(&corners, true)?.wire()?.clone())
}

/// A closed smooth line through the points x, y, x, y, ..., with an edge for each piece.
pub fn spline(xy: &[f64]) -> Outcome<Shape> {
    let points: Vec<Pnt> = xy.chunks_exact(2).map(|p| Pnt::new(p[0], p[1], 0.0)).collect();
    let mut through = GeomApiInterpolate::new(&points, true, 1e-7)?;
    through.perform()?;
    let curve = through.curve()?;
    let knots = curve.knots().to_vec();
    let pieces = curve.first_u_knot_index()..curve.last_u_knot_index();
    let curve: HCurve = Arc::new(Curve::BSpline(curve));
    let mut edges = vec![];
    for i in pieces {
        let i = i as usize;
        edges.push(MakeEdge::curve_params(&curve, knots[i - 1], knots[i])?.edge()?.clone());
    }
    face(&wire(&edges)?)
}

/// The sheet of issue 162: degree 5, 300 poles in a row, pole 80 raised by 2 mm, 10 mm wide.
pub fn strip_of_issue_162() -> Outcome<Shape> {
    let (degree, n) = (5usize, 300usize);
    let spans = n - degree;
    let pole = |i: usize, z: f64| Pnt::new(60.0 * i as f64 / (n - 1) as f64, if i == 79 { 2.0 } else { 0.0 }, z);
    let poles: Vec<Pnt> = (0..n).flat_map(|i| [pole(i, 0.0), pole(i, 10.0)]).collect();
    let knots: Vec<f64> = (0..=spans).map(|i| i as f64 / spans as f64).collect();
    let mut multiplicities = vec![1; spans + 1];
    multiplicities[0] = degree as i32 + 1;
    multiplicities[spans] = degree as i32 + 1;
    let s = BSplineSurface::new(&poles, 2, &knots, &[0.0, 1.0], &multiplicities, &[2, 2], degree as i32, 1, false, false)?;
    let s: HSurface = Arc::new(Surface::BSpline(s));
    Ok(MakeFace::surface(&s, 1e-7)?.face_result()?.clone().into_shape())
}
