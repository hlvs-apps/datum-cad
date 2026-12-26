// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepAlgo::ConvertWire and BRepAlgo::ConvertFace: wires on a face made of arcs and segments only.

use occt_brepadaptor::{BRepAdaptorCurve2d, WireExplorer};
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::{MakeEdge, MakeFace};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, TrimmedCurve2d};
use occt_geom::GeomSurface;
use occt_gp::{precision, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Builder, Edge, Explorer, Face, Orientation, ShapeEnum, Vertex, Wire};
use std::sync::Arc;

use crate::arcs_segments::ApproxArcsSegments;
use crate::{Error, Result};

const MINIMAL_TOLERANCE: f64 = 0.0001;

/// OrientedCurve: a curve and whether the wire runs through it backwards.
struct OrientedCurve {
    curve: TrimmedCurve2d,
    is_reverse: bool,
}

impl OrientedCurve {
    fn point(&self, is_end: bool) -> Result<Pnt2d> {
        let u = if is_end == self.is_reverse { self.curve.first_parameter() } else { self.curve.last_parameter() };
        Ok(self.curve.d0(u)?)
    }
}

fn middle(a: &Pnt2d, b: &Pnt2d) -> Pnt2d {
    Pnt2d::from_xy((a.xy() + b.xy()) * 0.5)
}

/// BRepAlgo::ConvertWire: a wire of arcs and segments along the pcurves of `wire`. A null wire when nothing came out.
pub fn convert_wire(wire: &Wire, angle_tol: f64, face: &Face) -> Result<Wire> {
    let conf = precision::confusion();
    // BRep_Tool::Surface(F): the surface in the place of the face.
    let surf = bt::surface_transformed(face)?.ok_or(Error::NullObject("BRepAlgo::ConvertWire"))?;
    let mut max_tol: f64 = 0.0;
    let mut curves: Vec<OrientedCurve> = Vec::new();

    let mut exp = WireExplorer::with_face(wire, face)?;
    while exp.more() {
        occt_parallel::tick();
        let edge = exp.current().clone();
        let c = BRepAdaptorCurve2d::new(&edge, face)?;
        let tol = bt::tolerance_edge(&edge).max(MINIMAL_TOLERANCE);
        max_tol = max_tol.max(tol);
        let algo = ApproxArcsSegments::new(c.adaptor(), tol, angle_tol)?;
        let of = |c: &TrimmedCurve2d, is_reverse| OrientedCurve { curve: c.clone(), is_reverse };
        if edge.orientation() == Orientation::Reversed {
            curves.extend(algo.result().iter().rev().flatten().map(|c| of(c, true)));
        } else {
            curves.extend(algo.result().iter().flatten().map(|c| of(c, false)));
        }
        exp.next()?;
    }

    let (Some(first), Some(last)) = (curves.first(), curves.last()) else { return Ok(Wire::default()) };
    let start = first.point(false)?;
    let vertex = |p: &Pnt2d, tol: f64| -> Result<Vertex> { Ok(Builder.make_vertex(&surf.d0(p.x(), p.y())?, tol)) };

    let end = last.point(true)?;
    let dist = start.distance(&end);
    let first_vertex = if dist > max_tol + conf {
        vertex(&start, conf)?
    } else {
        vertex(&middle(&start, &end), 0.5 * dist + conf)?
    };

    let mut mk_wire = MakeWire::new();
    let mut v = first_vertex.clone();
    for (i, c) in curves.iter().enumerate() {
        let p = c.point(true)?;
        let next = match curves.get(i + 1) {
            None if p.distance(&start) > max_tol + conf => vertex(&p, conf)?,
            None => first_vertex.clone(),
            Some(n) => {
                let q = n.point(false)?;
                vertex(&middle(&p, &q), 0.5 * p.distance(&q) + conf)?
            }
        };
        let hc = Arc::new(Curve2d::Trimmed(c.curve.clone()));
        let (f, l) = (c.curve.first_parameter(), c.curve.last_parameter());
        let edge: Edge = if c.is_reverse {
            let mut e = MakeEdge::pcurve_vertices_params(&hc, &surf, &next, &v, f, l)?.edge()?.clone();
            e.set_orientation(Orientation::Reversed);
            e
        } else {
            MakeEdge::pcurve_vertices_params(&hc, &surf, &v, &next, f, l)?.edge()?.clone()
        };
        v = next;
        mk_wire.add_edge(&edge)?;
    }
    if mk_wire.is_done() {
        Ok(mk_wire.wire()?.clone())
    } else {
        Ok(Wire::default())
    }
}

/// BRepAlgo::ConvertFace: the surface of the face with all its wires converted. A null face when that fails.
pub fn convert_face(face: &Face, angle_tol: f64) -> Result<Face> {
    let surf = bt::surface_transformed(face)?.ok_or(Error::NullObject("BRepAlgo::ConvertFace"))?;
    let mut mk_face = MakeFace::surface(&surf, precision::confusion())?;
    for w in Explorer::find(face.as_shape(), ShapeEnum::Wire) {
        mk_face.add(&convert_wire(&topods::wire(&w)?, angle_tol, face)?)?;
    }
    if mk_face.is_done() {
        Ok(mk_face.face_result()?.clone())
    } else {
        Ok(Face::default())
    }
}
