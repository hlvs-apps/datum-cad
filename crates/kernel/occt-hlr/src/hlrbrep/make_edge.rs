// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep`: a part of an edge as an edge of the drawing.

use super::curve::HlrCurve;
use crate::{Error, Result};
use occt_brepbuilder::MakeVertex;
use occt_brepbuilder2::make_edge2d::MakeEdge2d;
use occt_geom::geom2d::{BSplineCurve2d, BezierCurve2d, Circle2d, Curve2d, Ellipse2d, Line2d};
use occt_geom::{Curve, CurveType, GeomCurve};
use occt_gp::precision;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::Orientation;
use occt_topo::{top_exp, Builder, Edge, Vertex};
use std::sync::Arc;

/// MakeEdge(ec, U1, U2): the part in the plane, with a 2D curve only. None when BRepLib_MakeEdge2d refuses the part of
/// a spline or of a polygon; of a conic OCCT takes the edge without a question, and throws.
pub fn make_edge(ec: &HlrCurve, u1: f64, u2: f64) -> Result<Option<Edge>> {
    let sta = ec.parameter_2d(u1);
    let end = ec.parameter_2d(u2);
    let (c, conic) = match ec.get_type() {
        CurveType::Line => (Curve2d::Line(Line2d::new(*ec.line()?.position())), true),
        CurveType::Circle => (Curve2d::Circle(Circle2d::from_circ2d(&ec.circle()?)), true),
        CurveType::Ellipse => (Curve2d::Ellipse(Ellipse2d::from_elips2d(&ec.ellipse()?)), true),
        CurveType::BezierCurve => {
            let (poles, weights) = ec.poles_and_weights()?;
            let b = match weights {
                Some(w) => BezierCurve2d::new_rational(poles, &w)?,
                None => BezierCurve2d::new(poles)?,
            };
            (Curve2d::Bezier(b), false)
        }
        CurveType::BSplineCurve => (Curve2d::BSpline(bspline(ec, sta, end)?), false),
        _ => (Curve2d::BSpline(polygon(ec, u1, u2)?), false),
    };
    let mk = MakeEdge2d::curve_params(&Arc::new(c), sta, end)?;
    if conic && mk.edge.is_none() {
        return Err(Error::NotDone("BRepLib_MakeEdge2d"));
    }
    Ok(mk.edge)
}

fn bspline(ec: &HlrCurve, sta: f64, end: f64) -> Result<BSplineCurve2d> {
    let ga_closed = ec.curve().geom_curve().is_closed()?;
    let (c, _, _) = brep_tool::curve_transformed(ec.curve().edge())?;
    let mut c = c.ok_or(Error::NoSuchObject("HLRBRep::MakeEdge: a 3D curve"))?;
    if let Curve::Trimmed(t) = c.as_ref() {
        c = t.basis_curve().clone();
    }
    let Curve::BSpline(c) = c.as_ref() else {
        return Err(Error::NoSuchObject("HLRBRep::MakeEdge: a Geom_BSplineCurve"));
    };
    let (b, poles, weights) = if c.is_periodic() && !ga_closed {
        let mut c = c.clone();
        c.segment(sta, end, precision::p_confusion())?;
        let (p, w) = ec.bspline_poles_and_weights(&c);
        (c, p, w)
    } else {
        let (p, w) = ec.poles_and_weights()?;
        (ec.curve().bspline()?, p, w)
    };
    let (knots, mults) = (b.knots().to_vec(), b.multiplicities().to_vec());
    Ok(match weights {
        Some(w) => BSplineCurve2d::new_rational(poles, w, knots, mults, b.degree(), b.is_periodic())?,
        None => BSplineCurve2d::new(poles, knots, mults, b.degree(), b.is_periodic())?,
    })
}

/// A curve of no kind the plane knows is drawn as 14 segments.
fn polygon(ec: &HlrCurve, u1: f64, u2: f64) -> Result<BSplineCurve2d> {
    const NB_PNT: usize = 15;
    let step = (u2 - u1) / (NB_PNT - 1) as f64;
    let mut par3d = u1;
    let (mut poles, mut knots) = (Vec::with_capacity(NB_PNT), Vec::with_capacity(NB_PNT));
    for _ in 1..NB_PNT {
        poles.push(ec.value_2d(par3d)?);
        knots.push(par3d);
        par3d += step;
    }
    poles.push(ec.value_2d(u2)?);
    knots.push(u2);
    let mut mults = vec![1; NB_PNT];
    mults[0] = 2;
    mults[NB_PNT - 1] = 2;
    Ok(BSplineCurve2d::new(poles, knots, mults, 1, false)?)
}

/// MakeEdge3d(ec, U1, U2): the part in space, on the curves of the edge itself.
pub fn make_edge_3d(ec: &HlrCurve, u1: f64, u2: f64) -> Result<Edge> {
    let c = ec.curve();
    let edge = Edge::from_shape_unchecked(c.edge().empty_copied().oriented(Orientation::Forward).into_shape());
    Builder.range(&edge, u1, u2, false)?;
    let (v1, v2) = top_exp::vertices(c.edge(), false);
    let at = |end: f64, v: Vertex, u: f64| -> Result<Vertex> {
        Ok(if (end - u).abs() <= precision::p_confusion() { v } else { MakeVertex::new(&c.d0(u)?) })
    };
    for (v, o) in [
        (at(c.first_parameter(), v1, u1)?, Orientation::Forward),
        (at(c.last_parameter(), v2, u2)?, Orientation::Reversed),
    ] {
        Builder.add(&edge, &v.oriented(o))?;
    }
    Ok(edge)
}

/// PolyHLRAngleAndDeflection(InAngl): the angle and the deflection of the mesh for HLRBRep_PolyAlgo.
pub fn poly_hlr_angle_and_deflection(in_angl: f64) -> (f64, f64) {
    use std::f64::consts::PI;
    let (min, lim, max) = (1.0 * PI / 180.0, 5.0 * PI / 180.0, 35.0 * PI / 180.0);
    let a = in_angl.max(min).min(max);
    let a = lim + ((a - min) * (max - lim) * (max - lim) / (max - min)).sqrt();
    (a, a * a * 0.5)
}
