// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAlgo_AlgoContainer: what the translators of other formats need of the healing tools. The functions that only
//! hand on to a tool are named here for them; ShapeAlgo_ToolContainer makes a ShapeFixShape and a ShapeFixEdgeProjAux,
//! which have constructors of their own.

use std::sync::Arc;

use occt_approx::app_par_curves::MultiBSpCurve;
use occt_approx::bspl_compute_line::ParametrizationType;
use occt_brepbuilder::MakeEdge;
use occt_geom::geom2d::BSplineCurve2d;
use occt_geom::{BSplineCurve, BSplineSurface, Shape as Continuity};
use occt_geomint::WLApprox;
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::{LineOn2S, PntOn2S};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisWire;
use occt_shapeanalysis::shape_construct::convert_surface_to_bspline as shape_construct_surface;
use occt_shapeanalysis::shape_custom::surface_to_periodic;
use occt_shapefix::ShapeFixWire;
use occt_shapeupgrade::{ContinuityOptions, ShapeDivide};

use crate::{Error, Result};

pub use occt_shapeanalysis::shape_analysis::{get_face_uv_bounds, outer_wire};
pub use occt_shapeanalysis::shape_construct::convert_curve_to_bspline;
pub use occt_shapeupgrade::{c0_bspline_to_sequence_of_c1_bspline_curve_2d, c0_bspline_to_sequence_of_c1_bspline_curve_3d};

/// What ConnectNextWire did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Connection {
    pub done: bool,
    pub distance: f64,
    /// The wire that was there, or the one that was added, had to be turned.
    pub reversed: bool,
    pub next_reversed: bool,
}

/// ConnectNextWire: adds a wire at the end of the one that is analysed, each turned when that brings their ends together.
pub fn connect_next_wire(saw: &mut ShapeAnalysisWire, next: &mut WireData, maxtol: f64) -> Result<Connection> {
    let mut r = Connection { done: true, ..Connection::default() };
    if next.nb_edges() == 0 {
        return Ok(r);
    }
    let is_empty = saw.wire_data().is_none_or(|w| w.nb_edges() == 0);
    if !is_empty {
        let (_, tail_head, tail_tail, head_tail, head_head) = saw.check_shape_connect(&next.wire(), maxtol)?;
        let has = |s| saw.last_check_status(s);
        let precision = saw.precision();
        r.distance = tail_head;
        if tail_head > precision && tail_tail > precision && (has(Status::Done4) || has(Status::Done3)) {
            r.distance = head_head;
            r.reversed = true;
            if has(Status::Done3) {
                r.next_reversed = true;
                r.distance = head_tail;
            }
        } else if !has(Status::Fail) && !has(Status::Done5) {
            r.next_reversed = true;
            r.distance = tail_tail;
        }
        r.done = !has(Status::Fail);
    }
    if r.next_reversed {
        next.reverse();
    }
    if let Some(w) = saw.wire_data_mut() {
        if r.reversed {
            w.reverse();
        }
        if r.done {
            w.add_wire_data(next, 0);
        }
    }
    Ok(r)
}

/// The poles of a polyline between points that lie on one another, as ranges with the number of the first knot. What
/// comes behind the last such pair is lost, as in OCCT; without any there are no ranges.
fn pieces(nb: usize, coincide: impl Fn(usize) -> bool) -> Vec<(std::ops::Range<usize>, usize)> {
    let mut found = vec![];
    let (mut length, mut pole, mut knot) = (1, 0, 0);
    for i in 0..nb.saturating_sub(1) {
        if !coincide(i) {
            length += 1;
        } else if length == 1 {
            pole += 1;
        } else {
            found.push((pole..pole + length, knot));
            pole += length;
            knot = i + 1;
            length = 1;
        }
    }
    found
}

fn end_mults(mults: &[i32]) -> Vec<i32> {
    let mut m = mults.to_vec();
    let n = m.len() - 1;
    (m[0], m[n]) = (2, 2);
    m
}

/// A smooth spline along points: the approximation of an intersection line that has no surfaces.
fn approximate(points: Vec<PntOn2S>, tol: f64, in_space: bool) -> Result<Option<MultiBSpCurve>> {
    let nb = points.len() as i32;
    let mut line = LineOn2S::new();
    points.iter().for_each(|p| line.add(p));
    let line = WLine::new(line, false, LineTrans::Undecided);
    let mut approx = WLApprox::new();
    approx.set_parameters(tol, tol, 4, 8, 0, 30, true, ParametrizationType::ChordLength);
    approx.perform_line(&line, in_space, !in_space, false, 1, nb).map_err(|_| Error::InvalidInput("ShapeAlgo_AlgoContainer::ApproxBSplineCurve"))?;
    Ok((approx.is_done() && approx.nb_multi_curves() == 1).then(|| approx.value(1).clone()))
}

/// ApproxBSplineCurve: smooth curves for a polyline, one for each part between coinciding poles. Another spline comes
/// back as it is.
pub fn approx_bspline_curve(b: &BSplineCurve) -> Result<Vec<HCurve>> {
    if b.degree() != 1 {
        return Ok(vec![Arc::new(Curve::BSpline(b.clone()))]);
    }
    let (poles, weights) = (b.poles(), b.weights());
    let mut parts = vec![];
    for (r, k) in pieces(poles.len(), |i| poles[i].is_equal(&poles[i + 1], CONFUSION)) {
        let knots = b.knots()[k..k + r.len()].to_vec();
        parts.push(BSplineCurve::new_rational(poles[r.clone()].to_vec(), weights[r.clone()].to_vec(), knots, end_mults(&b.multiplicities()[k..k + r.len()]), 1, false, true)?);
    }
    if parts.is_empty() {
        parts.push(b.clone());
    }
    let smooth = |c: BSplineCurve| -> Result<HCurve> {
        let points = c.poles().iter().map(|p| PntOn2S { pt: *p, u1: 0., v1: 0., u2: 1., v2: 1. }).collect::<Vec<_>>();
        let found = if points.len() > 2 { approximate(points, precision::approximation(), true)? } else { None };
        let c = match found {
            Some(m) => {
                let poles = m.curve.curve3(1).into_iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
                BSplineCurve::new(poles, m.knots().to_vec(), m.multiplicities().to_vec(), m.degree(), false)?
            }
            None => c,
        };
        Ok(Arc::new(Curve::BSpline(c)))
    };
    parts.into_iter().map(smooth).collect()
}

/// ApproxBSplineCurve in the plane of the parameters. Parts of up to ten poles stay polylines.
pub fn approx_bspline_curve_2d(b: &BSplineCurve2d) -> Result<Vec<HCurve2d>> {
    if b.degree() != 1 {
        return Ok(vec![Arc::new(Curve2d::BSpline(b.clone()))]);
    }
    let (poles, weights) = (b.poles(), b.weights());
    let mut parts = vec![];
    for (r, k) in pieces(poles.len(), |i| poles[i].is_equal(&poles[i + 1], P_CONFUSION)) {
        let knots = b.knots()[k..k + r.len()].to_vec();
        parts.push(BSplineCurve2d::new_rational(poles[r.clone()].to_vec(), weights[r.clone()].to_vec(), knots, end_mults(&b.multiplicities()[k..k + r.len()]), 1, false)?);
    }
    if parts.is_empty() {
        parts.push(b.clone());
    }
    let smooth = |c: BSplineCurve2d| -> Result<HCurve2d> {
        let points = c.poles().iter().map(|p| PntOn2S { pt: Pnt::new(0., 0., 0.), u1: p.x(), v1: p.y(), u2: 1., v2: 1. }).collect::<Vec<_>>();
        let found = if points.len() > 10 { approximate(points, precision::p_approximation(), false)? } else { None };
        let c = match found {
            Some(m) => {
                let poles = m.curve.curve2(1).into_iter().map(|p| Pnt2d::new(p[0], p[1])).collect();
                BSplineCurve2d::new(poles, m.knots().to_vec(), m.multiplicities().to_vec(), m.degree(), false)?
            }
            None => c,
        };
        Ok(Arc::new(Curve2d::BSpline(c)))
    };
    parts.into_iter().map(smooth).collect()
}

/// C0ShapeToC1Shape.
pub fn c0_shape_to_c1_shape(s: &Shape, tol: f64) -> Result<Shape> {
    let mut d = ShapeDivide::continuity(s, ContinuityOptions { tolerance3d: tol, ..ContinuityOptions::default() });
    d.perform(true)?;
    Ok(d.result().clone())
}

/// ConvertSurfaceToBSpline with the options of the translators.
pub fn convert_surface_to_bspline(s: &HSurface, uf: f64, ul: f64, vf: f64, vl: f64) -> Result<Option<BSplineSurface>> {
    Ok(shape_construct_surface(s, uf, ul, vf, vl, CONFUSION, Continuity::C1, 100, 25)?)
}

/// ConvertToPeriodic: a surface that is closed, but not periodic, as a periodic one.
pub fn convert_to_periodic(s: &HSurface) -> Result<Option<HSurface>> {
    Ok(surface_to_periodic(s, -1.)?)
}

/// A wire of HomoWires on the way through it.
struct Walk {
    edges: Vec<Edge>,
    at: usize,
    curve: HCurve,
    loc: Location,
    first: f64,
    last: f64,
    out: WireData,
}

impl Walk {
    fn load(&mut self) -> Result<()> {
        let e = self.edges.get(self.at).ok_or(Error::InvalidInput("ShapeAlgo_AlgoContainer::HomoWires behind the last edge"))?;
        let (c, l, f, t) = bt::curve(e);
        self.curve = c.ok_or(Error::InvalidInput("ShapeAlgo_AlgoContainer::HomoWires: an edge without a curve"))?;
        (self.loc, self.first, self.last) = (l, f, t);
        Ok(())
    }

    fn is_reversed(&self) -> bool {
        self.edges[self.at].orientation() == Orientation::Reversed
    }

    fn length(&self) -> f64 {
        self.last - self.first
    }

    /// Adds an edge of the given length of parameters, or the whole rest.
    fn cut(&mut self, length: Option<f64>) -> Result<()> {
        let (mut f, mut l) = (self.first, self.last);
        match length {
            Some(d) if self.is_reversed() => {
                f = self.last - d;
                self.last -= d;
            }
            Some(d) => {
                l = self.first + d;
                self.first += d;
            }
            None => {}
        }
        let e = MakeEdge::curve_params(&self.curve, f, l).map_err(occt_brepbuilder2::Error::from)?.edge().map_err(occt_brepbuilder2::Error::from)?.clone();
        let mut e = e.as_shape().moved(&self.loc);
        if self.is_reversed() {
            e.reverse();
        }
        self.out.add_edge(&as_e(&e), 0);
        Ok(())
    }
}

/// HomoWires: two wires over the same shares of their parameters, with as many edges one as the other.
pub fn homo_wires(w1: &Wire, w2: &Wire) -> Result<Option<(Wire, Wire)>> {
    let ordered = |w: &Wire| -> Result<Wire> {
        let mut sfw = ShapeFixWire::new();
        sfw.load(w);
        sfw.fix_reorder(false)?;
        Ok(sfw.wire())
    };
    let (w1, w2) = (ordered(w1)?, ordered(w2)?);
    let walk = |w: &Wire| -> Result<(Walk, f64)> {
        let edges: Vec<Edge> = TIter::of(w).map(|e| as_e(&e)).collect();
        let length = edges.iter().map(|e| { let (_, _, f, l) = bt::curve(e); l - f }).fold(0., |a, b| a + b);
        let curve: HCurve = Arc::new(Curve::Line(occt_geom::Line::new(occt_gp::gp::OX)));
        Ok((Walk { edges, at: 0, curve, loc: Location::default(), first: 0., last: 0., out: WireData::new() }, length))
    };
    let ((mut a, length1), (mut b, length2)) = (walk(&w1)?, walk(&w2)?);
    let epsilon = P_CONFUSION * (length1 + length2);
    if a.edges.len() == 1 && b.edges.len() == 1 {
        return Ok(Some((w1, w2)));
    }
    // A wire without length gets its first edge as many times as the other has edges.
    let repeated = |e: &Walk, n: usize| -> Result<Wire> {
        let first = e.edges.first().ok_or(Error::InvalidInput("ShapeAlgo_AlgoContainer::HomoWires: an empty wire"))?;
        let mut out = WireData::new();
        (0..n).for_each(|_| out.add_edge(first, 0));
        Ok(out.wire())
    };
    if length1 < epsilon {
        return Ok(Some((repeated(&a, b.edges.len())?, w2)));
    }
    if length2 < epsilon {
        return Ok(Some((w1, repeated(&b, a.edges.len())?)));
    }
    let ratio = length2 / length1;
    a.load()?;
    b.load()?;
    let wanted = a.edges.len() + b.edges.len() - 1;
    let mut nb = 0;
    while nb < wanted {
        occt_parallel::tick();
        let (d1, d2) = (a.length(), b.length());
        let (next1, next2) = if d1 * ratio - d2 > epsilon {
            a.cut(Some(d2 / ratio))?;
            b.cut(None)?;
            (false, true)
        } else if (d1 * ratio - d2).abs() <= epsilon {
            a.cut(None)?;
            b.cut(None)?;
            nb += 1;
            (true, true)
        } else {
            a.cut(None)?;
            b.cut(Some(d1 * ratio))?;
            (true, false)
        };
        nb += 1;
        if next1 && next2 && a.at + 1 >= a.edges.len() {
            return Ok(Some((a.out.wire(), b.out.wire())));
        }
        if next1 {
            a.at += 1;
            a.load()?;
        }
        if next2 {
            b.at += 1;
            b.load()?;
        }
    }
    Ok(None)
}
