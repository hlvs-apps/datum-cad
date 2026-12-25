// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! How far a point is from the spine of a parallel: the definition that the pieces of a parallel are held against.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::bnd_box2d::BndBox2d;
use occt_bnd::geom_bnd_lib2d::{add_curve2d, add_curve2d_range};
use occt_geom::geom2d::{HCurve2d, TrimmedCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{elclib, precision, Dir2d, Pnt2d};
use occt_mat2d::mat2d::Geometry;
use occt_topo::{topods, Explorer, Face, Shape, ShapeEnum};

use crate::offset_wire::curve_on_face;
use crate::trim_edge_tool::distance_to;
use crate::{Error, Result};

const CONF: f64 = precision::confusion();
const NO_BOX: Error = Error::Failure("BndLib_Add2dCurve");

/// An edge of a planar face as a curve in the plane.
pub(crate) struct SpineEdge {
    pub edge: Shape,
    /// The number of its wire.
    pub wire: usize,
    pub curve: Geometry,
    pub adaptor: Geom2dAdaptorCurve,
    /// The corners of its box.
    low: [f64; 2],
    high: [f64; 2],
}

impl SpineEdge {
    /// The distance of a point: from segments and arcs by formula, of which a spine may have thousands.
    fn distance(&self, p: &Pnt2d) -> Result<f64> {
        let (f, l) = (self.adaptor.first_parameter(), self.adaptor.last_parameter());
        let ends = |d: f64| -> Result<f64> { Ok(d.min(p.distance(&self.adaptor.value(f)?)).min(p.distance(&self.adaptor.value(l)?))) };
        match self.adaptor.get_type() {
            CurveType::Line => {
                let u = elclib::parameter_lin2d(&self.adaptor.line()?, p).clamp(f, l);
                Ok(p.distance(&self.adaptor.value(u)?))
            }
            CurveType::Circle => {
                let circle = self.adaptor.circle()?;
                let u = f + (elclib::parameter_circ2d(&circle, p) - f).rem_euclid(2. * PI);
                ends(if u <= l { (p.distance(circle.location()) - circle.radius()).abs() } else { f64::MAX })
            }
            _ => distance_to(p, &self.curve),
        }
    }

    /// Whether the box of the edge alone tells that the point is farther than the distance.
    fn is_farther(&self, p: &Pnt2d, d: f64) -> bool {
        p.x() < self.low[0] - d || p.x() > self.high[0] + d || p.y() < self.low[1] - d || p.y() > self.high[1] + d
    }

    /// Whether the boxes of two edges have a place in common.
    pub fn may_meet(&self, other: &SpineEdge) -> bool {
        (0..2).all(|k| self.low[k] <= other.high[k] + CONF && other.low[k] <= self.high[k] + CONF)
    }
}

/// The edges of a planar face.
pub(crate) struct SpineDistance {
    pub edges: Vec<SpineEdge>,
}

/// A point twice the tolerance farther along `n`.
fn step(p: &Pnt2d, n: &Dir2d) -> Pnt2d {
    Pnt2d::new(p.x() + 2. * CONF * n.x(), p.y() + 2. * CONF * n.y())
}

impl SpineDistance {
    pub fn new(spine: &Face) -> Result<SpineDistance> {
        let mut curves = Vec::new();
        let mut wires = Vec::new();
        for (i, wire) in Explorer::find(spine, ShapeEnum::Wire).enumerate() {
            for edge in Explorer::find(&wire, ShapeEnum::Edge) {
                let (c, f, l) = curve_on_face(&topods::edge(&edge)?, spine)?;
                curves.push((edge, c, f, l));
                wires.push(i);
            }
        }
        let mut s = Self::from_curves(curves)?;
        for (e, wire) in s.edges.iter_mut().zip(wires) {
            e.wire = wire;
        }
        Ok(s)
    }

    /// Edges with their curves and the ranges on them.
    pub fn from_curves(curves: Vec<(Shape, HCurve2d, f64, f64)>) -> Result<SpineDistance> {
        let mut edges = Vec::with_capacity(curves.len());
        for (edge, c, f, l) in curves {
            let c: HCurve2d = Arc::new(TrimmedCurve2d::with_defaults(c, f, l)?.into());
            let mut b = BndBox2d::default();
            let adaptor = Geom2dAdaptorCurve::new(&c)?;
            add_curve2d(&adaptor, 0., &mut b).map_err(|_| NO_BOX)?;
            let (x1, y1, x2, y2) = b.get().map_err(|_| NO_BOX)?;
            edges.push(SpineEdge { edge, wire: 0, curve: Geometry::Curve(c), adaptor, low: [x1, y1], high: [x2, y2] });
        }
        Ok(SpineDistance { edges })
    }

    /// The diagonal of the box of all edges.
    pub fn size(&self) -> f64 {
        let side = |k: usize| {
            let low = self.edges.iter().map(|e| e.low[k]).fold(f64::MAX, f64::min);
            self.edges.iter().map(|e| e.high[k]).fold(f64::MIN, f64::max) - low
        };
        side(0).hypot(side(1))
    }

    /// The parameters of a curve where it may come nearer to the spine than at the parameters around: all of them if it is
    /// a line or an arc and the spine too, else some more points stand in for the rest. The curve is about at the
    /// distance `d` from the spine.
    pub fn stations(&self, c: &Geom2dAdaptorCurve, f: f64, l: f64, d: f64) -> Result<Vec<f64>> {
        let kind = c.get_type();
        let is_simple = |k: CurveType| matches!(k, CurveType::Line | CurveType::Circle);
        let mut b = BndBox2d::default();
        add_curve2d_range(c, f, l, 0., &mut b).map_err(|_| NO_BOX)?;
        let (x1, y1, x2, y2) = b.get().map_err(|_| NO_BOX)?;
        let mut n = if is_simple(kind) { 3 } else { 16 };
        let mut r = Vec::new();
        for e in &self.edges {
            if x2 < e.low[0] - d || x1 > e.high[0] + d || y2 < e.low[1] - d || y1 > e.high[1] + d {
                continue;
            }
            if !is_simple(e.adaptor.get_type()) || !is_simple(kind) {
                n = 16;
                continue;
            }
            // The points nearest to the ends of an edge and to the centre of an arc, and those of a circle where it runs
            // along a line.
            let mut points = vec![e.adaptor.value(e.adaptor.first_parameter())?, e.adaptor.value(e.adaptor.last_parameter())?];
            if e.adaptor.get_type() == CurveType::Circle {
                points.push(*e.adaptor.circle()?.location());
            }
            if kind == CurveType::Line {
                let line = c.line()?;
                r.extend(points.iter().map(|p| elclib::parameter_lin2d(&line, p)));
                continue;
            }
            let circle = c.circle()?;
            let centre = *circle.location();
            if e.adaptor.get_type() == CurveType::Line {
                let along = *e.adaptor.line()?.direction();
                points.push(Pnt2d::new(centre.x() - along.y(), centre.y() + along.x()));
            }
            for p in points {
                let u = elclib::parameter_circ2d(&circle, &p);
                r.extend([u, u + PI]);
            }
        }
        if kind == CurveType::Circle {
            for u in &mut r {
                *u = f + (*u - f).rem_euclid(2. * PI);
            }
        }
        r.retain(|u| *u > f && *u < l);
        r.extend([f, l]);
        r.extend((0..n).map(|i| f + (l - f) * (f64::from(i) + 0.5) / f64::from(n)));
        Ok(r)
    }

    /// Whether the point at the distance `d` from the point `p` of the spine along `n` surely belongs to the parallel: no
    /// other point of the spine is nearer to it, also not one behind a thin wall, and a step farther all are farther. The
    /// two ends of a bisector count as on the parallels when they are nearer to them than CONF: what is no wider than
    /// twice that is not asked for.
    pub fn is_free(&self, p: &Pnt2d, n: &Dir2d, d: f64) -> Result<bool> {
        let q = Pnt2d::new(p.x() + d * n.x(), p.y() + d * n.y());
        Ok(!self.is_nearer(&q, d - 2. * CONF)? && !self.is_nearer(&step(&q, n), d + 1.1 * CONF)?)
    }

    /// Whether a point of a parallel at the distance `d`, with the normal `n`, surely lies on another parallel as well, or
    /// beyond it: a step to either side is nearer to the spine.
    pub fn is_on_two(&self, q: &Pnt2d, n: &Dir2d, d: f64) -> Result<bool> {
        let d = d - 0.1 * CONF;
        Ok(self.is_nearer(&step(q, n), d)? && self.is_nearer(&step(q, &n.reversed()), d)?)
    }

    /// Whether a point of an edge is nearer than the distance.
    pub fn is_nearer(&self, p: &Pnt2d, d: f64) -> Result<bool> {
        for e in &self.edges {
            if !e.is_farther(p, d) && e.distance(p)? < d {
                return Ok(true);
            }
        }
        Ok(false)
    }
}
