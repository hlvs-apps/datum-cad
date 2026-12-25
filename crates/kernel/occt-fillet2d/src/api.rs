// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ChFi2d_FilletAPI and ChFi2d_ChamferAPI: the fillet and the chamfer between two edges on a plane.

use crate::ana_fillet::AnaFilletAlgo;
use crate::error::{Error, Result};
use crate::fillet_algo::{edges_of_wire, FilletAlgo};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_gce::gc::MakeLine;
use occt_geom::{Curve, CurveType, GeomCurve, HCurve};
use occt_gp::{precision, Pln, Pnt};
use occt_topo::brep::tool;
use occt_topo::topods::{Edge, Wire};
use std::sync::Arc;

/// ChFi2d_FilletAPI: [`AnaFilletAlgo`] for lines and arcs with a common end, [`FilletAlgo`] for the rest.
#[derive(Clone, Debug)]
pub enum FilletAPI {
    Analytical(AnaFilletAlgo),
    Iterative(FilletAlgo),
}

impl FilletAPI {
    /// ChFi2d_FilletAPI(Wire, Plane): the wire has two edges.
    pub fn from_wire(wire: &Wire, plane: &Pln) -> Result<FilletAPI> {
        let (e1, e2) = edges_of_wire(wire)?;
        Ok(if !e1.is_null() && !e2.is_null() && is_analytical(&e1, &e2)? {
            FilletAPI::Analytical(AnaFilletAlgo::from_wire(wire, plane)?)
        } else {
            FilletAPI::Iterative(FilletAlgo::from_wire(wire, plane)?)
        })
    }
    /// ChFi2d_FilletAPI(Edge1, Edge2, Plane)
    pub fn from_edges(edge1: &Edge, edge2: &Edge, plane: &Pln) -> Result<FilletAPI> {
        if edge1.is_null() || edge2.is_null() {
            return Err(Error::NullObject("ChFi2d_FilletAPI: an edge"));
        }
        Ok(if is_analytical(edge1, edge2)? {
            FilletAPI::Analytical(AnaFilletAlgo::from_edges(edge1, edge2, plane)?)
        } else {
            FilletAPI::Iterative(FilletAlgo::from_edges(edge1, edge2, plane)?)
        })
    }
    /// Perform(Radius): whether there is a fillet.
    pub fn perform(&mut self, radius: f64) -> Result<bool> {
        match self {
            FilletAPI::Analytical(a) => a.perform(radius),
            FilletAPI::Iterative(a) => a.perform(radius),
        }
    }
    /// NbResults(Point): the number of fillets.
    pub fn nb_results(&mut self, point: &Pnt) -> Result<i32> {
        match self {
            FilletAPI::Analytical(_) => Ok(1),
            FilletAPI::Iterative(a) => a.nb_results(point),
        }
    }
    /// Result(Point, Edge1, Edge2, Solution): the fillet of this number, or the one nearest to the point for -1, and
    /// what is left of the two edges. `None`: there is no such fillet.
    pub fn result(&mut self, point: &Pnt, i_solution: i32) -> Result<Option<(Edge, Edge, Edge)>> {
        match self {
            FilletAPI::Analytical(a) => {
                let (fillet, e1, e2) = a.result();
                Ok((!fillet.is_null()).then(|| (fillet.clone(), e1.clone(), e2.clone())))
            }
            FilletAPI::Iterative(a) => a.result(point, i_solution),
        }
    }
}

/// IsAnalytical: lines or arcs with a common end.
fn is_analytical(edge1: &Edge, edge2: &Edge) -> Result<bool> {
    let (ac1, ac2) = (BRepAdaptorCurve::new(edge1)?, BRepAdaptorCurve::new(edge2)?);
    let is_simple = |c: &BRepAdaptorCurve| matches!(c.get_type(), CurveType::Line | CurveType::Circle);
    if !is_simple(&ac1) || !is_simple(&ac2) {
        return Ok(false);
    }
    let ends = |c: &BRepAdaptorCurve| Ok::<_, Error>([c.d0(c.first_parameter())?, c.d0(c.last_parameter())?]);
    let (ends1, ends2) = (ends(&ac1)?, ends(&ac2)?);
    Ok(ends1.iter().any(|p| {
        ends2
            .iter()
            .any(|q| p.square_distance(q) < precision::square_confusion())
    }))
}

/// The curve of an edge, its range, and whether the corner is at its start.
#[derive(Clone, Debug)]
struct Side {
    curve: HCurve,
    start: f64,
    end: f64,
    common_start: bool,
}

/// ChFi2d_ChamferAPI: the chamfer between two edges, OCCT says linear ones.
#[derive(Clone, Debug, Default)]
pub struct ChamferAPI {
    edge1: Edge,
    edge2: Edge,
    sides: Option<(Side, Side)>,
}

impl ChamferAPI {
    /// ChFi2d_ChamferAPI(Wire): the wire has two edges.
    pub fn from_wire(wire: &Wire) -> Result<ChamferAPI> {
        let (e1, e2) = edges_of_wire(wire)?;
        Ok(ChamferAPI::from_edges(&e1, &e2))
    }
    /// ChFi2d_ChamferAPI(Edge1, Edge2)
    pub fn from_edges(edge1: &Edge, edge2: &Edge) -> ChamferAPI {
        ChamferAPI {
            edge1: edge1.clone(),
            edge2: edge2.clone(),
            sides: None,
        }
    }

    /// Perform(): finds the common end. OCCT always answers true.
    pub fn perform(&mut self) -> Result<bool> {
        if self.edge1.is_null() || self.edge2.is_null() {
            return Err(Error::NullObject("ChFi2d_ChamferAPI: an edge"));
        }
        let side = |e: &Edge| -> Result<Side> {
            let (curve, start, end) = tool::curve_transformed(e)?;
            let curve = curve.ok_or(Error::NullObject("ChFi2d_ChamferAPI: an edge without a 3D curve"))?;
            Ok(Side {
                curve,
                start,
                end,
                common_start: true,
            })
        };
        let (mut s1, mut s2) = (side(&self.edge1)?, side(&self.edge2)?);
        let same = |u1: f64, u2: f64| -> Result<bool> {
            Ok(s1.curve.d0(u1)?.is_equal(&s2.curve.d0(u2)?, precision::confusion()))
        };
        // Edges without a common end count as if they started at one.
        (s1.common_start, s2.common_start) = if same(s1.start, s2.end)? {
            (true, false)
        } else if same(s1.end, s2.start)? {
            (false, true)
        } else if same(s1.end, s2.end)? {
            (false, false)
        } else {
            (true, true)
        };
        self.sides = Some((s1, s2));
        Ok(true)
    }

    /// Result(Edge1, Edge2, Length1, Length2): the chamfer and what is left of the two edges. `None`: an edge is
    /// shorter than its length, or Perform was not called.
    pub fn result(&self, length1: f64, length2: f64) -> Result<Option<(Edge, Edge, Edge)>> {
        let Some((s1, s2)) = &self.sides else { return Ok(None) };
        if (s1.end - s1.start).abs() < length1 || (s2.end - s2.start).abs() < length2 {
            return Ok(None);
        }
        let common = |s: &Side, length: f64| {
            (if s.common_start { s.start } else { s.end })
                + (if (s.start > s.end) != s.common_start {
                    length
                } else {
                    -length
                })
        };
        let (common1, common2) = (common(s1, length1), common(s2, length2));
        let (p1, p2) = (s1.curve.d0(common1)?, s2.curve.d0(common2)?);
        let line = Arc::new(Curve::Line(MakeLine::pnt_pnt(&p1, &p2)?));
        let chamfer = MakeEdgeP::curve_points(&line, &p1, &p2)?.edge()?.clone();
        let rest = |s: &Side, u: f64| -> Result<Edge> {
            let other = if s.common_start { s.end } else { s.start };
            Ok(MakeEdge::curve_params(&s.curve, u, other)?.edge()?.clone())
        };
        Ok(Some((chamfer, rest(s1, common1)?, rest(s2, common2)?)))
    }
}
