// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MiddlePath.{hxx,cxx}`: the path in the middle of a shape like a pipe, between two of its ends.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::tools::outer_wire;
use occt_geom::{Curve, CurveType, GeomCurve};
use occt_gp::{Dir, Lin, Pnt, Vec3};
use occt_shapeupgrade::unify_same_domain::UnifySameDomain;
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Edge, Face, MapOfShape, Orientation, Shape, ShapeEnum, Wire};

use crate::error::{Error, Error::NotImplemented, Result};

/// `BRepOffsetAPI_MiddlePath`
pub struct MiddlePath {
    initial_shape: Shape,
    start_wire: Wire,
    end_wire: Wire,
    closed_section: bool,
    closed_ring: bool,
    start_wire_edges: MapOfShape,
    end_wire_edges: MapOfShape,
    paths: Vec<Vec<Shape>>,
    shape: Shape,
    done: bool,
}

impl MiddlePath {
    /// `start_shape` and `end_shape` are a face or a wire of `a_shape` each.
    pub fn new(a_shape: &Shape, start_shape: &Shape, end_shape: &Shape) -> Result<Self> {
        let mut unifier = UnifySameDomain::from_shape(a_shape.clone(), true, true, false);
        unifier.build();
        let wire_of = |s: &Shape| -> Result<Wire> {
            if !s.is_null() && s.shape_type() == ShapeEnum::Face {
                Ok(outer_wire(&topods::face(s)?)?)
            } else {
                Ok(topods::wire(s)?)
            }
        };
        let start_wire = get_unified_wire(&wire_of(start_shape)?, &unifier)?;
        let end_wire = get_unified_wire(&wire_of(end_shape)?, &unifier)?;
        Ok(Self {
            initial_shape: unifier.shape().clone(),
            closed_section: !start_wire.is_null() && start_wire.closed(),
            closed_ring: start_wire.is_same(&end_wire),
            start_wire,
            end_wire,
            start_wire_edges: MapOfShape::new(),
            end_wire_edges: MapOfShape::new(),
            paths: Vec::new(),
            shape: Shape::default(),
            done: false,
        })
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// The path, a wire.
    pub fn shape(&self) -> Result<&Shape> {
        if self.done {
            Ok(&self.shape)
        } else {
            Err(Error::NotDone("BRepOffsetAPI_MiddlePath::Shape"))
        }
    }

    /// `BRepOffsetAPI_MiddlePath::Build`
    pub fn build(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffsetAPI_MiddlePath::Build"))
    }
}

/// `IsLinear`: the line the edge lies on, if it is straight.
pub fn is_linear(an_edge: &Edge) -> Result<Option<Lin>> {
    let (Some(mut curve), _, _) = bt::curve_transformed(an_edge)? else {
        return Err(Error::NullObject("IsLinear"));
    };
    if let Curve::Trimmed(t) = curve.as_ref() {
        curve = t.basis_curve().clone();
    }
    let line = |p1: Pnt, p2: Pnt| -> Result<Option<Lin>> {
        // gce_MakeLin leaves out coincident points.
        if p1.distance(&p2) < occt_gp::gp::resolution() {
            return Err(Error::NotDone("gce_MakeLin"));
        }
        Ok(Some(Lin::from_pnt_dir(p1, Dir::from_vec(Vec3::from_points(&p1, &p2))?)))
    };
    match curve.as_ref() {
        Curve::Line(l) => Ok(Some(l.lin())),
        Curve::Bezier(b) if b.nb_poles() == 2 => line(b.pole(1)?, b.pole(2)?),
        Curve::BSpline(b) if b.nb_poles() == 2 => line(b.pole(1)?, b.pole(2)?),
        _ => Ok(None),
    }
}

/// `TypeOfEdge`: the type of its curve; a spline of two poles counts as a line.
pub fn type_of_edge(an_edge: &Edge) -> Result<CurveType> {
    if is_linear(an_edge)?.is_some() {
        return Ok(CurveType::Line);
    }
    Ok(BRepAdaptorCurve::new(an_edge)?.get_type())
}

/// `TangentOfEdge`: the tangent at the first or last point, in the direction of the edge.
pub fn tangent_of_edge(a_shape: &Shape, on_first: bool) -> Result<Vec3> {
    let an_edge = topods::edge(a_shape)?;
    let or = an_edge.orientation();
    let (Some(curve), fpar, lpar) = bt::curve_transformed(&an_edge)? else {
        return Err(Error::NullObject("TangentOfEdge"));
    };
    let par = if on_first == (or == Orientation::Forward) { fpar } else { lpar };
    let mut tangent = curve.d1(par)?.d1;
    if or == Orientation::Reversed {
        tangent.reverse();
    }
    Ok(tangent)
}

/// `IsValidEdge`: whether the edge meets the face at its vertices only. `BRepExtrema_DistShapeShape` is in
/// `occt-extrema2`.
pub fn is_valid_edge(the_edge: &Edge, the_face: &Face) -> Result<bool> {
    Err(NotImplemented("IsValidEdge"))
}

/// `GetUnifiedWire`: the wire of the edges that `the_unifier` made of the edges of `the_wire`.
pub fn get_unified_wire(the_wire: &Wire, the_unifier: &UnifySameDomain) -> Result<Wire> {
    Err(NotImplemented("GetUnifiedWire"))
}
