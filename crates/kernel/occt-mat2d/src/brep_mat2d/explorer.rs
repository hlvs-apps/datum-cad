// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMAT2d_Explorer: the wires of a face as chains of 2D curves without gaps. An edge whose curve had to be changed to
//! close a gap is made anew, in a new face.

use std::sync::Arc;

use occt_brepadaptor::WireExplorer;
use occt_brepbuilder::MakeFace;
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_convert::conic::ParameterisationType;
use occt_convert::geom2d_convert::curve_to_bspline_curve;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{CurveType, Shape as Continuity};
use occt_gp::{precision, Pnt2d};
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::{first_vertex, last_vertex};
use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, Vertex, Wire};

use crate::bisector::bisec::make_segment2d;
use crate::{Error, Result};

/// BRepMAT2d_Explorer
#[derive(Clone, Default)]
pub struct Explorer {
    curves: Vec<Vec<HCurve2d>>,
    shape: Shape,
    is_closed: Vec<bool>,
    modif_shapes: IndexedDataMapOfShape<Shape>,
}

/// GetCurveType
fn curve_type(c: &Curve2d) -> CurveType {
    match c {
        Curve2d::Circle(_) => CurveType::Circle,
        Curve2d::Line(_) => CurveType::Line,
        Curve2d::Ellipse(_) => CurveType::Ellipse,
        Curve2d::Parabola(_) => CurveType::Parabola,
        Curve2d::Hyperbola(_) => CurveType::Hyperbola,
        Curve2d::Bezier(_) => CurveType::BezierCurve,
        Curve2d::BSpline(_) => CurveType::BSplineCurve,
        Curve2d::Offset(_) => CurveType::OffsetCurve,
        Curve2d::Trimmed(_) | Curve2d::Other(_) => CurveType::OtherCurve,
    }
}

/// AdjustCurveEnd: the curve with one end moved to a point: a new segment, or a B-spline with another end pole.
fn adjust_curve_end(c: &TrimmedCurve2d, p: &Pnt2d, is_first: bool) -> Result<TrimmedCurve2d> {
    if curve_type(c.basis_curve()) == CurveType::Line {
        return if is_first {
            make_segment2d(p, &c.d0(c.last_parameter())?)
        } else {
            make_segment2d(&c.d0(c.first_parameter())?, p)
        };
    }
    let trimmed = Curve2d::Trimmed(c.clone());
    let mut b = if curve_type(c.basis_curve()) == CurveType::OffsetCurve {
        // Geom2dConvert::CurveToBSplineCurve for an offset curve. occt-convert cannot call the approximation.
        let approx = ApproxCurve2dConvert::from_geom(&Arc::new(trimmed), 1.0e-4, Continuity::C2, 16, 14)?;
        approx.curve().ok_or(Error::Construction("Geom2dConvert::CurveToBSplineCurve"))?.clone()
    } else {
        curve_to_bspline_curve(&trimmed, ParameterisationType::QuasiAngular)?
    };
    let index = if is_first { 1 } else { b.nb_poles() };
    b.set_pole(index, *p)?;
    let (f, l) = (b.first_parameter(), b.last_parameter());
    Ok(TrimmedCurve2d::with_defaults(Curve2d::BSpline(b), f, l)?)
}

/// MakeEdge: an edge from a curve on a face and two vertices.
fn make_edge(curve: Curve2d, face: &Face, v_first: &Vertex, v_last: &Vertex) -> Result<Edge> {
    let builder = Builder;
    let (f, l) = (curve.first_parameter(), curve.last_parameter());
    let e = builder.make_edge_empty();
    builder.update_edge_pcurve_face(&e, Some(Arc::new(curve)), face, precision::confusion())?;
    builder.add(&e, &v_first.oriented(Orientation::Forward))?;
    builder.add(&e, &v_last.oriented(Orientation::Reversed))?;
    builder.range(&e, f, l, false)?;
    Ok(e)
}

/// The curve of an edge on the face, in the direction of the edge.
fn curve_of(e: &Edge, f: &Face) -> Result<TrimmedCurve2d> {
    let (c, first, last, _) = bt::curve_on_surface(e, f);
    let c = c.ok_or(Error::NoSuchObject("BRep_Tool::CurveOnSurface"))?;
    let mut t = TrimmedCurve2d::with_defaults(c, first, last)?;
    if e.orientation() == Orientation::Reversed {
        t.reverse();
    }
    Ok(t)
}

/// The edge with a curve that was changed.
fn changed_edge(old: &Edge, c: &TrimmedCurve2d, new_face: &Face) -> Result<Edge> {
    let vf = first_vertex(old, false);
    let vl = last_vertex(old, false);
    let c = Curve2d::Trimmed(c.clone());
    let new = if old.orientation() == Orientation::Forward {
        make_edge(c, new_face, &vf, &vl)?
    } else {
        make_edge(c.reversed(), new_face, &vf, &vl)?
    };
    Ok(new.oriented(old.orientation()))
}

fn change(map: &mut IndexedDataMapOfShape<Shape>, key: &Edge, value: &Edge) -> Result<()> {
    *map.change_seek(key.as_shape()).ok_or(Error::NoSuchObject("NCollection_IndexedDataMap::ChangeFromKey"))? =
        value.as_shape().clone();
    Ok(())
}

impl Explorer {
    /// Perform(aFace)
    pub fn new(face: &Face) -> Result<Explorer> {
        let mut x = Explorer { shape: face.as_shape().clone(), ..Explorer::default() };
        let f = face.oriented(Orientation::Forward);
        let surf = bt::surface_transformed(&f)?.ok_or(Error::NoSuchObject("BRep_Tool::Surface"))?;
        let new_f = MakeFace::surface(&surf, precision::confusion())?.face_result()?.clone();
        let mut exp = occt_topo::Explorer::find(f.as_shape(), ShapeEnum::Wire);
        while exp.more() {
            occt_parallel::tick();
            x.add_wire(&Wire::from_shape_unchecked(exp.current().clone()), &f, &new_f)?;
            exp.next();
        }
        build_curves3d(new_f.as_shape(), 1.0e-5, Continuity::C1, 14, 0)?;
        x.modif_shapes.add(face.as_shape(), new_f.as_shape().clone());
        Ok(x)
    }

    /// Add(Spine, aFace, aNewFace): the curves of a wire, joined where they leave a gap.
    fn add_wire(&mut self, spine: &Wire, face: &Face, new_face: &Face) -> Result<()> {
        const TOL_CONF: f64 = 1.0e-8;
        let mut exp = WireExplorer::with_face(spine, face)?;
        if !exp.more() {
            return Ok(());
        }
        let closed = spine.as_shape().closed();
        let mut old_new: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut is_modif = false;
        let mut contour: Vec<TrimmedCurve2d> = Vec::new();

        let first_edge = exp.current().clone();
        let mut prev_edge = first_edge.clone();
        old_new.add(first_edge.as_shape(), first_edge.as_shape().clone());
        let c = curve_of(&first_edge, face)?;
        let p_first = c.d0(c.first_parameter())?;
        let mut p_last = c.d0(c.last_parameter())?;
        contour.push(c);
        exp.next()?;

        while exp.more() {
            occt_parallel::tick();
            let edge = exp.current().clone();
            old_new.add(edge.as_shape(), edge.as_shape().clone());
            let mut c = curve_of(&edge, face)?;
            let p_cur_first = c.d0(c.first_parameter())?;
            if p_last.distance(&p_cur_first) > TOL_CONF {
                is_modif = true;
                Self::close_gap(&mut contour, &mut c, &p_last, (&prev_edge, &edge), new_face, &mut old_new)?;
            }
            p_last = c.d0(c.last_parameter())?;
            contour.push(c);
            prev_edge = edge;
            exp.next()?;
        }

        if closed && p_last.distance(&p_first) > TOL_CONF {
            is_modif = true;
            let mut c = contour[0].clone();
            Self::close_gap(&mut contour, &mut c, &p_last, (&prev_edge, &first_edge), new_face, &mut old_new)?;
            contour[0] = c;
        }

        let builder = Builder;
        let new_wire = if is_modif {
            let w = builder.make_wire();
            for (key, new_edge) in old_new.iter() {
                builder.add(&w, new_edge)?;
                self.modif_shapes.add(key, new_edge.clone());
            }
            if closed {
                w.as_shape().set_closed(true);
            }
            self.modif_shapes.add(spine.as_shape(), w.as_shape().clone());
            w
        } else {
            spine.clone()
        };
        builder.add(new_face, &new_wire)?;
        self.curves.push(contour.into_iter().map(|c| Arc::new(Curve2d::Trimmed(c))).collect());
        self.is_closed.push(closed);
        Ok(())
    }

    /// Closes the gap between the last curve of the contour and the next one: the simpler of the two is changed.
    fn close_gap(
        contour: &mut [TrimmedCurve2d],
        next: &mut TrimmedCurve2d,
        p_last: &Pnt2d,
        edges: (&Edge, &Edge),
        new_face: &Face,
        old_new: &mut IndexedDataMapOfShape<Shape>,
    ) -> Result<()> {
        let previous = contour.last_mut().ok_or(Error::NoSuchObject("BRepMAT2d_Explorer: no curve"))?;
        let (t_prev, t_next) = (curve_type(previous.basis_curve()), curve_type(next.basis_curve()));
        if t_next.as_i32() <= t_prev.as_i32() {
            *next = adjust_curve_end(next, p_last, true)?;
            change(old_new, edges.1, &changed_edge(edges.1, next, new_face)?)
        } else {
            let p = next.d0(next.first_parameter())?;
            *previous = adjust_curve_end(previous, &p, false)?;
            change(old_new, edges.0, &changed_edge(edges.0, previous, new_face)?)
        }
    }

    pub fn number_of_contours(&self) -> i32 {
        self.curves.len() as i32
    }
    /// Contour(IndexContour), the index from 1 on.
    pub fn contour(&self, ic: i32) -> Result<&[HCurve2d]> {
        crate::mat2d::at(&self.curves, ic).map(Vec::as_slice)
    }
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn is_modified(&self, s: &Shape) -> bool {
        self.modif_shapes.seek(s).is_some_and(|n| !n.is_same(s))
    }
    /// ModifiedShape: the shape itself where it was not changed.
    pub fn modified_shape(&self, s: &Shape) -> Shape {
        self.modif_shapes.seek(s).unwrap_or(s).clone()
    }
    /// GetIsClosed
    pub fn is_closed(&self) -> &[bool] {
        &self.is_closed
    }
}
