// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_WireEdgeSet.{hxx,cxx}`.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{CurveType, GeomCurve, GeomSurface};
use occt_gp::{precision, Dir2d, Vec2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, Vertex};

use crate::build::{ShapeSet, ShapeSetClass};
use crate::error::{Error, Result};
use crate::tool::fc2d_curve_on_surface;

/// The wires and edges on a face from which new faces are built.
pub struct WireEdgeSet {
    base: ShapeSet,
    face: Face,
}

impl WireEdgeSet {
    /// `TopOpeBRepBuild_WireEdgeSet(F, Addr = nullptr)`: the C++ does not use the address.
    pub fn new(f: &Shape) -> Result<Self> {
        Ok(Self { base: ShapeSet::new(ShapeEnum::Vertex, true)?, face: topods::face(f)? })
    }

    /// `Face()`.
    pub fn face(&self) -> &Face {
        &self.face
    }
}

impl ShapeSetClass for WireEdgeSet {
    fn base(&self) -> &ShapeSet {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSet {
        &mut self.base
    }

    /// `AddShape`: a wire on a closed surface is not checked.
    fn add_shape(&mut self, s: &Shape) -> Result<()> {
        let mut to_check = true;
        if s.shape_type() == ShapeEnum::Wire {
            let bas = BRepAdaptorSurface::new(&self.face, false)?;
            to_check = !(bas.is_u_closed() || bas.is_v_closed());
        }
        if !to_check || self.base.check_shape_of(s, false)? {
            self.base.process_add_shape(s);
        }
        Ok(())
    }

    /// `AddStartElement`: an edge on a B-spline or Bezier curve is not checked.
    fn add_start_element(&mut self, s: &Shape) -> Result<()> {
        let mut to_check = true;
        if s.shape_type() == ShapeEnum::Edge {
            let t = BRepAdaptorCurve::new(&topods::edge(s)?)?.get_type();
            to_check = !matches!(t, CurveType::BSplineCurve | CurveType::BezierCurve);
        }
        if !to_check || self.base.check_shape_of(s, false)? {
            self.base.process_add_start_element(s);
        }
        Ok(())
    }

    /// `MakeNeighboursList(E, V)`: the edges that go on from the edge `e` at the vertex `v`. Where seams of the face
    /// meet, only those that the vertex connects, and of several seams the one on the inner side.
    fn make_neighbours_list(&mut self, e: &Shape, v: &Shape) -> Result<Vec<Shape>> {
        let l = self.base.sub_shape_map.seek(v);
        let l = l.ok_or(Error::NoSuchObject("TopOpeBRepBuild_WireEdgeSet::MakeNeighboursList"))?;
        if self.nb_closing_shapes(l)? == 0 {
            return Ok(l.clone());
        }
        let mut neighbours = Vec::new();
        for curn in l {
            if self.vertex_connects_edges_closing(v, e, curn)? {
                neighbours.push(curn.clone());
            }
        }
        if self.nb_closing_shapes(&neighbours)? >= 2 {
            let (edge, vertex) = (topods::edge(e)?, topods::vertex(v)?);
            let d1e = self.tangent_2d(&edge, &vertex)?;
            let mut kept = Vec::new();
            for n in neighbours {
                if self.is_closed(&n)? {
                    let d1ee = self.tangent_2d(&topods::edge(&n)?, &vertex)?;
                    let cross = d1e.crossed(&d1ee);
                    let ove = self.vertex_connects_edges(v, e, &n).map(|(o, _)| o);
                    let inner = (cross > 0.0 && ove == Some(Orientation::Reversed))
                        || (cross < 0.0 && ove == Some(Orientation::Forward));
                    if !inner {
                        continue;
                    }
                }
                kept.push(n);
            }
            neighbours = kept;
        }
        self.base.current_shape_neighbours = neighbours.clone();
        Ok(neighbours)
    }
}

impl WireEdgeSet {
    /// The tangent of the edge at the vertex in the parameters of the face, in the sense of the edge.
    fn tangent_2d(&self, e: &Edge, v: &Vertex) -> Result<Vec2d> {
        let par = bt::parameter(v, e)?;
        let (mut first, mut last, mut tolpc) = (0.0, 0.0, 0.0);
        let mut d1 = match fc2d_curve_on_surface(e, &self.face, &mut first, &mut last, &mut tolpc, true)? {
            Some(pc) => pc.d1(par)?.d1,
            None => self.local_d1(e, v)?,
        };
        if e.orientation() == Orientation::Reversed {
            d1.reverse();
        }
        Ok(d1)
    }

    /// `VertexConnectsEdges(V, E1, E2, o1, o2)`: two different orientations that the vertex has in the two edges.
    /// `None` where the C++ gives false.
    pub fn vertex_connects_edges(&self, v: &Shape, e1: &Shape, e2: &Shape) -> Option<(Orientation, Orientation)> {
        let orientations = |e: &Shape| -> Vec<Orientation> {
            Explorer::find(e, ShapeEnum::Vertex).filter(|x| v.is_same(x)).map(|x| x.orientation()).collect()
        };
        let in_e2 = orientations(e2);
        orientations(e1).into_iter().find_map(|o1| in_e2.iter().find(|&&o2| o1 != o2).map(|&o2| (o1, o2)))
    }

    /// `VertexConnectsEdgesClosing(V, E1, E2)`: does the vertex connect two edges of which one is a seam of the face?
    /// Two seams have to run in different directions, or be two different edges with the same orientation.
    pub fn vertex_connects_edges_closing(&self, v: &Shape, e1: &Shape, e2: &Shape) -> Result<bool> {
        let c1 = self.is_closed(e1)?;
        let c2 = self.is_closed(e2)?;
        let mut testconnect = c1 || c2;
        if c1 && c2 {
            let (u1, v1) = self.is_uv_iso(e1)?;
            let (u2, v2) = self.is_uv_iso(e2)?;
            testconnect = (u1 && v2) || (u2 && v1);
            testconnect = testconnect || (e1.orientation() == e2.orientation() && !e1.is_equal(e2));
        }
        Ok(testconnect && self.vertex_connects_edges(v, e1, e2).is_some())
    }

    /// `NbClosingShapes(L)`: the number of seams in the list.
    pub fn nb_closing_shapes(&self, l: &[Shape]) -> Result<i32> {
        let mut n = 0;
        for s in l {
            n += i32::from(self.is_closed(s)?);
        }
        Ok(n)
    }

    /// `LocalD1(F, E, V, pE, d1E)`: the tangent of the 3D curve at the vertex, projected on the face.
    fn local_d1(&self, e: &Edge, v: &Vertex) -> Result<Vec2d> {
        const NAME: Error = Error::NullObject("TopOpeBRepBuild_WireEdgeSet::LocalD1");
        let par = bt::parameter(v, e)?;
        let (ce, ..) = bt::curve_transformed(e)?;
        let r = ce.ok_or(NAME)?.d1(par)?;
        let s = bt::surface_transformed(&self.face)?.ok_or(NAME)?;
        let (u, v) = ProjectPointOnSurf::new(&r.p, &s, ExtAlgo::Grad)?.lower_distance_parameters()?;
        let d = s.d1(u, v)?;
        Ok(Vec2d::new(r.d1.dot(&d.d1u), r.d1.dot(&d.d1v)))
    }

    /// `IsClosed(E)`: is the edge a seam of the face?
    pub fn is_closed(&self, e: &Shape) -> Result<bool> {
        Ok(bt::is_closed_on_face(&topods::edge(e)?, &self.face))
    }

    /// `IsUVISO(E, F, uiso, viso)`: does the edge run along v (first) or along u (second)?
    fn is_uv_iso(&self, e: &Shape) -> Result<(bool, bool)> {
        let (mut first, mut last, mut tolpc) = (0.0, 0.0, 0.0);
        let pc = fc2d_curve_on_surface(&topods::edge(e)?, &self.face, &mut first, &mut last, &mut tolpc, true)?;
        let pc = pc.ok_or(Error::Program("TopOpeBRepBuild_WireEdgeSet::IsUVISO"))?;
        let Curve2d::Line(l) = &*pc else {
            return Ok((false, false));
        };
        let tol = precision::angular();
        let uiso = l.direction().is_parallel(&Dir2d::DY, tol);
        Ok((uiso, !uiso && l.direction().is_parallel(&Dir2d::DX, tol)))
    }

    /// `IsUClosed(E)`: does the edge run along v?
    pub fn is_u_closed(&self, e: &Shape) -> Result<bool> {
        Ok(self.is_uv_iso(e)?.0)
    }

    /// `IsVClosed(E)`: does the edge run along u?
    pub fn is_v_closed(&self, e: &Shape) -> Result<bool> {
        Ok(self.is_uv_iso(e)?.1)
    }
}
