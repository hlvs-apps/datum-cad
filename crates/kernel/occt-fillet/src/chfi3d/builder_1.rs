// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_1.cxx`.

use std::rc::Rc;

use occt_blend::chfids::{ChFiDSMap, ChFiDSStripeMap, ErrorStatus, HSpine, HStripe};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::{HCurve, HSurface, Shape as GeomAbsShape};
use occt_topo::{Edge, Face, IndexedDataMapOfShape, Shape, ShapeEnum, Vertex};
use occt_topopebrep::ds::{BuildTool, HDataStructure};
use occt_topopebrep::HBuilder;

use super::{Builder, BuilderKind};
use crate::error::{Error, Result};
use occt_topo::topods;
use occt_topopebrep::tool::{GeomTool, OutCurveType};
use occt_topopebrep::Handle;

/// `mkbuildtool`: only the 3D curves are made, as polygons; nothing is overwritten or moved.
fn mkbuildtool() -> BuildTool {
    let mut bt = BuildTool::new(&GeomTool::new(OutCurveType::BSpline1, true, false, false));
    bt.set_over_write(false);
    bt.set_translate(false);
    bt
}

/// The parts of `ChFi3d_Builder_1.cxx` that are ported.
impl Builder {
    /// `ChFi3d_Builder(S, Ta)`.
    pub(crate) fn new(s: &Shape, ta: f64, kind: BuilderKind) -> Self {
        let map = |t1, t2| {
            let mut m = ChFiDSMap::new();
            m.fill(s, t1, t2);
            m
        };
        let mut b = Self {
            kind,
            tolappangle: 0.0,
            tolesp: 0.0,
            tol2d: 0.0,
            tolapp3d: 0.0,
            tolapp2d: 0.0,
            fleche: 0.0,
            my_conti: GeomAbsShape::C1,
            my_ef_map: map(ShapeEnum::Edge, ShapeEnum::Face),
            my_eso_map: map(ShapeEnum::Edge, ShapeEnum::Solid),
            my_esh_map: map(ShapeEnum::Edge, ShapeEnum::Shell),
            my_vf_map: map(ShapeEnum::Vertex, ShapeEnum::Face),
            my_ve_map: map(ShapeEnum::Vertex, ShapeEnum::Edge),
            my_ds: HDataStructure::new(),
            my_coup: HBuilder::new(&mkbuildtool()),
            my_list_stripe: Vec::new(),
            my_v_data_map: ChFiDSStripeMap::new(),
            my_regul: Vec::new(),
            badstripes: Vec::new(),
            badvertices: Vec::new(),
            my_evi_map: IndexedDataMapOfShape::new(),
            my_edge_first_face: IndexedDataMapOfShape::new(),
            done: false,
            hasresult: false,
            my_shape: s.clone(),
            angular: 0.0,
            my_generated: Vec::new(),
            my_shape_result: Shape::default(),
            bad_shape: Shape::default(),
        };
        b.set_params(ta, 1.0e-4, 1.0e-5, 1.0e-4, 1.0e-5, 1.0e-3);
        b.set_continuity(GeomAbsShape::C1, ta);
        b
    }

    /// `SetParams(Tang, Tesp, T2d, TApp3d, TolApp2d, Fleche)`.
    pub fn set_params(&mut self, tang: f64, tesp: f64, t2d: f64, tapp3d: f64, tolapp2d: f64, fleche: f64) {
        self.angular = tang;
        self.tolesp = tesp;
        self.tol2d = t2d;
        self.tolapp3d = tapp3d;
        self.tolapp2d = tolapp2d;
        self.fleche = fleche;
    }

    /// `SetContinuity(InternalContinuity, AngularTolerance)`.
    pub fn set_continuity(&mut self, internal_continuity: GeomAbsShape, angular_tolerance: f64) {
        self.my_conti = internal_continuity;
        self.tolappangle = angular_tolerance;
    }

    /// `myDS`.
    pub(crate) fn hds(&self) -> Rc<HDataStructure> {
        Rc::clone(&self.my_ds)
    }

    /// `IsDone()`.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Shape()`.
    pub fn shape(&self) -> Result<&Shape> {
        if !self.done {
            return Err(Error::NoSuchObject("ChFi3d_Builder::Shape() - no result"));
        }
        Ok(&self.my_shape_result)
    }

    /// `NbFaultyContours()`.
    pub fn nb_faulty_contours(&self) -> i32 {
        self.badstripes.len() as i32
    }

    /// `FaultyContour(I)`: the index of the I-th contour that failed, 0 when there is none.
    pub fn faulty_contour(&self, i: i32) -> i32 {
        let st = at(&self.badstripes, i);
        let k = st.and_then(|st| self.my_list_stripe.iter().position(|x| Handle::is_same(x, st)));
        k.map_or(0, |k| k as i32 + 1)
    }

    /// `NbComputedSurfaces(IC)`.
    pub fn nb_computed_surfaces(&self, ic: i32) -> i32 {
        match at(&self.my_list_stripe, ic).map(|st| st.get()) {
            Some(st) if st.spine().is_some() => st.set_of_surf_data().len() as i32,
            _ => 0,
        }
    }

    /// `ComputedSurface(IC, IS)`.
    pub fn computed_surface(&self, ic: i32, is: i32) -> Result<Option<HSurface>> {
        let st = at(&self.my_list_stripe, ic).ok_or(NO_CONTOUR)?.get();
        let sd = at(st.set_of_surf_data(), is).ok_or(Error::OutOfRange("ChFi3d_Builder::ComputedSurface"))?;
        Ok(self.my_ds.surface(sd.get().surf()).surface().cloned())
    }

    /// `NbFaultyVertices()`.
    pub fn nb_faulty_vertices(&self) -> i32 {
        self.badvertices.len() as i32
    }

    /// `FaultyVertex(IV)`: a null vertex when there is none.
    pub fn faulty_vertex(&self, iv: i32) -> Result<Vertex> {
        Ok(at(&self.badvertices, iv).map(topods::vertex).transpose()?.unwrap_or_default())
    }

    /// `HasResult()`.
    pub fn has_result(&self) -> bool {
        self.hasresult
    }

    /// `BadShape()`.
    pub fn bad_shape(&self) -> Result<&Shape> {
        if !self.hasresult {
            return Err(Error::NoSuchObject("ChFi3d_Builder::BadShape() - no result"));
        }
        Ok(&self.bad_shape)
    }

    /// `StripeStatus(IC)`.
    pub fn stripe_status(&self, ic: i32) -> Result<ErrorStatus> {
        Ok(self.spine_at(ic).ok_or(NO_CONTOUR)?.get().error_status())
    }

    /// `Builder()`: the builder of the topology.
    pub fn builder(&self) -> &HBuilder {
        &self.my_coup
    }

    /// The guideline of the contour with an index from 1.
    fn spine_at(&self, ic: i32) -> Option<HSpine> {
        at(&self.my_list_stripe, ic).and_then(|st| st.get().spine().cloned())
    }

    /// `Remove(E)`: forgets the contour that holds the edge.
    pub fn remove(&mut self, e: &Edge) {
        let holds = |st: &HStripe| st.get().spine().is_some_and(|sp| sp.get().index_of_edge(e) != 0);
        if let Some(i) = self.my_list_stripe.iter().position(holds) {
            self.my_list_stripe.remove(i);
        }
    }

    /// `Value(I)`: the guideline of a contour.
    pub fn value(&self, i: i32) -> Result<HSpine> {
        self.spine_at(i).ok_or(NO_CONTOUR)
    }

    /// `NbElements()`: the number of contours.
    pub fn nb_elements(&self) -> i32 {
        self.my_list_stripe.iter().take_while(|st| st.get().spine().is_some()).count() as i32
    }

    /// `Contains(E)`: the index of the contour that holds the edge, 0 when there is none.
    pub fn contains(&self, e: &Edge) -> i32 {
        self.contains_in_spine(e).0
    }

    /// `Contains(E, IndexInSpine)`: the index of the contour and that of the edge in it.
    pub fn contains_in_spine(&self, e: &Edge) -> (i32, i32) {
        for (st, i) in self.my_list_stripe.iter().zip(1..) {
            let Some(j) = st.get().spine().map(|sp| sp.get().index_of_edge(e)) else { break };
            if j != 0 {
                return (i, j);
            }
        }
        (0, 0)
    }

    /// `Length(IC)`: -1 when there is no such contour.
    pub fn length(&self, ic: i32) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        let sp = self.value(ic)?.get();
        Ok(sp.last_parameter_of(sp.nb_edges())?)
    }

    /// `FirstVertex(IC)`: null when there is no such contour.
    pub fn first_vertex(&self, ic: i32) -> Result<Vertex> {
        if ic > self.nb_elements() {
            return Ok(Vertex::default());
        }
        Ok(self.value(ic)?.get().first_vertex()?)
    }

    /// `LastVertex(IC)`: null when there is no such contour.
    pub fn last_vertex(&self, ic: i32) -> Result<Vertex> {
        if ic > self.nb_elements() {
            return Ok(Vertex::default());
        }
        Ok(self.value(ic)?.get().last_vertex()?)
    }

    /// `Abscissa(IC, V)`: -1 when there is no such contour.
    pub fn abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        Ok(self.value(ic)?.get().absc_vertex(v)?)
    }

    /// `RelativeAbscissa(IC, V)`: -1 when there is no such contour.
    pub fn relative_abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        Ok(self.abscissa(ic, v)? / self.length(ic)?)
    }

    /// `Closed(IC)`.
    pub fn closed(&self, ic: i32) -> Result<bool> {
        Ok(ic <= self.nb_elements() && self.value(ic)?.get().is_closed()?)
    }

    /// `ClosedAndTangent(IC)`.
    pub fn closed_and_tangent(&self, ic: i32) -> Result<bool> {
        Ok(ic <= self.nb_elements() && self.value(ic)?.get().is_periodic())
    }
}

const NO_CONTOUR: Error = Error::NoSuchObject("ChFi3d_Builder: no contour with this index");

/// The element with an index from 1.
fn at<T>(l: &[T], i: i32) -> Option<&T> {
    usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| l.get(i))
}

/// `ReorderFaces`, ChFi3d_Builder_1.cxx line 65.
pub(crate) fn reorder_faces(
    the_f1: &mut Face,
    the_f2: &mut Face,
    the_first_face: &Face,
    the_prev_edge: &Edge,
    the_common_vertex: &Vertex,
    the_e_fmap: &ChFiDSMap,
) -> Result<()> {
    Err(Error::NotImplemented("ReorderFaces"))
}

/// `ConcatCurves`, ChFi3d_Builder_1.cxx line 121.
pub(crate) fn concat_curves(the_curves: &mut Vec<HCurve>, the_new_curves: &mut Vec<HCurve>) -> Result<()> {
    Err(Error::NotImplemented("ConcatCurves"))
}

/// `MakeOffsetEdge`, ChFi3d_Builder_1.cxx line 148.
pub(crate) fn make_offset_edge(
    the_edge: &Edge,
    distance: f64,
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
) -> Result<Edge> {
    Err(Error::NotImplemented("MakeOffsetEdge"))
}

/// `TangentExtremity`, ChFi3d_Builder_1.cxx line 628.
pub(crate) fn tangent_extremity(
    v: &Vertex,
    e: &Edge,
    hs1: &BRepAdaptorSurface,
    hs2: &BRepAdaptorSurface,
    tang: f64,
) -> Result<bool> {
    Err(Error::NotImplemented("TangentExtremity"))
}

/// `TangentOnVertex`, ChFi3d_Builder_1.cxx line 691.
pub(crate) fn tangent_on_vertex(v: &Vertex, e: &Edge, ef_map: &ChFiDSMap, tang: f64) -> Result<bool> {
    Err(Error::NotImplemented("TangentOnVertex"))
}

impl Builder {
    /// `ChFi3d_Builder::FaceTangency`, ChFi3d_Builder_1.cxx line 564.
    pub fn face_tangency(&self, e0: &Edge, e1: &Edge, v: &Vertex) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::FaceTangency"))
    }

    /// `ChFi3d_Builder::PerformExtremity`, ChFi3d_Builder_1.cxx line 714.
    pub fn perform_extremity(&mut self, spine: &HSpine) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformExtremity"))
    }

    /// `ChFi3d_Builder::PerformElement`, ChFi3d_Builder_1.cxx line 887.
    pub fn perform_element(&mut self, spine: &HSpine, offset: f64, the_first_face: &Face) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformElement"))
    }
}
