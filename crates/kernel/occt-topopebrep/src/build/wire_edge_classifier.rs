// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_WireEdgeClassifier.{hxx,cxx}`.

use occt_brepadaptor::BRepAdaptorCurve2d;
use occt_classify::brep_class::{BRepClassEdge, FClass2d, FaceClassifier};
use occt_geom::geom2d::GeomCurve2d;
use occt_gp::{precision, Dir2d, Lin2d, Pnt2d, Vec2d, Vec3, XY};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State, Vertex,
};

use crate::build::{composite_compare, BlockBuilder, CompositeClassifier, HLoop, LoopClassifier};
use crate::error::{Error, Result};
use crate::tool::{
    fc2d_curve_on_surface, fc2d_has_curve_on_surface, fsc_get_psc, fun_tool_bounds, tggeom_e,
};

/// Classifies wires and blocks of edges on a face.
#[derive(Clone)]
pub struct WireEdgeClassifier<'a> {
    block_builder: &'a BlockBuilder,
    first_compare: bool,
    point2d: Pnt2d,
    shape: Shape,
    /// The face of `myBCEdge`.
    face: Face,
    /// `myFPC`.
    fpc: FClass2d,
}

impl LoopClassifier for WireEdgeClassifier<'_> {
    /// `Compare`: the state of the loop `l1` in the loop `l2`.
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        let state = composite_compare(self, l1, l2)?;
        if state != State::Unknown || l1.get().is_shape() || l2.get().is_shape() {
            return Ok(state);
        }
        // Two blocks of edges: make faces of them.
        let s1 = self.loop_to_shape(l1)?;
        if s1.is_null() {
            return Ok(state);
        }
        let s2 = self.loop_to_shape(l2)?;
        if s2.is_null() {
            return Ok(state);
        }
        let mut sc = fsc_get_psc();
        let samedomain = sc.same_domain();
        sc.set_same_domain(1);
        sc.set_reference(&s2)?;
        let state = sc.state_shape_reference(&s1, &s2)?;
        sc.set_same_domain(samedomain);
        Ok(state)
    }
}

impl CompositeClassifier for WireEdgeClassifier<'_> {
    fn block_builder(&self) -> &BlockBuilder {
        self.block_builder
    }

    /// `CompareShapes`: the state of the wire or edge `b1` in the wire `b2`. An edge of `b1` that touches `b2`
    /// tangentially does not decide; when none does, a point of `b2` is classified in `b1`.
    fn compare_shapes(&mut self, b1: &Shape, b2: &Shape) -> Result<State> {
        let mut state = State::Unknown;
        let edges1: Vec<Shape> = Explorer::find(b1, ShapeEnum::Edge).collect();
        if edges1.is_empty() {
            return Ok(state);
        }
        for e1 in &edges1 {
            let e1 = topods::edge(e1)?;
            let (vf1, vl1) = top_exp::vertices(&e1, false);
            let e1clo = vf1.is_same(&vl1);
            self.reset_shape(&e1)?;
            for e in Explorer::find(b2, ShapeEnum::Edge) {
                let e = topods::edge(&e)?;
                if e.is_same(&e1) {
                    state = State::Unknown;
                    break;
                }
                let (vf, vl) = top_exp::vertices(&e, false);
                let eclo = vf.is_same(&vl);
                let of_e1 = |v: &Vertex| v.is_same(&vf1) || v.is_same(&vl1);
                let (hasf, hasl) = (of_e1(&vf), of_e1(&vl));
                if (hasf || hasl) && !e1clo && !eclo {
                    let vshared = if hasl { &vl } else { &vf };
                    let tg1 = fun_tg_ine(vshared, &vl1, &e1)?;
                    let tg = fun_tg_ine(vshared, &vl, &e)?;
                    if (1.0 + tg1.dot(&tg)).abs() < precision::angular() * 1.0e4 {
                        state = State::Unknown;
                        break;
                    }
                }
                self.compare_element(&e)?;
                state = self.state()?;
            }
            if state != State::Unknown {
                break;
            }
        }
        if state != State::Unknown || b1.shape_type() != ShapeEnum::Wire || b2.shape_type() != ShapeEnum::Wire {
            return Ok(state);
        }

        let mut mape1 = IndexedMapOfShape::new();
        top_exp::map_shapes(b1, ShapeEnum::Edge, &mut mape1);
        for e2 in Explorer::find(b2, ShapeEnum::Edge) {
            if mape1.contains(&e2) {
                continue;
            }
            let e2 = topods::edge(&e2)?;
            let face_with = |w: &Shape| -> Result<Face> {
                let f = self.face.oriented(Orientation::Forward).empty_copied();
                Builder.add(&f, w)?;
                Ok(f)
            };
            let bc2d = BRepAdaptorCurve2d::new(&e2, &face_with(b2)?)?;
            let (mut f, mut l) = (0.0, 0.0);
            fun_tool_bounds(&e2, &mut f, &mut l)?;
            let x = 0.45678;
            let p2d = bc2d.value((1.0 - x) * l + x * f)?;
            let f1 = face_with(b1)?;
            let mut fclass = FaceClassifier::new();
            fclass.perform(&f1, &p2d, bt::tolerance_face(&f1), false, 0.1)?;
            return Ok(fclass.state());
        }
        Ok(state)
    }

    /// `CompareElementToShape`: the state of the edge `ee` in the wire `b`.
    fn compare_element_to_shape(&mut self, ee: &Shape, b: &Shape) -> Result<State> {
        self.reset_element(ee)?;
        for e in Explorer::find(b, ShapeEnum::Edge) {
            self.compare_element(&e)?;
        }
        self.state()
    }

    /// `ResetShape`: takes the point to classify from the edge `b`, or from the first edge of the wire `b`.
    fn reset_shape(&mut self, b: &Shape) -> Result<()> {
        if b.shape_type() == ShapeEnum::Edge {
            return self.reset_element(b);
        }
        let ex = Explorer::find(b, ShapeEnum::Edge);
        if ex.more() {
            self.reset_element(ex.current())?;
        }
        Ok(())
    }

    /// `ResetElement`: takes the point to classify from the edge.
    fn reset_element(&mut self, ee: &Shape) -> Result<()> {
        self.point2d = self.point_on(&topods::edge(ee)?, 0.397891143689)?;
        self.first_compare = true;
        Ok(())
    }

    /// `CompareElement`: counts the crossings of the edge with the line from the point to the first edge compared.
    fn compare_element(&mut self, ee: &Shape) -> Result<bool> {
        let e = topods::edge(ee)?;
        self.give_pcurve(&e)?;
        if self.first_compare {
            let p2d = self.point_on(&e, 0.33334567)?;
            // An edge without length gives the same point twice. The C++ has no check there: its line meets nothing.
            let d = Dir2d::from_vec(&Vec2d::from_points(&self.point2d, &p2d));
            let d = d.unwrap_or(Dir2d::from_xy_unchecked(XY::new(f64::NAN, f64::NAN)));
            let l2d = Lin2d::new(self.point2d, d);
            self.fpc.reset(&l2d, self.point2d.distance(&p2d), precision::p_confusion());
            self.first_compare = false;
        }
        self.fpc.compare(&BRepClassEdge::new(&e, &self.face), e.orientation())?;
        Ok(true)
    }

    fn state(&mut self) -> Result<State> {
        Ok(self.fpc.state())
    }
}

/// `FUN_tgINE`: the tangent at the vertex `v` that points into the edge. `vl`: the last vertex of the edge.
pub(crate) fn fun_tg_ine(v: &Vertex, vl: &Vertex, e: &Edge) -> Result<Vec3> {
    let par = bt::parameter(v, e)?;
    let mut tg = Vec3::default();
    if !tggeom_e(par, e, &mut tg)? {
        return Ok(Vec3::default());
    }
    if v.is_same(vl) {
        tg.reverse();
    }
    Ok(tg)
}

impl<'a> WireEdgeClassifier<'a> {
    pub fn new(f: &Shape, bb: &'a BlockBuilder) -> Result<Self> {
        Ok(Self {
            block_builder: bb,
            first_compare: false,
            point2d: Pnt2d::default(),
            shape: Shape::default(),
            face: topods::face(f)?,
            fpc: FClass2d::default(),
        })
    }

    /// Makes a pcurve on the face for an edge that has none.
    fn give_pcurve(&self, e: &Edge) -> Result<()> {
        if fc2d_has_curve_on_surface(e, &self.face)? {
            return Ok(());
        }
        let (mut f2, mut l2, mut tolpc) = (0.0, 0.0, 0.0);
        let c2d = fc2d_curve_on_surface(e, &self.face, &mut f2, &mut l2, &mut tolpc, true)?;
        let tol = bt::tolerance_edge(e).max(tolpc);
        Ok(Builder.update_edge_pcurve_face(e, c2d, &self.face, tol)?)
    }

    /// The point of the pcurve at the part `t` of its range.
    fn point_on(&self, e: &Edge, t: f64) -> Result<Pnt2d> {
        self.give_pcurve(e)?;
        let (mut f2, mut l2, mut tolpc) = (0.0, 0.0, 0.0);
        let c2d = fc2d_curve_on_surface(e, &self.face, &mut f2, &mut l2, &mut tolpc, false)?;
        let c2d = c2d.ok_or(Error::Program("WEC : ResetElement"))?;
        Ok(c2d.value((1.0 - t) * f2 + t * l2)?)
    }

    /// `LoopToShape`: a face with the edges of the block. Null for an empty block.
    pub fn loop_to_shape(&mut self, l: &HLoop) -> Result<Shape> {
        self.shape = Shape::default();
        let mut bit = *l.get().block_iterator();
        bit.initialize();
        if !bit.more() {
            return Ok(self.shape.clone());
        }
        let f = self.face.empty_copied();
        let w = Builder.make_wire();
        while bit.more() {
            occt_parallel::tick();
            let e = topods::edge(self.block_builder.element_at(&bit)?)?;
            if !fc2d_has_curve_on_surface(&e, &f)? {
                let (mut first, mut last, mut tolpc) = (0.0, 0.0, 0.0);
                let c2d = fc2d_curve_on_surface(&e, &f, &mut first, &mut last, &mut tolpc, false)?;
                if c2d.is_some() {
                    Builder.update_edge_pcurve_face(&e, c2d, &f, tolpc.max(bt::tolerance_edge(&e)))?;
                }
            }
            Builder.add(&w, &e)?;
            bit.next();
        }
        Builder.add(&f, &w)?;
        self.shape = f.into_shape();
        Ok(self.shape.clone())
    }
}
