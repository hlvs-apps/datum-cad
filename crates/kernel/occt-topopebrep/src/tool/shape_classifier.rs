// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_ShapeClassifier.{hxx,cxx}`.

use occt_classify::brep_class3d::SolidExplorer;
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::GeomCurve;
use occt_gp::{precision, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, State,
};

use crate::error::{Error, Result};
use crate::tool::{fc2d_curve_on_surface, SolidClassifier};

/// Where on an edge the point to classify is taken.
const T: f64 = 0.127956477;

/// Classifies a shape against a reference shape, with a point of it that avoids given shapes.
pub struct ShapeClassifier {
    s: Shape,
    ref_: Shape,
    av_s: Shape,
    /// The C++ keeps a pointer to the list.
    p_av_ls: Option<Vec<Shape>>,
    map_av_s: IndexedMapOfShape,
    /// The number of edges of a reference face with the same domain, 0 for one closed edge.
    mre_n: usize,
    mre_done: bool,
    state: State,
    edge: Edge,
    face: Face,
    p3d_def: bool,
    p3d: Pnt,
    p2d_def: bool,
    p2d: Pnt2d,
    solid_classifier: SolidClassifier,
    same_domain: i32,
}

impl std::fmt::Debug for ShapeClassifier {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ShapeClassifier").field("ref", &self.ref_).field("state", &self.state).finish_non_exhaustive()
    }
}

impl Default for ShapeClassifier {
    /// `TopOpeBRepTool_ShapeClassifier()`.
    fn default() -> Self {
        Self {
            s: Shape::default(),
            ref_: Shape::default(),
            av_s: Shape::default(),
            p_av_ls: None,
            map_av_s: IndexedMapOfShape::new(),
            mre_n: 0,
            mre_done: false,
            state: State::Unknown,
            edge: Edge::default(),
            face: Face::default(),
            p3d_def: false,
            p3d: Pnt::default(),
            p2d_def: false,
            p2d: Pnt2d::default(),
            solid_classifier: SolidClassifier::new(),
            same_domain: 0,
        }
    }
}

impl ShapeClassifier {
    pub fn new() -> Self {
        Self::default()
    }

    /// `SameDomain()`.
    pub fn same_domain(&self) -> i32 {
        self.same_domain
    }

    /// `SameDomain(samedomain)`.
    pub fn set_same_domain(&mut self, same_domain: i32) {
        self.same_domain = same_domain;
    }

    pub fn change_solid_classifier(&mut self) -> &mut SolidClassifier {
        &mut self.solid_classifier
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// `P2D()`: the point that was classified on a face.
    pub fn p2d(&self) -> Result<&Pnt2d> {
        if self.p2d_def {
            Ok(&self.p2d)
        } else {
            Err(Error::Program("ShapeClassifier::P2D undefined"))
        }
    }

    /// `P3D()`: the point that was classified in space.
    pub fn p3d(&self) -> Result<&Pnt> {
        if self.p3d_def {
            Ok(&self.p3d)
        } else {
            Err(Error::Program("ShapeClassifier::P3D undefined"))
        }
    }

    /// `HasAvLS()`.
    pub fn has_av_ls(&self) -> bool {
        self.p_av_ls.as_ref().is_some_and(|l| !l.is_empty())
    }
}

impl ShapeClassifier {
    /// `ClearAll()`.
    pub fn clear_all(&mut self) {
        self.clear_current();
        self.solid_classifier.clear();
    }

    /// `ClearCurrent()`: forgets everything but the solid classifier.
    pub fn clear_current(&mut self) {
        self.same_domain = -1;
        self.s.nullify();
        self.ref_.nullify();
        self.av_s.nullify();
        self.map_av_s.clear();
        self.mre_n = 0;
        self.mre_done = false;
        self.state = State::Unknown;
        self.edge = Edge::default();
        self.face = Face::default();
        self.p3d_def = false;
        self.p2d_def = false;
    }

    /// `SetReference(SRef)`: the shape that the next `state_shape_reference` classifies against.
    pub fn set_reference(&mut self, s_ref: &Shape) -> Result<()> {
        self.ref_ = s_ref.clone();
        self.map_ref()
    }

    /// `MapRef()`: counts the edges of a reference face with the same domain.
    pub fn map_ref(&mut self) -> Result<()> {
        self.mre_n = 0;
        if self.ref_.is_null() {
            return Err(Error::NullObject("TopOpeBRepTool_ShapeClassifier::MapRef"));
        }
        if self.ref_.shape_type() == ShapeEnum::Face && self.same_domain == 1 {
            let mut mre = IndexedMapOfShape::new();
            top_exp::map_shapes(&self.ref_, ShapeEnum::Edge, &mut mre);
            self.mre_n = mre.extent();
            if self.mre_n == 1 {
                let (v1, v2) = top_exp::vertices(&topods::edge(mre.find_key(1))?, false);
                if v1.is_same(&v2) {
                    self.mre_n = 0;
                }
            }
        }
        self.mre_done = true;
        Ok(())
    }

    /// `StateShapeShape(S, SRef, samedomain = 0)`: the state of `S` in `SRef`.
    pub fn state_shape_shape(&mut self, s: &Shape, s_ref: &Shape, samedomain: i32) -> Result<State> {
        self.clear_current();
        self.same_domain = samedomain;
        self.ref_ = s_ref.clone();
        self.state_shape_reference(s, &Shape::default())
    }

    /// `StateShapeShape(S, AvS, SRef)`: with a point of `S` that is not on `AvS`.
    pub fn state_shape_shape_avoiding(&mut self, s: &Shape, av_s: &Shape, s_ref: &Shape) -> Result<State> {
        self.clear_current();
        self.ref_ = s_ref.clone();
        self.state_shape_reference(s, av_s)
    }

    /// `StateShapeShape(S, AvLS, SRef)`: with a point of `S` that is not on a shape of the list.
    pub fn state_shape_shape_avoiding_list(&mut self, s: &Shape, av_ls: &[Shape], s_ref: &Shape) -> Result<State> {
        self.clear_current();
        self.ref_ = s_ref.clone();
        self.state_shape_reference_avoiding_list(s, av_ls)
    }

    /// `StateShapeReference(S, AvS)`.
    pub fn state_shape_reference(&mut self, s: &Shape, av_s: &Shape) -> Result<State> {
        self.s = s.clone();
        self.av_s = av_s.clone();
        self.p_av_ls = None;
        self.perform()?;
        Ok(self.state)
    }

    /// `StateShapeReference(S, AvLS)`.
    pub fn state_shape_reference_avoiding_list(&mut self, s: &Shape, av_ls: &[Shape]) -> Result<State> {
        self.s = s.clone();
        self.av_s.nullify();
        self.p_av_ls = Some(av_ls.to_vec());
        self.perform()?;
        Ok(self.state)
    }

    /// Is the shape one to avoid?
    fn to_avoid(&self, s: &Shape) -> bool {
        self.map_av_s.contains(s) || (!self.av_s.is_null() && s.is_same(&self.av_s))
    }

    /// `FindEdge()`: an edge of the shape to classify, of its first face when it has one.
    pub fn find_edge(&mut self) -> Result<()> {
        self.edge = Edge::default();
        self.face = Face::default();
        if self.s.shape_type() < ShapeEnum::Face {
            self.find_face(&self.s.clone())?;
            self.find_edge_of(&self.face.as_shape().clone())
        } else {
            self.find_edge_of(&self.s.clone())
        }
    }

    /// `FindEdge(S)`.
    pub fn find_edge_of(&mut self, s: &Shape) -> Result<()> {
        self.edge = Edge::default();
        if s.is_null() {
            return Ok(());
        }
        let avoids = self.has_av_ls() || !self.av_s.is_null();
        let of_edge = s.shape_type() == ShapeEnum::Edge;
        let from = if self.face.is_null() { s } else { self.face.as_shape() };
        for e in Explorer::find(from, ShapeEnum::Edge) {
            let e = topods::edge(&e)?;
            let avoid = if avoids { self.to_avoid(&e) } else { bt::degenerated(&e) && !of_edge };
            if !avoid {
                self.edge = e;
                break;
            }
        }
        Ok(())
    }

    /// `FindFace(S)`.
    pub fn find_face(&mut self, s: &Shape) -> Result<()> {
        self.face = Face::default();
        let avoids = self.has_av_ls() || !self.av_s.is_null();
        for f in Explorer::find(s, ShapeEnum::Face) {
            if !avoids || !self.to_avoid(&f) {
                self.face = topods::face(&f)?;
                break;
            }
        }
        Ok(())
    }

    /// `BRepClass3d_SolidExplorer::FindAPointInTheFace(F, P)` for the shape to classify.
    fn find_a_point_in_the_face(&mut self) -> Result<()> {
        let found = SolidExplorer::find_a_point_in_the_face(&topods::face(&self.s)?, 0.1)?;
        self.p3d_def = found.is_some();
        if let Some((p, ..)) = found {
            self.p3d = p;
        }
        Ok(())
    }

    /// `Perform()`.
    pub fn perform(&mut self) -> Result<()> {
        self.state = State::Unknown;
        if self.s.is_null() || self.ref_.is_null() {
            return Ok(());
        }
        if !self.mre_done {
            self.map_ref()?;
        }

        if !self.av_s.is_null() || self.has_av_ls() {
            // With the edges of the shapes to avoid: an edge of a face to avoid would not do either.
            self.map_av_s.clear();
            let avoid = if self.av_s.is_null() {
                self.p_av_ls.as_deref().unwrap_or_default()
            } else {
                std::slice::from_ref(&self.av_s)
            };
            let t = avoid.iter().find(|s| !s.is_null()).map(|s| s.shape_type());
            if matches!(t, Some(ShapeEnum::Face | ShapeEnum::Edge)) {
                for s in avoid {
                    if t == Some(ShapeEnum::Face) {
                        self.map_av_s.add(s);
                    }
                    top_exp::map_shapes(s, ShapeEnum::Edge, &mut self.map_av_s);
                }
            }
        } else if self.s.shape_type() == ShapeEnum::Face {
            self.find_a_point_in_the_face()?;
        }

        let t_r = self.ref_.shape_type();
        let in_space = t_r <= ShapeEnum::Solid;
        match self.s.shape_type() {
            ShapeEnum::Vertex => {
                if in_space {
                    let p = bt::pnt(&topods::vertex(&self.s)?);
                    self.state_p3d_reference(&p)?;
                }
            }
            ShapeEnum::Edge | ShapeEnum::Wire => {
                if t_r == ShapeEnum::Face || in_space {
                    self.find_edge()?;
                    self.state_edge_reference()?;
                }
            }
            ShapeEnum::Face => {
                if t_r == ShapeEnum::Face {
                    self.find_edge()?;
                    if self.same_domain == 1 {
                        self.state_edge_reference()?;
                    } else {
                        if !self.p3d_def {
                            self.find_a_point_in_the_face()?;
                        }
                        if !self.p3d_def {
                            self.state = State::Unknown;
                            return Err(Error::Program("TopOpeBRepTool_ShapeClassifier !P3Ddef"));
                        }
                        let p = self.p3d;
                        self.state_p3d_reference(&p)?;
                    }
                } else if in_space {
                    self.find_edge()?;
                    if self.p3d_def {
                        let p = self.p3d;
                        self.state_p3d_reference(&p)?;
                    } else {
                        self.state_edge_reference()?;
                    }
                }
            }
            ShapeEnum::Shell | ShapeEnum::Solid => {
                if in_space {
                    self.find_edge()?;
                    self.state_edge_reference()?;
                }
            }
            _ => return Err(Error::Program("StateShapeShape : bad operands")),
        }

        if matches!(self.ref_.orientation(), Orientation::External | Orientation::Internal) && self.state == State::In {
            self.state = State::Out;
        }
        Ok(())
    }

    /// The point of the edge to classify, on its 3D curve.
    fn point_of_edge(&self) -> Result<Pnt> {
        let (Some(c3d), f3d, l3d) = bt::curve_transformed(&self.edge)? else {
            return Err(Error::Program("StateShapeShape : no 3d curve"));
        };
        Ok(c3d.d0((1.0 - T) * f3d + T * l3d)?)
    }

    /// `StateEdgeReference()`: the state of a point of the edge that was found.
    pub fn state_edge_reference(&mut self) -> Result<()> {
        self.state = State::Unknown;
        if self.edge.is_null() || self.ref_.is_null() {
            return Ok(());
        }
        let t_r = self.ref_.shape_type();
        if t_r == ShapeEnum::Face && self.same_domain != 0 {
            let f = topods::face(&self.ref_)?;
            let (mut f2d, mut l2d, mut tol2d) = (0.0, 0.0, 0.0);
            let c2d = fc2d_curve_on_surface(&self.edge, &f, &mut f2d, &mut l2d, &mut tol2d, true)?;
            let c2d = c2d.ok_or(Error::Program("StateShapeShape : no 2d curve"))?;
            let p2d = c2d.d0((1.0 - T) * f2d + T * l2d)?;
            self.state_p2d_reference(&p2d)
        } else if t_r == ShapeEnum::Face || t_r <= ShapeEnum::Solid {
            let p3d = if t_r != ShapeEnum::Face && bt::degenerated(&self.edge) {
                let v = top_exp::first_vertex(&self.edge, false);
                if v.is_null() {
                    return Err(Error::NullObject("TopOpeBRepTool_ShapeClassifier::StateEdgeReference"));
                }
                bt::pnt(&v)
            } else {
                self.point_of_edge()?
            };
            self.state_p3d_reference(&p3d)
        } else {
            Err(Error::Program("StateShapeShape : bad operands"))
        }
    }

    /// `StateP2DReference(P2D)`: in the reference, which has to be a face.
    pub fn state_p2d_reference(&mut self, p2d: &Pnt2d) -> Result<()> {
        self.state = State::Unknown;
        if self.ref_.is_null() {
            return Ok(());
        }
        if self.ref_.shape_type() != ShapeEnum::Face {
            return Err(Error::Program("StateShapeShape : bad operands"));
        }
        if self.mre_n == 1 {
            for e in Explorer::find(&self.ref_, ShapeEnum::Edge) {
                match e.orientation() {
                    Orientation::External => self.state = State::Out,
                    Orientation::Internal => self.state = State::In,
                    _ => break,
                }
            }
        } else {
            self.p2d = *p2d;
            self.p2d_def = true;
            let f = topods::face(&self.ref_)?.oriented(Orientation::Forward);
            self.state = FClass2d::new(&f, 1.0e-8)?.perform(p2d, true)?;
        }
        Ok(())
    }

    /// `StateP3DReference(P3D)`: in the solids of the reference.
    pub fn state_p3d_reference(&mut self, p3d: &Pnt) -> Result<()> {
        self.state = State::Unknown;
        if self.ref_.is_null() {
            return Ok(());
        }
        let t_r = self.ref_.shape_type();
        if t_r > ShapeEnum::Solid {
            return Err(Error::Program("StateShapeShape : bad operands"));
        }
        self.p3d = *p3d;
        self.p3d_def = true;
        for so in Explorer::find(&self.ref_, ShapeEnum::Solid) {
            self.state = self.solid_classifier.classify_in_solid(&topods::solid(&so)?, p3d, precision::confusion())?;
            if matches!(self.state, State::In | State::On) {
                break;
            }
        }
        Ok(())
    }
}
