// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Analyse.{hxx,cxx}`: how the faces of a shape meet at its edges: convex, concave, tangent, free.

// `treat_tangent_faces` is not ported and does not read its argument. This goes with it.
#![allow(unused_variables)]

use std::cell::RefCell;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorSurface, SurfaceType};
use occt_gp::Vec3;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Builder, Compound, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape,
    MapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::chfi3d;
use crate::enums::TypeOfConcavity;
use crate::error::{Error, Error::NotImplemented, Result};
use crate::interval::{Interval, ListOfInterval};
use crate::shape_maps::{
    DataMapOfShapeListOfInterval, DataMapOfShapeListOfShape, DataMapOfShapeReal, DataMapOfShapeShape,
};
use crate::tool;

/// `CorrectOrientationOfTangent`: turns the tangent at the last vertex round, so that it points into the edge.
pub fn correct_orientation_of_tangent(tang_vec: &mut Vec3, a_vertex: &Vertex, an_edge: &Edge) {
    if a_vertex.is_same(&top_exp::last_vertex(an_edge, false)) {
        tang_vec.reverse();
    }
}

/// `EdgeAnalyse`: appends how the two faces meet at the edge.
pub fn edge_analyse(e: &Edge, f1: &Face, f2: &Face, sin_tol: f64, li: &mut ListOfInterval) -> Result<()> {
    let (f, l) = bt::range_on_face(e, f1);
    let surf_type1 = BRepAdaptorSurface::new(f1, false)?.get_type();
    let surf_type2 = BRepAdaptorSurface::new(f2, false)?.get_type();
    let connect_type = if surf_type1 == SurfaceType::Plane && surf_type2 == SurfaceType::Plane {
        // Two planes: only the strong condition counts.
        if bt::continuity_faces(e, f1, f2) > Continuity::C0 {
            TypeOfConcavity::Tangential
        } else {
            chfi3d::define_connect_type(e, f1, f2, sin_tol)
        }
    } else {
        let is_spline = |t| t == SurfaceType::BSplineSurface || t == SurfaceType::BezierSurface;
        if is_spline(surf_type1) && is_spline(surf_type2) && check_mixed_continuity(e, f1, f2, 0.1) {
            TypeOfConcavity::Mixed
        } else if chfi3d::is_tangent_faces(e, f1, f2) {
            TypeOfConcavity::Tangential
        } else {
            chfi3d::define_connect_type(e, f1, f2, sin_tol)
        }
    };
    li.push(Interval::new(f, l, connect_type));
    Ok(())
}

/// `CheckMixedContinuity`: whether the faces meet convexly on one part of the edge and concavely on another.
///
/// Not faithful yet: it samples the normals itself instead of using `LocalAnalysis_SurfaceContinuity`, and leaves out
/// the
/// case of an edge that is closed on both faces.
pub fn check_mixed_continuity(edge: &Edge, f1: &Face, f2: &Face, ang_tol: f64) -> bool {
    if !matches!(bt::continuity_faces(edge, f1, f2), Continuity::C0) {
        return false;
    }
    let (Some(c1), first, last, _) = bt::curve_on_surface(edge, f1) else {
        return false;
    };
    let e2 = if f1.is_same(f2.as_shape()) {
        edge.reversed()
    } else {
        edge.clone()
    };
    let (Some(c2), _, _, _) = bt::curve_on_surface(&e2, f2) else {
        return false;
    };
    let (Some(surf1), _) = bt::surface(f1) else {
        return false;
    };
    let (Some(surf2), _) = bt::surface(f2) else {
        return false;
    };
    let (Ok(s1), Ok(s2)) = (GeomAdaptorSurface::new(&surf1), GeomAdaptorSurface::new(&surf2))
    else {
        return false;
    };

    let nb_samples = 23;
    let delta = (last - first) / ((nb_samples - 1) as f64);
    let mut has_convex = false;
    let mut has_concave = false;
    let mut nb_valid = 0usize;
    let gp_res = occt_gp::gp::resolution();

    for i in 0..nb_samples {
        let u = if i + 1 == nb_samples {
            last
        } else {
            first + (i as f64) * delta
        };
        let (Ok(p1), Ok(p2)) = (c1.value(u), c2.value(u)) else {
            continue;
        };
        let (Ok(d1), Ok(d2)) = (s1.d1(p1.x(), p1.y()), s2.d1(p2.x(), p2.y())) else {
            continue;
        };
        let mut n1 = d1.d1u.crossed(&d1.d1v);
        let mut n2 = d2.d1u.crossed(&d2.d1v);
        if n1.square_magnitude() <= gp_res || n2.square_magnitude() <= gp_res {
            continue;
        }
        let _ = n1.normalize();
        let _ = n2.normalize();
        nb_valid += 1;
        if let Ok(ang) = n1.angle(&n2) {
            if ang > ang_tol {
                let half_pi = std::f64::consts::FRAC_PI_2;
                let dist = d1.p.distance(&d2.p);
                has_convex = has_convex || dist > half_pi + ang_tol;
                has_concave = has_concave || dist < half_pi - ang_tol;
            }
        }
    }

    nb_valid >= nb_samples / 2 && has_convex && has_concave
}

/// `BuildAncestors`: the edges round each vertex and the faces round each edge, each once.
pub fn build_ancestors(s: &Shape, ma: &mut IndexedDataMapOfShapeListOfShape) {
    ma.clear();
    top_exp::map_shapes_and_unique_ancestors(s, ShapeEnum::Vertex, ShapeEnum::Edge, ma, false);
    top_exp::map_shapes_and_unique_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, ma, false);
}

/// `BRepOffset_Analyse`
#[derive(Clone, Default)]
pub struct Analyse {
    shape: Shape,
    angle: f64,
    offset: f64,
    /// Offset values of single faces.
    face_offset_map: DataMapOfShapeReal,
    done: bool,
    map_edge_type: DataMapOfShapeListOfInterval,
    ancestors: IndexedDataMapOfShapeListOfShape,
    /// Face: the edges replaced in it.
    replacement: DataMapOfShape<DataMapOfShapeShape>,
    /// Made from `ancestors` at the first question.
    descendants: RefCell<DataMapOfShapeListOfShape>,
    /// Faces that close the gap between tangent faces with different offset values.
    new_faces: Vec<Shape>,
    /// Edge: the face made from it; vertex: the edge.
    generated: DataMapOfShapeShape,
}

impl Analyse {
    pub fn new() -> Self {
        Self::default()
    }

    /// `angle`: up to which two faces count as tangent, in radians.
    pub fn from_shape(s: &Shape, angle: f64) -> Result<Self> {
        let mut a = Self::new();
        a.perform(s, angle)?;
        Ok(a)
    }

    /// `BRepOffset_Analyse::Perform`
    pub fn perform(&mut self, s: &Shape, angle: f64) -> Result<()> {
        self.shape = s.clone();
        self.new_faces.clear();
        self.generated.clear();
        self.replacement.clear();
        self.descendants.borrow_mut().clear();

        self.angle = angle;
        let sin_tol = angle.sin().abs();
        build_ancestors(s, &mut self.ancestors);

        let mut le_tang: Vec<Shape> = Vec::new();
        for x in Explorer::find(&s.oriented(Orientation::Forward), ShapeEnum::Edge) {
            let e = topods::edge(&x)?;
            if self.map_edge_type.is_bound(&e) {
                continue;
            }
            self.map_edge_type.bind(&e, ListOfInterval::new());
            let li = self.map_edge_type.change_find(&e)?;
            match self.ancestors.seek(&e).ok_or(Error::NoSuchObject("BRepOffset_Analyse::Ancestors"))?.as_slice() {
                [f1, f2] => {
                    edge_analyse(&e, &topods::face(f1)?, &topods::face(f2)?, sin_tol, li)?;
                    // Tangent faces with different offsets get a face between them.
                    if li.last().is_some_and(|i| i.kind() == TypeOfConcavity::Tangential) {
                        le_tang.push(x);
                    }
                }
                [f] => {
                    let f = topods::face(f)?;
                    let (u1, u2) = bt::range_on_face(&e, &f);
                    let ty = if occt_brepbuilder::tools::is_really_closed(&e, &f) {
                        TypeOfConcavity::Other
                    } else {
                        TypeOfConcavity::FreeBound
                    };
                    li.push(Interval::new(u1, u2, ty));
                }
                _ => {}
            }
        }
        self.treat_tangent_faces(&le_tang)?;
        self.done = true;
        Ok(())
    }

    /// `BRepOffset_Analyse::TreatTangentFaces`: puts a face between tangent faces with different offset values.
    pub fn treat_tangent_faces(&mut self, the_le: &[Shape]) -> Result<()> {
        if the_le.is_empty() || self.face_offset_map.is_empty() {
            return Ok(());
        }
        Err(NotImplemented("BRepOffset_Analyse::TreatTangentFaces"))
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `BRepOffset_Analyse::Type`: how the faces meet at the edge, along it.
    pub fn edge_type(&self, the_e: &Edge) -> Result<&[Interval]> {
        Ok(self.map_edge_type.find(the_e)?)
    }

    /// `BRepOffset_Analyse::Edges` of a vertex: its edges that have the type there. The list is emptied first.
    pub fn edges_of_vertex(&self, v: &Vertex, t: TypeOfConcavity, le: &mut Vec<Shape>) -> Result<()> {
        le.clear();
        for x in self.ancestors(v)? {
            let e = topods::edge(x)?;
            if let Some([first, .., last] | [first @ last]) = self.map_edge_type.seek(&e).map(Vec::as_slice) {
                let (v1, v2) = tool::edge_vertices(&e);
                if v1.is_same(v) && last.kind() == t {
                    le.push(x.clone());
                }
                if v2.is_same(v) && first.kind() == t {
                    le.push(x.clone());
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_Analyse::Edges` of a face: its edges that have the type somewhere. The list is emptied first.
    pub fn edges_of_face(&self, f: &Face, t: TypeOfConcavity, le: &mut Vec<Shape>) -> Result<()> {
        le.clear();
        for x in Explorer::find(f, ShapeEnum::Edge) {
            for i in self.edge_type(&topods::edge(&x)?)? {
                if i.kind() == t {
                    le.push(x.clone());
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_Analyse::TangentEdges`: the edges that go on from `edge` at the vertex without a corner. The list is
    /// emptied first, unless the edge has no tangent there.
    pub fn tangent_edges(&self, edge: &Edge, vertex: &Vertex, edges: &mut Vec<Shape>) -> Result<()> {
        let tangent = |e: &Edge| -> Result<Vec3> {
            let u = bt::parameter(vertex, e)?;
            let mut v = BRepAdaptorCurve::new(e)?.dn(u, 1)?;
            correct_orientation_of_tangent(&mut v, vertex, e);
            Ok(v)
        };
        let v_ref = tangent(edge)?;
        if v_ref.square_magnitude() < occt_gp::gp::resolution() {
            return Ok(());
        }
        edges.clear();
        for x in self.ancestors(vertex)? {
            if x.is_same(edge) {
                continue;
            }
            let v = tangent(&topods::edge(x)?)?;
            if v.square_magnitude() < occt_gp::gp::resolution() {
                continue;
            }
            if v.is_opposite(&v_ref, self.angle)? {
                edges.push(x.clone());
            }
        }
        Ok(())
    }

    pub fn has_ancestor(&self, the_s: &Shape) -> bool {
        self.ancestors.contains(the_s)
    }

    /// The faces round an edge, or the edges round a vertex.
    pub fn ancestors(&self, the_s: &Shape) -> Result<&[Shape]> {
        let l = self.ancestors.seek(the_s).ok_or(Error::NoSuchObject("BRepOffset_Analyse::Ancestors"))?;
        Ok(l)
    }

    /// `BRepOffset_Analyse::Explode`: the groups of faces that meet at edges of the type. The list is emptied first.
    pub fn explode(&self, list: &mut Vec<Shape>, t: TypeOfConcavity) -> Result<()> {
        self.explode_two(list, t, t)
    }

    /// `BRepOffset_Analyse::Explode` with two types.
    pub fn explode_two(&self, list: &mut Vec<Shape>, t1: TypeOfConcavity, t2: TypeOfConcavity) -> Result<()> {
        list.clear();
        let mut map = MapOfShape::new();
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            if map.add(&x) {
                let face = topods::face(&x)?;
                let co = Builder.make_compound();
                Builder.add(&co, &face)?;
                self.add_faces_two(&face, &co, &mut map, t1, t2)?;
                list.push(co.into_shape());
            }
        }
        Ok(())
    }

    /// `BRepOffset_Analyse::AddFaces`: adds to the compound the faces that can be reached from the face across edges of
    /// the
    /// type. `the_map`: the faces that have been met.
    pub fn add_faces(&self, face: &Face, co: &Compound, the_map: &mut MapOfShape, t: TypeOfConcavity) -> Result<()> {
        self.add_faces_two(face, co, the_map, t, t)
    }

    /// `BRepOffset_Analyse::AddFaces` with two types. C++ calls itself for each face; here a list of open faces does
    /// the
    /// same in the same order.
    pub fn add_faces_two(
        &self,
        face: &Face,
        co: &Compound,
        the_map: &mut MapOfShape,
        t1: TypeOfConcavity,
        t2: TypeOfConcavity,
    ) -> Result<()> {
        let edges_of = |f: &Shape| self.descendants(f, false).unwrap_or_default().into_iter();
        let mut open = vec![(face.as_shape().clone(), edges_of(face))];
        while let Some((face, edges)) = open.last_mut() {
            let Some(x) = edges.next() else {
                open.pop();
                continue;
            };
            let e = topods::edge(&x)?;
            if !self.edge_type(&e)?.first().is_some_and(|i| i.kind() == t1 || i.kind() == t2) {
                continue;
            }
            if let [first, last] = self.ancestors(&e)? {
                let f1 = if first.is_same(face) { last } else { first };
                if the_map.add(f1) {
                    Builder.add(co, f1)?;
                    open.push((f1.clone(), edges_of(f1)));
                }
            }
        }
        Ok(())
    }

    /// The offset of faces without a value of their own.
    pub fn set_offset_value(&mut self, the_offset: f64) {
        self.offset = the_offset;
    }

    /// The offsets of single faces.
    pub fn set_face_offset_map(&mut self, the_map: &DataMapOfShapeReal) {
        self.face_offset_map = the_map.clone();
    }

    /// The faces made between tangent faces.
    pub fn new_faces(&self) -> &[Shape] {
        &self.new_faces
    }

    /// The face made from the edge, or the edge made from the vertex. Null when there is none.
    pub fn generated(&self, the_s: &Shape) -> Shape {
        self.generated.seek(the_s).cloned().unwrap_or_default()
    }

    pub fn has_generated(&self, the_s: &Shape) -> bool {
        self.generated.is_bound(the_s)
    }

    /// The edge that took the place of `the_e` in the face, or `the_e` itself.
    pub fn edge_replacement(&self, the_f: &Face, the_e: &Edge) -> Result<Edge> {
        match self.replacement.seek(the_f).and_then(|m| m.seek(the_e)) {
            Some(e) => Ok(topods::edge(e)?),
            None => Ok(the_e.clone()),
        }
    }

    /// The edges of a face or the vertices of an edge, those of the added faces too. C++ default: `the_update` = false.
    pub fn descendants(&self, the_s: &Shape, the_update: bool) -> Option<Vec<Shape>> {
        let mut descendants = self.descendants.borrow_mut();
        if descendants.is_empty() || the_update {
            descendants.clear();
            for (ss, la) in self.ancestors.iter() {
                for sa in la {
                    let ld = descendants.bound_or_default(sa);
                    // NCollection_List::Contains compares the orientation too.
                    if !ld.contains(ss) {
                        ld.push(ss.clone());
                    }
                }
            }
        }
        descendants.seek(the_s).cloned()
    }

    pub fn clear(&mut self) {
        self.done = false;
        self.shape = Shape::default();
        self.map_edge_type.clear();
        self.ancestors.clear();
        self.face_offset_map.clear();
        self.replacement.clear();
        self.descendants.borrow_mut().clear();
        self.new_faces.clear();
        self.generated.clear();
    }
}
