// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Analyse.{hxx,cxx}`: how the faces of a shape meet at its edges: convex, concave, tangent, free.

use std::cell::RefCell;
use std::f64::consts::FRAC_PI_2;

use occt_bop::tools::make_connexity_blocks_raw;
use occt_bopds::boptools::algo_tools_3d::NearEdge;
use occt_bopds::AlgoTools3D;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder2::local_analysis::{Limits, SurfaceContinuity};
use occt_fillet::chfi3d::ch_fi3d;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{GeomCurve, HSurface, Shape as Cont, SurfaceType};
use occt_gp::{Dir, Pnt, Vec3};
use occt_inttools::Context;
use occt_prim::prism::MakePrism;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{
    top_exp, topods, Builder, Compound, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape,
    MapOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::enums::TypeOfConcavity;
use crate::error::{Error, Result};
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
            ch_fi3d::define_connect_type(e, f1, f2, sin_tol, false)?
        }
    } else {
        let is_spline = |t| t == SurfaceType::BSplineSurface || t == SurfaceType::BezierSurface;
        if is_spline(surf_type1) && is_spline(surf_type2) && check_mixed_continuity(e, f1, f2, 0.1)? {
            TypeOfConcavity::Mixed
        } else if ch_fi3d::is_tangent_faces(e, f1, f2, Cont::G1)? {
            TypeOfConcavity::Tangential
        } else {
            ch_fi3d::define_connect_type(e, f1, f2, sin_tol, false)?
        }
    };
    li.push(Interval::new(f, l, connect_type));
    Ok(())
}

/// The two pcurves of the edge between two faces, their range, and the two surfaces. Nothing when one is missing.
struct EdgeOnFaces {
    c2d1: HCurve2d,
    c2d2: HCurve2d,
    first: f64,
    last: f64,
    surf1: HSurface,
    surf2: HSurface,
}

impl EdgeOnFaces {
    fn new(the_edge: &Edge, the_face1: &Face, the_face2: &Face) -> Result<Option<Self>> {
        let one;
        let two;
        if !the_face1.is_same(the_face2)
            && bt::is_closed_on_face(the_edge, the_face1)
            && bt::is_closed_on_face(the_edge, the_face2)
        {
            // A seam of both faces: the edge as it stands in the first face, and turned round in the second.
            let a_face1 = the_face1.oriented(Orientation::Forward);
            let Some(an_edge) = Explorer::find(&a_face1, ShapeEnum::Edge).find(|e| e.is_same(the_edge)) else {
                return Ok(None);
            };
            let an_edge = topods::edge(&an_edge)?;
            one = bt::curve_on_surface(&an_edge, &a_face1);
            two = bt::curve_on_surface(&an_edge.reversed(), &the_face2.oriented(Orientation::Forward));
        } else {
            one = bt::curve_on_surface(the_edge, the_face1);
            // A seam between a face and itself: the other pcurve.
            let ee = if the_face1.is_same(the_face2) { the_edge.reversed() } else { the_edge.clone() };
            two = bt::curve_on_surface(&ee, the_face2);
        }
        let (Some(c2d1), Some(c2d2)) = (one.0, two.0) else {
            return Ok(None);
        };
        let (Some(surf1), Some(surf2)) = (bt::surface_transformed(the_face1)?, bt::surface_transformed(the_face2)?)
        else {
            return Ok(None);
        };
        Ok(Some(Self { c2d1, c2d2, first: two.1, last: two.2, surf1, surf2 }))
    }

    /// The continuity of the surfaces at a parameter of the edge.
    fn continuity(&self, par: f64, order: Cont, tol_c0: f64, ang_tol: f64) -> Result<SurfaceContinuity> {
        let limits = Limits {
            eps_nul: 0.001,
            eps_c0: tol_c0,
            eps_c1: ang_tol,
            eps_c2: ang_tol,
            eps_g1: ang_tol,
            ..Limits::default()
        };
        Ok(SurfaceContinuity::on_curves(&self.c2d1, &self.c2d2, par, &self.surf1, &self.surf2, order, limits)?)
    }
}

/// `CheckMixedContinuity`: whether the faces meet convexly on one part of the edge and concavely on another.
pub fn check_mixed_continuity(the_edge: &Edge, the_face1: &Face, the_face2: &Face, the_ang_tol: f64) -> Result<bool> {
    // More than C0 is known to hold along the whole edge. C0 is what stands there when nobody looked.
    if bt::continuity_faces(the_edge, the_face1, the_face2) > Continuity::C0 {
        return Ok(false);
    }
    let tol_c0 = f64::max(0.001, 1.5 * bt::tolerance_edge(the_edge));
    let Some(on) = EdgeOnFaces::new(the_edge, the_face1, the_face2)? else {
        return Ok(false);
    };
    const NB_SAMPLES: i32 = 23;
    let a_delta = (on.last - on.first) / f64::from(NB_SAMPLES - 1);
    let mut a_has_convex = false;
    let mut a_has_concave = false;
    let mut a_nb_valid = 0;
    for i in 1..=NB_SAMPLES {
        let a_par = if i == NB_SAMPLES { on.last } else { on.first + f64::from(i - 1) * a_delta };
        let a_cont = on.continuity(a_par, Cont::G1, tol_c0, the_ang_tol)?;
        if !a_cont.is_done() {
            continue;
        }
        a_nb_valid += 1;
        if !a_cont.is_g1()? && (!a_has_convex || !a_has_concave) {
            // C++ compares the distance of the surfaces with a right angle.
            let an_angle = a_cont.c0_value()?;
            a_has_convex = a_has_convex || an_angle > FRAC_PI_2 + the_ang_tol;
            a_has_concave = a_has_concave || an_angle < FRAC_PI_2 - the_ang_tol;
        }
    }
    Ok(a_nb_valid >= NB_SAMPLES / 2 && a_has_convex && a_has_concave)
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

    /// The offset of the face `f`, without its sign.
    fn offset_of(&self, f: &Shape) -> f64 {
        self.face_offset_map.seek(f).map_or(self.offset, |v| v.abs())
    }

    /// `BRepOffset_Analyse::TreatTangentFaces`: puts a face between tangent faces with different offset values, as high
    /// as the larger one. `the_le`: the tangent edges. From then on the larger one meets the new face at the upper edge
    /// of that, and the smaller one meets it at the old edge.
    pub fn treat_tangent_faces(&mut self, the_le: &[Shape]) -> Result<()> {
        const NAME: &str = "BRepOffset_Analyse::TreatTangentFaces";
        if the_le.is_empty() || self.face_offset_map.is_empty() {
            return Ok(());
        }
        // The edges between faces with different values, with the larger one.
        let a_ce_tangent = Builder.make_compound();
        let mut an_edge_offset_map = DataMapOfShapeReal::new();
        // Vertices with three edges, and the edge there of the face with the smaller value.
        let mut a_dmv_emin = DataMapOfShapeShape::new();
        for a_e in the_le {
            let a_la = self.ancestors(a_e)?;
            let (Some(a_f1), Some(a_f2)) = (a_la.first(), a_la.last()) else {
                continue;
            };
            let (val1, val2) = (self.offset_of(a_f1), self.offset_of(a_f2));
            if val1 == val2 {
                continue;
            }
            Builder.add(&a_ce_tangent, a_e)?;
            an_edge_offset_map.bind(a_e, val1.max(val2));
            let a_f_min = if val1 < val2 { a_f1 } else { a_f2 };
            for a_v in TIterator::of(a_e) {
                if self.ancestors(&a_v)?.len() != 3 {
                    continue;
                }
                for a_e_min in Explorer::find(a_f_min, ShapeEnum::Edge) {
                    if !a_e_min.is_same(a_e) && TIterator::of(&a_e_min).any(|v| a_v.is_same(&v)) {
                        a_dmv_emin.bind(&a_v, a_e_min);
                    }
                }
            }
        }
        if an_edge_offset_map.is_empty() {
            return Ok(());
        }

        // Vertex: the faces there that lie beside an edge that is not tangent.
        let mut a_dmvf_anc = DataMapOfShapeListOfShape::new();
        for a_e in the_le {
            if !an_edge_offset_map.is_bound(a_e) {
                continue;
            }
            let mut a_m_fence = MapOfShape::new();
            for f in self.ancestors(a_e)? {
                a_m_fence.add(f);
            }
            for a_v in TIterator::of(a_e) {
                let mut a_lfa = Vec::new();
                for a_ea in self.ancestors(&a_v)? {
                    let of_interest = |l: &ListOfInterval| {
                        l.first().is_some_and(|i| i.kind() != TypeOfConcavity::Tangential)
                    };
                    if !self.map_edge_type.seek(a_ea).is_some_and(of_interest) {
                        continue;
                    }
                    for a_fa in self.ancestors(a_ea)? {
                        if a_m_fence.add(a_fa) {
                            a_lfa.push(a_fa.clone());
                        }
                    }
                }
                a_dmvf_anc.bind(&a_v, a_lfa);
            }
        }

        let mut a_ctx = Context::new();
        let a_sin_tol = self.angle.sin().abs();
        let (a_lcb, _) = make_connexity_blocks_raw(&a_ce_tangent, ShapeEnum::Vertex, ShapeEnum::Edge);
        for a_cb in &a_lcb {
            // The edges of a block whose normals have the same direction are swept together.
            let mut a_m_fence = MapOfShape::new();
            for (i, a_e1) in a_cb.iter().enumerate() {
                if !a_m_fence.add(a_e1) {
                    continue;
                }
                let a_block = Builder.make_compound();
                Builder.add(&a_block, &a_e1.oriented(Orientation::Forward))?;
                let mut an_offset = *an_edge_offset_map.find(a_e1)?;
                let mut normal = |e: &Shape| -> Result<Dir> {
                    let f = self.ancestors(e)?.first().ok_or(Error::NoSuchObject(NAME))?;
                    Ok(AlgoTools3D::get_normal_to_face_on_edge(&topods::edge(e)?, &topods::face(f)?, &mut a_ctx)?)
                };
                let a_dn1 = normal(a_e1)?;
                for a_e2 in &a_cb[i + 1..] {
                    if a_m_fence.contains(a_e2) {
                        continue;
                    }
                    let a_dn2 = normal(a_e2)?;
                    if a_dn1.xyz().crossed(a_dn2.xyz()).modulus() < a_sin_tol {
                        Builder.add(&a_block, &a_e2.oriented(Orientation::Forward))?;
                        a_m_fence.add(a_e2);
                        an_offset = an_offset.max(*an_edge_offset_map.find(a_e2)?);
                    }
                }
                let a_v = Vec3::from_dir(&a_dn1).multiplied(an_offset);
                let mut a_mp = MakePrism::new(&a_block, &a_v, false, true)?;
                let a_prism = a_mp.shape.clone();
                let mut a_prism_ancestors = IndexedDataMapOfShapeListOfShape::new();
                top_exp::map_shapes_and_ancestors(
                    &a_prism,
                    ShapeEnum::Edge,
                    ShapeEnum::Face,
                    &mut a_prism_ancestors,
                );
                top_exp::map_shapes_and_ancestors(
                    &a_prism,
                    ShapeEnum::Vertex,
                    ShapeEnum::Edge,
                    &mut a_prism_ancestors,
                );
                for a_e in TIterator::of(&a_block) {
                    self.insert_face(
                        &topods::edge(&a_e)?,
                        &mut a_mp,
                        &a_prism_ancestors,
                        &a_dmv_emin,
                        &a_dmvf_anc,
                        a_sin_tol,
                        &mut a_ctx,
                    )?;
                }
            }
        }
        Ok(())
    }

    /// The part of `treat_tangent_faces` for one edge: puts the face that the prism `a_mp` made from `a_e` into the
    /// maps.
    fn insert_face(
        &mut self,
        a_e: &Edge,
        a_mp: &mut MakePrism,
        a_prism_ancestors: &IndexedDataMapOfShapeListOfShape,
        a_dmv_emin: &DataMapOfShapeShape,
        a_dmvf_anc: &DataMapOfShapeListOfShape,
        a_sin_tol: f64,
        a_ctx: &mut Context,
    ) -> Result<()> {
        const NAME: &str = "BRepOffset_Analyse::TreatTangentFaces";
        const MISSING: Error = Error::NoSuchObject(NAME);
        let mut a_f_new = topods::face(a_mp.generated(a_e)?.first().ok_or(MISSING)?)?;
        let a_la = self.ancestors(a_e)?;
        let (a_f1, a_f2) = (a_la.first().ok_or(MISSING)?.clone(), a_la.last().ok_or(MISSING)?.clone());
        let (a_f_to_remove, a_f_opposite) =
            if self.offset_of(&a_f1) > self.offset_of(&a_f2) { (a_f1, a_f2) } else { (a_f2, a_f1) };
        let (a_f_to_remove, a_f_opposite) = (topods::face(&a_f_to_remove)?, topods::face(&a_f_opposite)?);

        // The normal of the new face points to the face with the smaller value.
        let a_dn = AlgoTools3D::get_normal_to_face_on_edge(a_e, &a_f_new, a_ctx)?;
        let a_e_in_f = Explorer::find(&a_f_opposite, ShapeEnum::Edge).find(|e| a_e.is_same(e)).ok_or(MISSING)?;
        let a_e_in_f = topods::edge(&a_e_in_f)?;
        let (a_c3d, f, l) = bt::curve_transformed(&a_e_in_f)?;
        let a_p_on_e = a_c3d.ok_or(Error::NullObject(NAME))?.value((f + l) / 2.0)?;
        let near = AlgoTools3D::point_near_edge_step(&a_e_in_f, &a_f_opposite, (f + l) / 2.0, 1.0e-5, a_ctx)?;
        let a_p_in_f = match near {
            NearEdge::In(_, p) | NearEdge::Out(_, p) => p,
            NearEdge::NoCurve => Pnt::default(),
        };
        if Vec3::from_points(&a_p_on_e, &a_p_in_f).dot(&Vec3::from_dir(&a_dn)) < 0.0 {
            a_f_new = a_f_new.reversed();
        }

        // The new face takes the place of the one with the larger value at the edge.
        let a_la = self.ancestors.change_seek(a_e).ok_or(MISSING)?;
        if let Some(i) = a_la.iter().position(|x| x.is_same(&a_f_to_remove)) {
            a_la.remove(i);
        }
        a_la.push(a_f_new.as_shape().clone());
        let mut li = ListOfInterval::new();
        edge_analyse(a_e, &a_f_opposite, &a_f_new, a_sin_tol, &mut li)?;
        self.map_edge_type.bind(a_e, li);

        // The edges made from its vertices.
        let mut a_f_new_edge_map = MapOfShape::new();
        a_f_new_edge_map.add(a_e);
        let orientation_in = |e: &Shape, v: &Shape| {
            TIterator::of(e).find(|x| x.is_same(v)).map_or(Orientation::Forward, |x| x.orientation())
        };
        let as_in = |s: &Shape, e: Shape| Explorer::find(s, ShapeEnum::Edge).find(|x| x.is_same(&e)).unwrap_or(e);
        for a_v in TIterator::of(a_e) {
            let a_eg = a_mp.generated(&a_v)?.first().ok_or(MISSING)?.clone();
            self.generated.bind(&a_v, a_eg.clone());
            let mut a_eg = as_in(&a_f_new, a_eg);
            let p_sa = a_dmvf_anc.seek(&a_v);
            if let (Some(a_e_min), Some([f])) = (a_dmv_emin.seek(&a_v), p_sa.map(Vec::as_slice)) {
                // The edge has to go on from the edge of its other face.
                let a_e_min = as_in(f, a_e_min.clone());
                if orientation_in(&a_eg, &a_v) == orientation_in(&a_e_min, &a_v) {
                    a_eg.reverse();
                }
            }
            let a_lva = self.ancestors.change_seek(&a_v).ok_or(MISSING)?;
            // NCollection_List::Contains compares the orientation too.
            if !a_lva.contains(&a_eg) {
                a_lva.push(a_eg.clone());
            }
            a_f_new_edge_map.add(&a_eg);

            let i = self.ancestors.add(&a_eg, a_prism_ancestors.seek(&a_eg).ok_or(MISSING)?.clone());
            let a_lega = self.ancestors.change_from_index(i);
            if let Some(l) = p_sa {
                a_lega.extend_from_slice(l);
            }
            let mut li = ListOfInterval::new();
            if let [f1, f2] = a_lega.as_slice() {
                edge_analyse(&topods::edge(&a_eg)?, &topods::face(f1)?, &topods::face(f2)?, a_sin_tol, &mut li)?;
            }
            self.map_edge_type.bind(&a_eg, li);
        }

        // The upper edge takes the place of the old one in the face with the larger value.
        let mut a_e_opposite =
            Explorer::find(&a_f_new, ShapeEnum::Edge).find(|e| !a_f_new_edge_map.contains(e)).ok_or(MISSING)?;
        if let Some(e) = Explorer::find(&a_f_to_remove, ShapeEnum::Edge).find(|e| a_e.is_same(e)) {
            if occt_bop::tools::is_split_to_reverse(&a_e_opposite, &e, a_ctx).0 {
                a_e_opposite.reverse();
            }
        }
        let a_lf_opposite = vec![a_f_new.as_shape().clone(), a_f_to_remove.as_shape().clone()];
        self.ancestors.add(&a_e_opposite, a_lf_opposite);
        let mut li = ListOfInterval::new();
        edge_analyse(&topods::edge(&a_e_opposite)?, &a_f_new, &a_f_to_remove, a_sin_tol, &mut li)?;
        self.map_edge_type.bind(&a_e_opposite, li);
        self.replacement.bound_or_default(&a_f_to_remove).bind(a_e, a_e_opposite.clone());
        for a_v in TIterator::of(&a_e_opposite) {
            self.ancestors.add(&a_v, a_prism_ancestors.seek(&a_v).ok_or(MISSING)?.clone());
        }
        self.new_faces.push(a_f_new.as_shape().clone());
        self.generated.bind(a_e, a_f_new.into_shape());
        Ok(())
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
    /// the type. `the_map`: the faces that have been met.
    pub fn add_faces(&self, face: &Face, co: &Compound, the_map: &mut MapOfShape, t: TypeOfConcavity) -> Result<()> {
        self.add_faces_two(face, co, the_map, t, t)
    }

    /// `BRepOffset_Analyse::AddFaces` with two types. C++ calls itself for each face; here a list of open faces does
    /// the same in the same order.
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
            occt_parallel::tick();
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
