// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset.{hxx,cxx}`: the offset of a shell or a solid, and the solid between a shell and its offset.
//! `BRepOffset_MakeOffset_1.cxx` is `make_offset_1`.
//!
//! `make_offset_shape` and `make_thick_solid` show the order of the steps. A step that is not ported stops them with
//! `NotImplemented`.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_bop::Builder as BopBuilder;
use occt_brepalgo::{AsDes, HAsDes, Image};
use occt_geom::{HCurve, HSurface};
use occt_gp::{precision, Pln, Pnt};
use occt_sewing::{Quilt, Sewing};
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, Compound, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape,
    IndexedMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum, Solid, State, Vertex,
};

use crate::analyse::Analyse;
use crate::enums::{JoinType, OffsetMode, TypeOfConcavity};
use crate::error::{Error::NotImplemented, OffsetError, Result};
use crate::inter3d::Inter3d;
use crate::make_loops::MakeLoops;
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeOffset, DataMapOfShapeReal, DataMapOfShapeShape};
use crate::tool;

/// `BRepOffset_MakeOffset`. The fields are the members of the C++ class, in its order.
pub struct MakeOffset {
    offset: f64,
    tol: f64,
    initial_shape: Shape,
    /// The shape without the closing faces.
    shape: Shape,
    /// The faces of `shape`, with plane faces in place of those that are flat within the tolerance.
    face_comp: Compound,
    mode: OffsetMode,
    is_linearization_allowed: bool,
    inter: bool,
    self_inter: bool,
    join: JoinType,
    thickening: bool,
    remove_int_edges: bool,
    face_offset: DataMapOfShapeReal,
    faces: IndexedMapOfShape,
    original_faces: IndexedMapOfShape,
    analyse: Analyse,
    offset_shape: Shape,
    init_offset_face: Image,
    init_offset_edge: Image,
    image_offset: Image,
    image_vv: Image,
    walls: Vec<Shape>,
    as_des: HAsDes,
    edge_int_edges: DataMapOfShapeListOfShape,
    done: bool,
    error: OffsetError,
    make_loops: MakeLoops,
    /// Bad walls of a thick solid are repaired by sewing.
    is_perform_sewing: bool,
    is_planar: bool,
    bad_shape: Shape,
    face_planface_map: DataMapOfShapeShape,
    generated: Vec<Shape>,
    /// The subshapes of the result.
    res_map: MapOfShape,
}

impl Default for MakeOffset {
    fn default() -> Self {
        Self::new()
    }
}

impl MakeOffset {
    /// The members that C++ leaves unset have the values of the enums' zero.
    pub fn new() -> Self {
        Self {
            offset: 0.0,
            tol: 0.0,
            initial_shape: Shape::default(),
            shape: Shape::default(),
            face_comp: Compound::default(),
            mode: OffsetMode::Skin,
            is_linearization_allowed: true,
            inter: false,
            self_inter: false,
            join: JoinType::Arc,
            thickening: false,
            remove_int_edges: false,
            face_offset: DataMapOfShape::new(),
            faces: IndexedMapOfShape::new(),
            original_faces: IndexedMapOfShape::new(),
            analyse: Analyse::new(),
            offset_shape: Shape::default(),
            init_offset_face: Image::new(),
            init_offset_edge: Image::new(),
            image_offset: Image::new(),
            image_vv: Image::new(),
            walls: Vec::new(),
            as_des: AsDes::new(),
            edge_int_edges: DataMapOfShape::new(),
            done: false,
            error: OffsetError::NoError,
            make_loops: MakeLoops::new(),
            is_perform_sewing: false,
            is_planar: false,
            bad_shape: Shape::default(),
            face_planface_map: DataMapOfShape::new(),
            generated: Vec::new(),
            res_map: MapOfShape::new(),
        }
    }

    /// The constructor that computes the offset shape at once.
    pub fn from_shape(
        s: &Shape,
        offset: f64,
        tol: f64,
        mode: OffsetMode,
        inter: bool,
        self_inter: bool,
        join: JoinType,
        thickening: bool,
        remove_int_edges: bool,
    ) -> Result<Self> {
        let mut m = Self::new();
        m.initialize(s, offset, tol, mode, inter, self_inter, join, thickening, remove_int_edges);
        m.make_offset_shape()?;
        Ok(m)
    }

    /// `BRepOffset_MakeOffset::Initialize`. C++ defaults: `mode` = Skin, `inter`, `self_inter` = false, `join` = Arc,
    /// `thickening`, `remove_int_edges` = false.
    pub fn initialize(
        &mut self,
        s: &Shape,
        offset: f64,
        tol: f64,
        mode: OffsetMode,
        inter: bool,
        self_inter: bool,
        join: JoinType,
        thickening: bool,
        remove_int_edges: bool,
    ) {
        self.offset = offset;
        self.initial_shape = s.clone();
        self.shape = s.clone();
        self.tol = tol;
        self.mode = mode;
        self.inter = inter;
        self.self_inter = self_inter;
        self.join = join;
        self.thickening = thickening;
        self.remove_int_edges = remove_int_edges;
        self.is_linearization_allowed = true;
        self.done = false;
        self.is_perform_sewing = false;
        self.is_planar = false;
        self.clear();
    }

    pub fn clear(&mut self) {
        self.offset_shape = Shape::default();
        self.init_offset_face.clear();
        self.init_offset_edge.clear();
        self.image_offset.clear();
        self.image_vv.clear();
        self.faces.clear();
        self.original_faces.clear();
        self.face_offset.clear();
        self.edge_int_edges.clear();
        self.as_des.clear();
        self.done = false;
        self.generated.clear();
        self.res_map.clear();
    }

    /// Whether faces that are flat within the tolerance may become plane faces.
    pub fn allow_linearization(&mut self, the_is_allowed: bool) {
        self.is_linearization_allowed = the_is_allowed;
    }

    /// Adds a closing face: it gets no parallel face, but bounds the result.
    pub fn add_face(&mut self, f: &Face) {
        self.original_faces.add(f);
    }

    /// Gives the face `f` an offset of its own.
    pub fn set_offset_on_face(&mut self, f: &Face, off: f64) {
        self.face_offset.bind(f, off);
    }

    fn set_faces(&mut self) -> Result<()> {
        for ii in 1..=self.original_faces.extent() {
            let mut face = self.original_faces.find_key(ii).clone();
            if let Some(planface) = self.face_planface_map.seek(&face) {
                face = planface.clone();
            }
            self.faces.add(&face);
            self.init_offset_face.set_root(&face);
            self.init_offset_face.bind(&face, &face)?;
            self.image_offset.set_root(&face);
        }
        Ok(())
    }

    fn set_faces_with_offset(&mut self) {
        for (face, planface) in self.face_planface_map.iter() {
            if let Some(&offset) = self.face_offset.seek(face) {
                self.face_offset.unbind(face);
                self.face_offset.bind(planface, offset);
            }
        }
    }

    /// `BRepOffset_MakeOffset::MakeOffsetShape`: computes the parallel shell. Ask `is_done` and `error` afterwards.
    pub fn make_offset_shape(&mut self) -> Result<()> {
        self.done = false;
        // Does the shape consist of plane faces only?
        self.is_planar = self.is_planar()?;
        self.set_faces()?;
        self.set_faces_with_offset();
        self.build_face_comp()?;
        // The shape without the closing faces.
        if !self.faces.is_empty() {
            remove_corks(&mut self.shape, &mut self.original_faces)?;
            let mut face_comp = self.face_comp.as_shape().clone();
            remove_corks(&mut face_comp, &mut self.faces)?;
            self.face_comp = topods::compound(&face_comp)?;
        }
        if !self.check_input_data()? || self.error != OffsetError::NoError {
            return Ok(());
        }
        self.error = OffsetError::NoError;
        let side = if self.offset < 0.0 { State::Out } else { State::In };
        eval_max(&self.shape, &mut self.tol)?;
        let tol_angle_coeff = cmin(self.tol / ((self.offset * 0.5).abs() + precision::confusion()), 1.0);
        let tol_angle = 4.0 * tol_angle_coeff.asin();
        if self.join == JoinType::Intersection && self.inter && self.is_planar {
            self.analyse.set_offset_value(self.offset);
            self.analyse.set_face_offset_map(&self.face_offset);
        }
        self.analyse.perform(&self.face_comp, tol_angle)?;
        for e in Explorer::find(&self.face_comp, ShapeEnum::Edge) {
            if self.analyse.edge_type(&topods::edge(&e)?)?.last().is_some_and(|i| i.kind() == TypeOfConcavity::Mixed) {
                self.error = OffsetError::MixedConnectivity;
                return Ok(());
            }
        }
        self.update_face_offset()?;
        match self.join {
            JoinType::Arc => self.build_offset_by_arc()?,
            JoinType::Intersection => self.build_offset_by_inter()?,
            JoinType::Tangent => {}
        }
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        // Intersection in space.
        let mut inter = Inter3d::new(&self.as_des, side, self.tol);
        self.intersection_3d(&mut inter)?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        // Intersection in the faces.
        if !inter.touched.is_empty() {
            self.intersection_2d(&inter.touched, &inter.new_edges)?;
            if self.error != OffsetError::NoError {
                return Ok(());
            }
        }
        // The faces that were cut.
        self.make_loops(&mut inter.touched)?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        // The faces that were not cut, but have an edge with one that was.
        if !inter.touched.is_empty() {
            self.make_faces(&mut inter.touched)?;
            if self.error != OffsetError::NoError {
                return Ok(());
            }
        }
        if self.thickening {
            self.make_missing_walls()?;
            if self.error != OffsetError::NoError {
                return Ok(());
            }
        }
        self.make_shells()?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        if self.offset_shape.is_null() {
            self.done = false;
            return Ok(());
        }
        self.select_shells()?;
        if self.remove_int_edges {
            self.remove_internal_edges()?;
        }
        self.encode_regularity()?;
        self.replace_roots()?;
        self.make_solid()?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        if !self.offset_shape.is_null() {
            if self.thickening {
                update_tolerance(&self.offset_shape, &self.faces, &self.shape)?;
            } else {
                update_tolerance(&self.offset_shape, &self.faces, &Shape::default())?;
            }
            occt_brepbuilder::brep_lib::update_tolerances(&self.offset_shape, false)?;
        }
        self.correct_conical_faces()?;
        if self.thickening && self.is_perform_sewing {
            let mut sew = Sewing::new(self.tol, true, true, true, false);
            sew.add(&self.offset_shape)?;
            sew.perform()?;
            self.offset_shape = sew.sewed_shape().clone();
            // The shape is expected to be closed after sewing.
            self.offset_shape.set_closed(true);
            self.make_solid()?;
            if self.error != OffsetError::NoError {
                return Ok(());
            }
        }
        self.done = true;
        Ok(())
    }

    /// `BRepOffset_MakeOffset::MakeThickSolid`: computes the solid between the shell and its parallel shell. Ask
    /// `is_done`
    /// and `error` afterwards.
    pub fn make_thick_solid(&mut self) -> Result<()> {
        self.make_offset_shape()?;
        if !self.done {
            return Ok(());
        }
        // The solid of the initial shell and the parallel shell, bounded by the closing faces.
        if !self.faces.is_empty() {
            let b = Builder;
            let mut nb_f = self.faces.extent();
            let res = b.make_solid();
            let mut glue = Quilt::new();
            for f in Explorer::find(&self.shape, ShapeEnum::Face) {
                nb_f += 1;
                glue.add(&f)?;
            }
            let mut ya_result = false;
            if !self.offset_shape.is_null() {
                for f in Explorer::find(&self.offset_shape, ShapeEnum::Face) {
                    ya_result = true;
                    glue.add(&f.reversed())?;
                }
            }
            if !ya_result {
                self.done = false;
                self.error = OffsetError::UnknownError;
                return Ok(());
            }
            self.offset_shape = glue.shells()?;
            for s in Explorer::find(&self.offset_shape, ShapeEnum::Shell) {
                b.add(&res, &s)?;
            }
            res.set_closed(true);
            self.offset_shape = res.into_shape();
            // A thick solid has more faces than the initial one.
            let nb_of = Explorer::find(&self.offset_shape, ShapeEnum::Face).count();
            if nb_of < nb_f {
                self.done = false;
                self.error = OffsetError::UnknownError;
                return Ok(());
            }
            if nb_of == nb_f {
                self.offset = 0.0;
            }
        }
        if self.offset > 0.0 {
            self.offset_shape.reverse();
        }
        self.done = true;
        Ok(())
    }

    pub fn get_analyse(&self) -> &Analyse {
        &self.analyse
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    pub fn error(&self) -> OffsetError {
        self.error
    }

    /// The result. (The field `shape` is what is left of the input.)
    #[allow(clippy::misnamed_getters)]
    pub fn shape(&self) -> &Shape {
        &self.offset_shape
    }

    pub fn init_shape(&self) -> &Shape {
        &self.initial_shape
    }

    /// Links each face to its offset faces.
    pub fn offset_faces_from_shapes(&self) -> &Image {
        &self.init_offset_face
    }

    pub fn get_join_type(&self) -> JoinType {
        self.join
    }

    /// Links each edge to its offset edges.
    pub fn offset_edges_from_shapes(&self) -> &Image {
        &self.init_offset_edge
    }

    pub fn closing_faces(&self) -> &IndexedMapOfShape {
        &self.original_faces
    }

    /// The shape in which `check_input_data` found a fault.
    pub fn get_bad_shape(&self) -> &Shape {
        &self.bad_shape
    }

    /// `BRepOffset_MakeOffset::MakeOffsetFaces`
    pub fn make_offset_faces(&mut self, the_map_sf: &mut DataMapOfShapeOffset) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::MakeOffsetFaces"))
    }

    /// `BRepOffset_MakeOffset::BuildOffsetByInter`
    pub fn build_offset_by_inter(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::BuildOffsetByInter"))
    }

    /// `BRepOffset_MakeOffset::ReplaceRoots`: puts the original faces and edges in place of the artificial ones in the
    /// images of the initial shape.
    fn replace_roots(&mut self) -> Result<()> {
        let mut view = MapOfShape::new();
        // C++ explores the edges of the edges found here, which are the edges themselves.
        for f in Explorer::find(&self.face_comp, ShapeEnum::Edge) {
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                if !view.add(&e) {
                    continue;
                }
                let f_gen = self.analyse.generated(&e);
                if f_gen.is_null() {
                    continue;
                }
                self.init_offset_face.replace_root(&f_gen, &e)?;
                for v in topods::Iterator::of(&e) {
                    if !view.add(&v) {
                        continue;
                    }
                    let e_gen = self.analyse.generated(&v);
                    if e_gen.is_null() {
                        continue;
                    }
                    self.init_offset_edge.replace_root(&e_gen, &v)?;
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::BuildFaceComp`: puts the faces to work on into one compound, plane faces in place of
    /// those
    /// they stand for.
    fn build_face_comp(&mut self) -> Result<()> {
        let bb = Builder;
        self.face_comp = bb.make_compound();
        for f in Explorer::find(&self.shape, ShapeEnum::Face) {
            let or = f.orientation();
            let f = self.face_planface_map.seek(&f).unwrap_or(&f);
            bb.add(&self.face_comp, &f.oriented(or))?;
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::BuildOffsetByArc`
    pub fn build_offset_by_arc(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::BuildOffsetByArc"))
    }

    /// `BRepOffset_MakeOffset::SelfInter` throws in C++ too; nothing calls it.
    pub fn self_inter(&mut self, modif: &mut MapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::SelfInter"))
    }

    /// `BRepOffset_MakeOffset::ToContext`
    pub fn to_context(&mut self, map_sf: &mut DataMapOfShapeOffset) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::ToContext"))
    }

    /// `BRepOffset_MakeOffset::UpdateFaceOffset`: gives the faces tangent to a face with an offset of its own the same
    /// offset.
    fn update_face_offset(&mut self) -> Result<()> {
        let mut m = MapOfShape::new();
        let copied_map = self.face_offset.clone();
        let rt = if self.offset < 0.0 { TypeOfConcavity::Concave } else { TypeOfConcavity::Convex };
        let build = Builder;
        for (s, &cur_offset) in copied_map.iter() {
            let f = topods::face(s)?;
            if !m.add(&f) {
                continue;
            }
            let co = build.make_compound();
            let mut dummy = MapOfShape::new();
            build.add(&co, &f)?;
            if self.join == JoinType::Arc {
                self.analyse.add_faces_two(&f, &co, &mut dummy, TypeOfConcavity::Tangential, rt)?;
            } else {
                self.analyse.add_faces(&f, &co, &mut dummy, TypeOfConcavity::Tangential)?;
            }
            for ff in Explorer::find(&co, ShapeEnum::Face) {
                if !m.add(&ff) {
                    continue;
                }
                self.face_offset.unbind(&ff);
                self.face_offset.bind(&ff, cur_offset);
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::CorrectConicalFaces`
    pub fn correct_conical_faces(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::CorrectConicalFaces"))
    }

    /// `BRepOffset_MakeOffset::Intersection3D`
    pub fn intersection_3d(&mut self, inter: &mut Inter3d) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::Intersection3D"))
    }

    /// `BRepOffset_MakeOffset::Intersection2D`
    pub fn intersection_2d(&mut self, modif: &IndexedMapOfShape, new_edges: &IndexedMapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::Intersection2D"))
    }

    /// `BRepOffset_MakeOffset::MakeLoops`
    pub fn make_loops(&mut self, modif: &mut IndexedMapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::MakeLoops"))
    }

    /// `BRepOffset_MakeOffset::MakeFaces`
    pub fn make_faces(&mut self, _: &mut IndexedMapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::MakeFaces"))
    }

    /// `BRepOffset_MakeOffset::MakeMissingWalls`
    pub fn make_missing_walls(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::MakeMissingWalls"))
    }

    /// `BRepOffset_MakeOffset::MakeShells`: joins the pieces of the offset faces to shells.
    fn make_shells(&mut self) -> Result<()> {
        let mut lsf: Vec<Shape> = Vec::new();
        for r in self.image_offset.roots() {
            let mut f = r.clone();
            if self.thickening {
                // The offset faces change their orientation.
                f.reverse();
            }
            self.image_offset.last_image(&f, &mut lsf);
        }
        if self.thickening {
            lsf.extend(Explorer::find(&self.shape, ShapeEnum::Face));
            lsf.extend_from_slice(&self.walls);
        }
        if lsf.is_empty() {
            return Ok(());
        }
        let mut done = false;
        if self.join == JoinType::Intersection
            && self.inter
            && !self.thickening
            && self.faces.is_empty()
            && is_solid(&self.shape)
            && self.is_planar
        {
            if let Some(shells) = build_shells_complete_inter(&lsf, &mut self.image_offset)? {
                self.offset_shape = shells;
                done = true;
            }
        }
        if !done {
            let mut glue = Quilt::new();
            for f in &lsf {
                glue.add(f)?;
            }
            self.offset_shape = glue.shells()?;
        }
        for s in Explorer::find(&self.offset_shape, ShapeEnum::Shell) {
            if !s.closed() && bt::is_closed(&s) {
                s.set_closed(true);
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::MakeSolid`: makes a solid of the closed shells.
    fn make_solid(&mut self) -> Result<()> {
        if self.offset_shape.is_null() {
            return Ok(());
        }
        update_init_offset(&mut self.init_offset_face, &self.image_offset, &self.offset_shape, ShapeEnum::Face)?;
        update_init_offset(&mut self.init_offset_edge, &self.image_offset, &self.offset_shape, ShapeEnum::Edge)?;
        let b = Builder;
        let mut nb_shell = 0;
        let mut s1 = Shape::default();
        let nc = b.make_compound();
        let mut sol = b.make_solid();
        sol.set_closed(true);
        let make_solid = self.shape.shape_type() == ShapeEnum::Solid || self.thickening;
        for s in Explorer::find(&self.offset_shape, ShapeEnum::Shell) {
            let mut sh = topods::shell(&s)?;
            if self.thickening && self.offset > 0.0 {
                sh.reverse();
            }
            nb_shell += 1;
            if sh.closed() && make_solid {
                b.add(&sol, &sh)?;
            } else {
                b.add(&nc, &sh)?;
                if nb_shell == 1 {
                    s1 = sh.into_shape();
                }
            }
        }
        let nbs = sol.nb_children();
        let mut sol_is_null = nbs == 0;
        if nbs > 1 && !occt_check::Analyzer::new(&sol, false)?.is_valid_shape()? {
            let mut sol_list = Vec::new();
            correct_solid(&mut sol, &mut sol_list)?;
            if !sol_list.is_empty() {
                b.add(&nc, &sol)?;
                for s in &sol_list {
                    b.add(&nc, s)?;
                }
                sol_is_null = true;
            }
        }
        let nc_is_null = nc.nb_children() == 0;
        self.offset_shape = match (sol_is_null, nc_is_null) {
            (false, false) => {
                b.add(&nc, &sol)?;
                nc.into_shape()
            }
            (true, false) if nb_shell == 1 => s1,
            (false, true) => sol.into_shape(),
            _ => nc.into_shape(),
        };
        Ok(())
    }

    /// `BRepOffset_MakeOffset::SelectShells`: keeps the shells that have no free border of their own.
    fn select_shells(&mut self) -> Result<()> {
        // The edges at which the parallel shell may have a free border.
        let mut free_edges = MapOfShape::new();
        for s in Explorer::find(&self.face_comp, ShapeEnum::Edge) {
            let e = topods::edge(&s)?;
            if self.analyse.ancestors(&e)?.len() < 2
                && self.analyse.edge_type(&e)?.first().is_some_and(|i| i.kind() == TypeOfConcavity::FreeBound)
            {
                free_edges.add(&e);
            }
        }
        // A shell with free borders and without closing faces stays as it is.
        if !free_edges.is_empty() && self.faces.is_empty() {
            return Ok(());
        }
        self.offset_shape = tool::deboucle_3d(&self.offset_shape, &free_edges)?;
        Ok(())
    }

    /// `BRepOffset_MakeOffset::EncodeRegularity`
    pub fn encode_regularity(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::EncodeRegularity"))
    }

    /// `BRepOffset_MakeOffset::CheckInputData`: false when the shape cannot be offset; `error` says why.
    pub fn check_input_data(&mut self) -> Result<bool> {
        Err(NotImplemented("BRepOffset_MakeOffset::CheckInputData"))
    }

    /// `BRepOffset_MakeOffset::RemoveInternalEdges`
    pub fn remove_internal_edges(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::RemoveInternalEdges"))
    }

    /// `BRepOffset_MakeOffset::IntersectEdges`
    pub fn intersect_edges(
        &mut self,
        the_faces: &[Shape],
        the_map_sf: &mut DataMapOfShapeOffset,
        the_mes: &mut DataMapOfShapeShape,
        the_build: &mut DataMapOfShapeShape,
        the_as_des: &HAsDes,
        the_as_des2d: &HAsDes,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::IntersectEdges"))
    }

    /// `BRepOffset_MakeOffset::IsPlanar`: whether all faces are plane. Fills `face_planface_map` with plane faces for
    /// those that are flat.
    pub fn is_planar(&mut self) -> Result<bool> {
        Err(NotImplemented("BRepOffset_MakeOffset::IsPlanar"))
    }

    /// `BRepOffset_MakeOffset::Generated`: what was made from the subshape `the_s` of the initial shape.
    pub fn generated(&mut self, the_s: &Shape) -> Result<&[Shape]> {
        self.generated.clear();
        if the_s.is_null() {
            return Ok(&self.generated);
        }
        let ty = the_s.shape_type();
        if ty == ShapeEnum::Vertex && self.analyse.has_ancestor(the_s) {
            let mut fence = MapOfShape::new();
            'edges: for e in self.analyse.ancestors(the_s)? {
                if !self.init_offset_edge.has_image(e) {
                    continue;
                }
                let mut leim = Vec::new();
                self.init_offset_edge.last_image(e, &mut leim);
                for im in &leim {
                    for v in topods::Iterator::of(im) {
                        if !fence.add(&v) {
                            self.generated.push(v);
                            break 'edges;
                        }
                    }
                }
            }
        }
        if matches!(ty, ShapeEnum::Vertex | ShapeEnum::Edge) && self.init_offset_edge.has_image(the_s) {
            self.init_offset_edge.last_image(the_s, &mut self.generated);
        }
        if matches!(ty, ShapeEnum::Vertex | ShapeEnum::Edge | ShapeEnum::Face) {
            let s = self.face_planface_map.seek(the_s).unwrap_or(the_s);
            if !self.faces.contains(s) && self.init_offset_face.has_image(s) {
                self.init_offset_face.last_image(s, &mut self.generated);
                if !self.faces.is_empty() {
                    self.generated.iter_mut().for_each(Shape::reverse);
                }
            }
        }
        if ty == ShapeEnum::Solid && the_s.is_same(&self.shape) {
            self.generated.push(self.offset_shape.clone());
        }
        if self.res_map.is_empty() {
            top_exp::map_shapes_set(&self.offset_shape, &mut self.res_map, true, true);
        }
        self.generated.retain(|s| self.res_map.contains(s));
        Ok(&self.generated)
    }

    /// `BRepOffset_MakeOffset::Modified`: what became of the closing face `the_shape`.
    pub fn modified(&mut self, the_shape: &Shape) -> &[Shape] {
        self.generated.clear();
        if !the_shape.is_null() && the_shape.shape_type() == ShapeEnum::Face {
            let s = self.face_planface_map.seek(the_shape).unwrap_or(the_shape);
            if self.faces.contains(s) && self.init_offset_face.has_image(s) {
                self.init_offset_face.last_image(s, &mut self.generated);
                if !self.faces.is_empty() {
                    self.generated.iter_mut().for_each(Shape::reverse);
                }
            }
        }
        &self.generated
    }

    /// `BRepOffset_MakeOffset::IsDeleted`: whether nothing of the subshape `the_s` is in the result.
    pub fn is_deleted(&mut self, the_s: &Shape) -> Result<bool> {
        if self.res_map.is_empty() {
            top_exp::map_shapes_set(&self.offset_shape, &mut self.res_map, true, true);
        }
        if self.res_map.contains(the_s) {
            return Ok(false);
        }
        Ok(self.generated(the_s)?.is_empty() && self.modified(the_s).is_empty())
    }
}

/// std::min of C++: the first argument when neither is smaller, or when one is not a number.
fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `OrientationOfEdgeInFace`: External when the edge is not in the face.
pub fn orientation_of_edge_in_face(the_edge: &Edge, the_face: &Face) -> Orientation {
    Explorer::find(the_face, ShapeEnum::Edge)
        .find(|e| e.is_same(the_edge))
        .map_or(Orientation::External, |e| e.orientation())
}

/// `FindParameter`: the parameter of the vertex on the edge, if it has one.
pub fn find_parameter(v: &Vertex, e: &Edge) -> Result<Option<f64>> {
    Err(NotImplemented("FindParameter"))
}

/// `GetEdgePoints`: the first, the middle and the last point of the edge.
pub fn get_edge_points(an_edge: &Edge, a_face: &Face) -> Result<(Pnt, Pnt, Pnt)> {
    use occt_geom::geom2d::GeomCurve2d;
    use occt_geom::GeomSurface;
    let (Some(curve), f, l, _) = bt::curve_on_surface(an_edge, a_face) else {
        return Err(crate::error::Error::NullObject("GetEdgePoints"));
    };
    let f2d = curve.value(f)?;
    let l2d = curve.value(l)?;
    let m2d = curve.value(0.5 * (f + l))?;
    let surf = bt::surface_transformed(a_face)?.ok_or(crate::error::Error::NullObject("GetEdgePoints"))?;
    Ok((surf.value(f2d.x(), f2d.y())?, surf.value(m2d.x(), m2d.y())?, surf.value(l2d.x(), l2d.y())?))
}

/// `FillContours`: `contours`: for each vertex where a free border starts, its edges; `map_ef`: the face of each free
/// edge.
pub fn fill_contours(
    a_shape: &Shape,
    analyser: &Analyse,
    contours: &mut IndexedDataMapOfShapeListOfShape,
    map_ef: &mut DataMapOfShapeShape,
) -> Result<()> {
    Err(NotImplemented("FillContours"))
}

/// `RemoveCorks`: takes the closing faces out of the shape and turns them the way they were in it.
pub fn remove_corks(s: &mut Shape, faces: &mut IndexedMapOfShape) -> Result<()> {
    let b = Builder;
    let ss = b.make_compound();
    for cork in Explorer::find(s, ShapeEnum::Face) {
        if !faces.contains(&cork) {
            b.add(&ss, &cork)?;
        } else {
            faces.remove_key(&cork);
            faces.add(&cork);
        }
    }
    *s = ss.into_shape();
    Ok(())
}

/// `IsConnectedShell`: whether the faces make one shell.
pub fn is_connected_shell(s: &Shape) -> Result<bool> {
    let mut glue = Quilt::new();
    glue.add(s)?;
    Ok(Explorer::find(&glue.shells()?, ShapeEnum::Shell).count() < 2)
}

/// `MakeList`: appends the offset faces of all faces that are not closing faces.
pub fn make_list(offset_faces: &mut Vec<Shape>, init_offset_face: &Image, faces: &IndexedMapOfShape) {
    for root in init_offset_face.roots() {
        if !faces.contains(root) && init_offset_face.has_image(root) {
            offset_faces.extend(init_offset_face.image(root));
        }
    }
}

/// `EvalMax`: raises `tol` to the largest tolerance of a vertex.
pub fn eval_max(s: &Shape, tol: &mut f64) -> Result<()> {
    for v in Explorer::find(s, ShapeEnum::Vertex) {
        let tol_v = bt::tolerance_vertex(&topods::vertex(&v)?);
        if tol_v > *tol {
            *tol = tol_v;
        }
    }
    Ok(())
}

/// `UpdateInitOffset`: links the shapes in `init_offset` to what `image_offset` made of their images, as far as it is
/// in
/// `offset_shape`.
pub fn update_init_offset(
    init_offset: &mut Image,
    image_offset: &Image,
    offset_shape: &Shape,
    the_shape_type: ShapeEnum,
) -> Result<()> {
    let mut niof = Image::new();
    for si in init_offset.roots() {
        niof.set_root(si);
    }
    for si in init_offset.roots() {
        let mut li = Vec::new();
        let mut l1 = Vec::new();
        init_offset.last_image(si, &mut l1);
        for o1 in &l1 {
            image_offset.last_image(o1, &mut li);
        }
        niof.bind_list(si, &li)?;
    }
    niof.filter(offset_shape, the_shape_type)?;
    *init_offset = niof;
    Ok(())
}

/// `ComputeMaxDist`: how far the curve is from the plane, with a margin.
pub fn compute_max_dist(the_plane: &Pln, the_crv: &HCurve, the_first: f64, the_last: f64) -> Result<f64> {
    use occt_geom::GeomCurve;
    let mut max_dist = 0.0;
    let ncontrol = 23;
    for i in 0..ncontrol {
        let prm = ((ncontrol - 1 - i) as f64 * the_first + i as f64 * the_last) / (ncontrol - 1) as f64;
        let p = the_crv.value(prm)?;
        if precision::is_infinite(p.x()) || precision::is_infinite(p.y()) || precision::is_infinite(p.z()) {
            return Ok(precision::infinite());
        }
        let dist2 = the_plane.square_distance(&p);
        if dist2 > max_dist {
            max_dist = dist2;
        }
    }
    Ok(max_dist.sqrt() * 1.05)
}

/// `UpdateTolerance`
pub fn update_tolerance(s: &Shape, faces: &IndexedMapOfShape, the_init_shape: &Shape) -> Result<()> {
    Err(NotImplemented("UpdateTolerance"))
}

/// `CorrectSolid`: `the_sol` keeps the outer shell; the others become solids in `the_sol_list`.
pub fn correct_solid(the_sol: &mut Solid, the_sol_list: &mut Vec<Shape>) -> Result<()> {
    Err(NotImplemented("CorrectSolid"))
}

/// `checkSinglePoint`
pub fn check_single_point(
    the_u_param: f64,
    the_v_param: f64,
    the_surf: &HSurface,
    the_bad_points: &[Pnt],
) -> Result<OffsetError> {
    Err(NotImplemented("checkSinglePoint"))
}

/// `RemoveShapes`: removes the shapes `the_ls` from the shape `the_s`.
pub fn remove_shapes(the_s: &Shape, the_ls: &[Shape]) -> Result<()> {
    let free = the_s.free();
    the_s.set_free(true);
    for s in the_ls {
        Builder.remove(the_s, s)?;
    }
    the_s.set_free(free);
    Ok(())
}

/// `UpdateHistory`: links the faces to what the boolean made of them.
pub fn update_history(the_lf: &[Shape], the_gf: &BopBuilder, the_image: &mut Image) -> Result<()> {
    for f in the_lf {
        let im = the_gf.modified(f);
        if !im.is_empty() {
            if the_image.has_image(f) {
                the_image.add_list(f, im)?;
            } else {
                the_image.bind_list(f, im)?;
            }
        }
    }
    Ok(())
}

/// `TrimEdges`
pub fn trim_edges(
    the_shape: &Shape,
    the_offset: f64,
    analyse: &Analyse,
    the_map_sf: &mut DataMapOfShapeOffset,
    the_mes: &mut DataMapOfShapeShape,
    the_build: &mut DataMapOfShapeShape,
    the_as_des: &HAsDes,
    the_as_des2d: &HAsDes,
    the_new_edges: &mut IndexedMapOfShape,
    the_e_trim_e_inf: &mut DataMapOfShapeShape,
    the_edges_origins: &mut DataMapOfShapeListOfShape,
) -> Result<bool> {
    Err(NotImplemented("TrimEdges"))
}

/// `TrimEdge`
pub fn trim_edge(
    ne: &mut Edge,
    as_des2d: &HAsDes,
    as_des: &HAsDes,
    the_e_trim_e_inf: &mut DataMapOfShapeShape,
) -> Result<bool> {
    Err(NotImplemented("TrimEdge"))
}

/// `GetEnlargedFaces`: collects the enlarged faces and links them to the faces they come from.
pub fn get_enlarged_faces(
    the_faces: &[Shape],
    the_map_sf: &DataMapOfShapeOffset,
    the_mes: &DataMapOfShapeShape,
    the_faces_origins: &mut DataMapOfShapeShape,
    the_image: &mut Image,
    the_lsf: &mut Vec<Shape>,
) -> Result<()> {
    for fi in the_faces {
        let ofi = the_map_sf.find(fi)?.face();
        if let Some(local_face) = the_mes.seek(ofi) {
            the_lsf.push(local_face.clone());
            the_image.set_root(local_face);
            the_faces_origins.bind(local_face, fi.clone());
        }
    }
    Ok(())
}

/// `BuildShellsCompleteInter`: the shells, or nothing when they cannot be built.
pub fn build_shells_complete_inter(the_lf: &[Shape], the_image: &mut Image) -> Result<Option<Shape>> {
    Err(NotImplemented("BuildShellsCompleteInter"))
}

/// `GetSubShapes`: a compound of the subshapes of the type, or nothing when there are none.
pub fn get_sub_shapes(the_shape: &Shape, the_ss_type: ShapeEnum) -> Result<Option<Shape>> {
    let mut ex = Explorer::find(the_shape, the_ss_type);
    if !ex.more() {
        return Ok(None);
    }
    let result = Builder.make_compound();
    while ex.more() {
        Builder.add(&result, ex.current())?;
        ex.next();
    }
    Ok(Some(result.into_shape()))
}

/// `RemoveSeamAndDegeneratedEdges`
pub fn remove_seam_and_degenerated_edges(the_face: &Face, the_old_face: &Face) -> Result<()> {
    Err(NotImplemented("RemoveSeamAndDegeneratedEdges"))
}

/// `IsSolid`: whether there is a solid in the shape.
pub fn is_solid(the_s: &Shape) -> bool {
    Explorer::find(the_s, ShapeEnum::Solid).more()
}

/// `AppendToList`: appends the shape unless it is in the list.
pub fn append_to_list(the_list: &mut Vec<Shape>, the_shape: &Shape) {
    if !the_list.iter().any(|s| s.is_same(the_shape)) {
        the_list.push(the_shape.clone());
    }
}
