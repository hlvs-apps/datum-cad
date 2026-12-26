// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset.{hxx,cxx}`: the offset of a shell or a solid, and the solid between a shell and its offset.
//! `BRepOffset_MakeOffset_1.cxx` is `make_offset_1`.
//!
//! `make_offset_shape` and `make_thick_solid` show the order of the steps.

use std::collections::HashSet;
use std::sync::Arc;

use occt_approx2::geomlib::build_curve3d;
use occt_bop::{Builder as BopBuilder, MakerVolume};
use occt_bopds::AlgoTools;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, CurveOnSurface, WireExplorer};
use occt_brepalgo::{AsDes, HAsDes, Image};
use occt_brepbuilder::{tools, MakeEdge, MakeFace, MakeVertex};
use occt_brepbuilder2::brep_lib;
use occt_brepbuilder2::find_surface::{make_face_wire, FindSurface};
use occt_brepbuilder2::reshape::Substitution;
use occt_check::{EdgeCheck, VertexCheck};
use occt_classify::brep_class3d::SolidClassifier;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    ConicalSurface, Curve, CurveType, CylindricalSurface, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomCurve,
    GeomSurface, HCurve, HSurface, Plane, SphericalSurface, Surface, SurfaceType, TrimmedCurve,
};
use occt_geomfill::profiler::GeomFillGenerator;
use occt_gp::{
    elslib, gp, precision, Ax1, Ax2, Ax3, Cylinder, Dir, Dir2d, Lin, Pln, Pnt, Pnt2d, Sphere, Vec3,
};
use occt_sewing::{Quilt, Sewing};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Builder, Compound, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape,
    IndexedMapOfShape, Location, MapOfShape, Orientation, Shape, ShapeEnum, Solid, State, Vertex,
};

use crate::analyse::Analyse;
use crate::enums::{JoinType, OffsetMode, OffsetStatus, TypeOfConcavity};
use crate::error::{Error, Error::NotImplemented, OffsetError, Result, NOT_A_SIZE};
use crate::gce;
use crate::inter2d;
use crate::inter3d::Inter3d;
use crate::make_loops::MakeLoops;
use crate::offset::Offset;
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
    /// An offset that is infinite or no number is an error.
    pub fn make_offset_shape(&mut self) -> Result<()> {
        self.done = false;
        if !self.offset.is_finite() || self.face_offset.iter().any(|(_, offset)| !offset.is_finite()) {
            return Err(NOT_A_SIZE);
        }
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
        self.make_loops(&inter.touched)?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        // The faces that were not cut, but have an edge with one that was.
        if !inter.touched.is_empty() {
            self.make_faces(&inter.touched)?;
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
            if self.offset_shape.is_null() {
                return Err(Error::NullObject("BRepOffset_MakeOffset::MakeOffsetShape"));
            }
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
    /// `is_done` and `error` afterwards.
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

    /// `BRepOffset_MakeOffset::MakeOffsetFaces`: makes the face parallel to each face. The images of edges and vertices
    /// that tangent faces share are made once.
    pub fn make_offset_faces(&mut self, the_map_sf: &mut DataMapOfShapeOffset) -> Result<()> {
        let mut shape_tgt = DataMapOfShapeShape::new();
        let offset_outside = self.offset > 0.0;
        for f in occt_brepbuilder::brep_lib::sort_faces(&self.face_comp)? {
            let cur_offset = self.face_offset.seek(&f).copied().unwrap_or(self.offset);
            let mut of = Offset::new();
            of.init_face_with_created(&f, cur_offset, &shape_tgt, offset_outside, self.join)?;
            let mut le_tang = Vec::new();
            self.analyse.edges_of_face(&f, TypeOfConcavity::Tangential, &mut le_tang)?;
            for cur in &le_tang {
                if shape_tgt.is_bound(cur) || self.analyse.has_generated(cur) {
                    continue;
                }
                let ote = topods::edge(&of.generated(cur)?)?;
                shape_tgt.bind(cur, ote.as_shape().clone());
                let (v1, v2) = top_exp::vertices(&topods::edge(cur)?, false);
                let (ov1, ov2) = top_exp::vertices(&ote, false);
                for (v, ov) in [(v1, ov1), (v2, ov2)] {
                    if !shape_tgt.is_bound(&v) {
                        let mut le = Vec::new();
                        self.analyse.edges_of_vertex(&v, TypeOfConcavity::Tangential, &mut le)?;
                        if le.len() == self.analyse.ancestors(&v)?.len() {
                            shape_tgt.bind(&v, ov.into_shape());
                        }
                    }
                }
            }
            the_map_sf.bind(&f, of);
        }
        for x in self.analyse.new_faces() {
            let f = topods::face(x)?;
            let mut of = Offset::new();
            of.init_face_with_created(&f, 0.0, &shape_tgt, offset_outside, self.join)?;
            the_map_sf.bind(&f, of);
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::BuildOffsetByInter`: makes the parallel faces larger, intersects them with their
    /// neighbours, and cuts them along the crossings.
    pub fn build_offset_by_inter(&mut self) -> Result<()> {
        let mut map_sf = DataMapOfShapeOffset::new();
        self.make_offset_faces(&mut map_sf)?;
        // Offset shape: the larger one.
        let mut mes = DataMapOfShapeShape::new();
        // Subshape of the initial shape: the edge, or the compound of edges, that the intersection made for it.
        let mut build = DataMapOfShapeShape::new();
        let mut failed: Vec<Shape> = Vec::new();
        let as_des = AsDes::new();

        // Larger faces, and the edges in which they meet.
        let extent_context = self.offset > 0.0;
        let mut inter3 = Inter3d::new(&as_des, State::In, self.tol);
        inter3.connex_int_by_int(
            &self.face_comp,
            &map_sf,
            &self.analyse,
            &mut mes,
            &mut build,
            &mut failed,
            self.is_planar,
        )?;
        inter3.context_int_by_int(
            &self.faces,
            extent_context,
            &map_sf,
            &self.analyse,
            &mut mes,
            &mut build,
            &mut failed,
            self.is_planar,
        )?;

        let mut l_faces: Vec<Shape> = Explorer::find(&self.face_comp, ShapeEnum::Face).collect();
        l_faces.extend_from_slice(self.analyse.new_faces());
        // The edges next to the new ones, made longer and intersected with each other.
        let as_des2d = AsDes::new();
        self.intersect_edges(&l_faces, &mut map_sf, &mut mes, &mut build, &as_des, &as_des2d)?;
        if self.error != OffsetError::NoError {
            return Ok(());
        }
        // The new edges get their ends.
        // Offset edge: initial edges.
        let mut edges_origins = DataMapOfShapeListOfShape::new();
        let mut new_edges = IndexedMapOfShape::new();
        // Edge cut at its crossings with others: the edge before.
        let mut e_trim_e_inf = DataMapOfShapeShape::new();
        if !trim_edges(
            &self.face_comp,
            self.offset,
            &self.analyse,
            &map_sf,
            &mes,
            &build,
            &as_des,
            &as_des2d,
            &mut new_edges,
            &mut e_trim_e_inf,
            &mut edges_origins,
        )? {
            self.error = OffsetError::CannotTrimEdges;
            return Ok(());
        }

        // Intersection of the edges in the faces.
        let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
        // Offset face: initial face.
        let mut faces_origins = DataMapOfShapeShape::new();
        let mut lfe: Vec<Shape> = Vec::new();
        let mut imoe = Image::new();
        get_enlarged_faces(&l_faces, &map_sf, &mes, &mut faces_origins, &mut imoe, &mut lfe)?;
        for x in lfe.iter().chain(self.faces.iter()) {
            let f = topods::face(x)?;
            inter2d::compute(&as_des, &f, &new_edges, bt::tolerance_face(&f), &self.edge_int_edges, &mut dmvv)?;
        }
        inter2d::fuse_vertices(&dmvv, &as_des, &mut self.image_vv)?;

        // The larger faces are cut.
        let mut mf_done = MapOfShape::new();
        if self.join == JoinType::Intersection && self.inter && self.is_planar {
            Self::build_splits_of_extended_faces(
                &lfe,
                &self.analyse,
                &as_des,
                &mut edges_origins,
                &mut faces_origins,
                &mut e_trim_e_inf,
                &mut imoe,
            )?;
            for s in &lfe {
                mf_done.add(s);
            }
        } else {
            self.make_loops.build(&lfe, &as_des, &mut imoe, &mut self.image_vv)?;
        }

        // History of the faces.
        for fi in &l_faces {
            self.init_offset_face.set_root(fi);
            let of = map_sf.find(fi)?.face().as_shape().clone();
            let Some(of) = mes.seek(&of) else {
                self.init_offset_face.bind(fi, &of)?;
                self.image_offset.set_root(&of);
                self.add_edges_of_face(&of);
                continue;
            };
            if imoe.has_image(of) {
                let lofe = imoe.image(of);
                self.init_offset_face.bind_list(fi, &lofe)?;
                for ofe in &lofe {
                    self.image_offset.set_root(ofe);
                    self.add_edges_of_face(ofe);
                }
            } else {
                if mf_done.contains(of) {
                    continue;
                }
                self.init_offset_face.bind(fi, of)?;
                self.image_offset.set_root(of);
                for oe in as_des.descendant(of) {
                    if imoe.has_image(&oe) {
                        for coe in imoe.image(&oe) {
                            let coe = coe.oriented(oe.orientation());
                            self.as_des.add(of, &coe);
                            self.add_vertices_of_edge(&coe);
                        }
                    } else {
                        self.as_des.add(of, &oe);
                        self.as_des.add_list(&oe, &as_des.descendant(&oe));
                    }
                }
            }
        }

        // History of the edges.
        let mut map_edges = MapOfShape::new();
        for face_ref in &l_faces {
            for edge_ref in Explorer::find(&face_ref.oriented(Orientation::Forward), ShapeEnum::Edge) {
                if !map_edges.add(&edge_ref) {
                    continue;
                }
                self.init_offset_edge.set_root(&edge_ref);
                if let Some(new_shape) = build.seek(&edge_ref) {
                    if new_shape.shape_type() == ShapeEnum::Edge {
                        // `image` is the shape itself when it has none.
                        self.init_offset_edge.bind_list(&edge_ref, &imoe.image(new_shape))?;
                    } else {
                        let mut l_new_edge = Vec::new();
                        for res_edge in Explorer::find(new_shape, ShapeEnum::Edge) {
                            l_new_edge.extend(imoe.image(&res_edge));
                        }
                        self.init_offset_edge.bind_list(&edge_ref, &l_new_edge)?;
                    }
                } else {
                    // A free border.
                    let mut new_edge = map_sf.find(face_ref)?.generated(&edge_ref)?;
                    if let Some(e) = mes.seek(&new_edge) {
                        new_edge = e.clone();
                    }
                    self.init_offset_edge.bind_list(&edge_ref, &imoe.image(&new_edge))?;
                }
            }
        }

        // The edges of the closing faces.
        for cork in self.faces.iter() {
            for oe in as_des.descendant(cork) {
                if imoe.has_image(&oe) {
                    for coe in imoe.image(&oe) {
                        self.as_des.add(cork, &coe.oriented(oe.orientation()));
                        self.add_vertices_of_edge(&coe);
                    }
                } else {
                    self.as_des.add(cork, &oe);
                    self.as_des.add_list(&oe, &as_des.descendant(&oe));
                }
            }
        }
        Ok(())
    }

    /// Puts the edges of the face and their vertices into the AsDes.
    fn add_edges_of_face(&self, f: &Shape) {
        for coe in Explorer::find(&f.oriented(Orientation::Forward), ShapeEnum::Edge) {
            self.as_des.add(f, &coe);
            self.add_vertices_of_edge(&coe);
        }
    }

    /// Puts the ends of the edge into the AsDes, unless something is there.
    fn add_vertices_of_edge(&self, coe: &Shape) {
        if self.as_des.has_descendant(coe) {
            return;
        }
        let (cv1, cv2) = top_exp::vertices(&Edge::from_shape_unchecked(coe.clone()), false);
        if !cv1.is_null() {
            self.as_des.add(coe, &cv1.oriented(Orientation::Forward));
        }
        if !cv2.is_null() {
            self.as_des.add(coe, &cv2.oriented(Orientation::Reversed));
        }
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
    /// those they stand for.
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

    /// `BRepOffset_MakeOffset::BuildOffsetByArc`: the parallel faces, pipes round the edges where they part, and spheres
    /// round the vertices.
    pub fn build_offset_by_arc(&mut self) -> Result<()> {
        let mut done = MapOfShape::new();
        let mut map_sf = DataMapOfShapeOffset::new();
        self.make_offset_faces(&mut map_sf)?;
        // Pipes.
        let ot = if self.offset < 0.0 { TypeOfConcavity::Concave } else { TypeOfConcavity::Convex };
        for x in Explorer::find(&self.face_comp, ShapeEnum::Edge) {
            let e = topods::edge(&x)?;
            if !done.add(&e) {
                continue;
            }
            let anc = self.analyse.ancestors(&e)?;
            if let [first, last] = anc {
                if self.analyse.edge_type(&e)?.first().is_none_or(|i| i.kind() != ot) {
                    continue;
                }
                let cur_offset = self.face_offset.seek(first).copied().unwrap_or(self.offset);
                let e_on1 = topods::edge(&map_sf.find(first)?.generated(&e)?)?;
                let e_on2 = topods::edge(&map_sf.find(last)?.generated(&e)?)?;
                let (v1f, v1l) = top_exp::vertices(&e, false);
                // The end edge of a pipe that is there already on a tangent edge.
                let end_edge = |v: &Vertex| -> Result<Edge> {
                    let mut tang_e = Vec::new();
                    self.analyse.tangent_edges(&e, v, &mut tang_e)?;
                    for t in &tang_e {
                        if let Some(of) = map_sf.seek(t) {
                            return Ok(topods::edge(&of.generated(v)?)?);
                        }
                    }
                    Ok(Edge::default())
                };
                let e1f = end_edge(&v1f)?;
                let e1l = end_edge(&v1l)?;
                let mut of = Offset::new();
                of.init_edge_between(&e, &e_on1, &e_on2, cur_offset, &e1f, &e1l, false, 1.0e-4, Continuity::C1)?;
                map_sf.bind(&e, of);
            } else {
                // A free border.
                let first = anc.first().ok_or(Error::NoSuchObject("BRepOffset_MakeOffset::BuildOffsetByArc"))?;
                let e_on1 = topods::edge(&map_sf.find(first)?.generated(&e)?)?;
                self.init_offset_edge.set_root(&e);
                self.init_offset_edge.bind(&e, &e_on1)?;
            }
        }

        // Spheres.
        done.clear();
        for x in Explorer::find(&self.face_comp, ShapeEnum::Vertex) {
            let v = topods::vertex(&x)?;
            if !done.add(&v) {
                continue;
            }
            let la = self.analyse.ancestors(&v)?;
            let mut le = Vec::new();
            self.analyse.edges_of_vertex(&v, ot, &mut le)?;
            if le.len() >= 3 && le.len() == la.len() {
                // The edges at the ends of the pipes.
                let mut loe = Vec::new();
                for e in &le {
                    loe.push(map_sf.find(e)?.generated(&v)?.reversed());
                }
                let ff = self.analyse.ancestors(&la[0])?.first();
                let ff = ff.ok_or(Error::NoSuchObject("BRepOffset_MakeOffset::BuildOffsetByArc"))?;
                let cur_offset = self.face_offset.seek(ff).copied().unwrap_or(self.offset);
                let mut of = Offset::new();
                of.init_vertex(&v, &loe, cur_offset, false, 1.0e-4, Continuity::C1)?;
                map_sf.bind(&v, of);
            }
            // A vertex on a free border.
            let mut lbf = Vec::new();
            self.analyse.edges_of_vertex(&v, TypeOfConcavity::FreeBound, &mut lbf)?;
            if !lbf.is_empty() {
                for (i, e) in le.iter().enumerate() {
                    let g = map_sf.find(e)?.generated(&v)?;
                    if i == 0 {
                        self.init_offset_edge.set_root(&v);
                        self.init_offset_edge.bind(&v, &g)?;
                    } else {
                        self.init_offset_edge.add(&v, &g)?;
                    }
                }
            }
        }

        // The faces next to closing faces are made larger and leave `map_sf`.
        if !self.faces.is_empty() {
            self.to_context(&mut map_sf)?;
        }

        // History.
        let rt = if self.offset < 0.0 { TypeOfConcavity::Convex } else { TypeOfConcavity::Concave };
        for (si, sf) in map_sf.iter() {
            if matches!(sf.status(), OffsetStatus::Reversed | OffsetStatus::Degenerated) {
                continue;
            }
            let of = sf.face();
            self.init_offset_face.bind(si, of)?;
            self.init_offset_face.set_root(si);
            self.image_offset.set_root(of);
            if si.shape_type() == ShapeEnum::Face {
                // The edges that bound the face. Those without a pipe or a tangent face are left out.
                for e in Explorer::find(&si.oriented(Orientation::Forward), ShapeEnum::Edge) {
                    if self.analyse.edge_type(&topods::edge(&e)?)?.first().is_some_and(|i| i.kind() != rt) {
                        let oe = topods::edge(&sf.generated(&e)?)?;
                        self.as_des.add(of, &oe.oriented(e.orientation()));
                    }
                }
            } else {
                for e in Explorer::find(&of.oriented(Orientation::Forward), ShapeEnum::Edge) {
                    self.as_des.add(of, &e);
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::SelfInter` throws `Standard_NotImplemented` in C++ too; nothing calls it.
    pub fn self_inter(&mut self, _modif: &mut MapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_MakeOffset::SelfInter"))
    }

    /// `BRepOffset_MakeOffset::ToContext`: makes the faces next to closing faces larger, up to the closing faces.
    pub fn to_context(&mut self, map_sf: &mut DataMapOfShapeOffset) -> Result<()> {
        let mut created = DataMapOfShapeShape::new();
        let mut mef = DataMapOfShapeShape::new();
        let mut faces_to_build = IndexedMapOfShape::new();
        let side = State::Out;

        // The edges and faces that an intersection has to make again.
        for cf in self.faces.iter() {
            for x in Explorer::find(&cf.oriented(Orientation::Forward), ShapeEnum::Edge) {
                let e = topods::edge(&x)?;
                if !self.analyse.has_ancestor(&e) {
                    continue;
                }
                for f in self.analyse.ancestors(&e)? {
                    let of = map_sf.find(f)?;
                    faces_to_build.add(f);
                    mef.bind(&of.generated(&e)?, cf.clone());
                }
                let (v1, v2) = top_exp::vertices(&e, false);
                for v in [v1, v2] {
                    for ev in self.analyse.ancestors(&v)? {
                        if let Some(of) = map_sf.seek(ev) {
                            faces_to_build.add(ev);
                            mef.bind(&of.generated(&v)?, cf.clone());
                        }
                    }
                }
            }
        }

        // Each of the faces.
        let rt = if self.offset < 0.0 { TypeOfConcavity::Convex } else { TypeOfConcavity::Concave };
        for s in faces_to_build.iter() {
            let bof = map_sf.find(s)?.clone();
            let nf = tool::extent_face(bof.face(), &mut created, &mut mef, side, self.tol)?;
            map_sf.unbind(s);
            self.init_offset_face.bind(s, &nf)?;
            self.init_offset_face.set_root(s);
            self.image_offset.set_root(&nf);
            if s.shape_type() == ShapeEnum::Face {
                for e in Explorer::find(&s.oriented(Orientation::Forward), ShapeEnum::Edge) {
                    let or = e.orientation();
                    let oe = bof.generated(&e)?.oriented(or);
                    if self.analyse.edge_type(&topods::edge(&e)?)?.first().is_some_and(|i| i.kind() != rt) {
                        match created.seek(&oe) {
                            Some(ne) => self.as_des.add(&nf, &turned_as(ne, or)),
                            None => self.as_des.add(&nf, &oe),
                        }
                    }
                }
            } else {
                // A pipe.
                for e in Explorer::find(&nf.oriented(Orientation::Forward), ShapeEnum::Edge) {
                    self.as_des.add(&nf, &e);
                }
            }
        }

        // Free borders.
        for (oe, ne) in created.iter() {
            if self.init_offset_edge.is_image(oe) {
                let e = self.init_offset_edge.image_from(oe)?.clone();
                let or = self.init_offset_edge.image(&e)[0].orientation();
                self.init_offset_edge.remove(oe)?;
                self.init_offset_edge.bind(&e, &turned_as(ne, or))?;
            }
        }
        Ok(())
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

    /// `BRepOffset_MakeOffset::CorrectConicalFaces`: an edge of a pipe that is a point in the pcurve but an arc in space
    /// becomes the arc of a sphere round the vertex, and the piece of the sphere closes the gap.
    pub fn correct_conical_faces(&mut self) -> Result<()> {
        if self.offset_shape.is_null() {
            return Ok(());
        }
        let tol_apex = 1.0e-5;
        // Vertex of the initial shape: the faces that have such an edge for it.
        let mut faces_of_cone = DataMapOfShapeListOfShape::new();
        if self.join == JoinType::Arc {
            for f in Explorer::find(&self.offset_shape, ShapeEnum::Face) {
                let face = topods::face(&f)?;
                let mut emap = IndexedMapOfShape::new();
                top_exp::map_shapes(&face, ShapeEnum::Edge, &mut emap);
                for e in emap.iter() {
                    let edge = topods::edge(e)?;
                    if !bt::degenerated(&edge) {
                        continue;
                    }
                    let c = BRepAdaptorCurve::on_face(&edge, &face)?;
                    let p_first = c.d0(c.first_parameter())?;
                    let p_last = c.d0(c.last_parameter())?;
                    let p_mid = c.d0((c.first_parameter() + c.last_parameter()) / 2.0)?;
                    if p_first.distance(&p_last) <= tol_apex && p_first.distance(&p_mid) <= tol_apex {
                        continue;
                    }
                    let or_edge = topods::edge(self.init_offset_edge.root(&edge)?)?;
                    let vf = top_exp::first_vertex(&or_edge, false);
                    faces_of_cone.bound_or_default(&vf).push(f.clone());
                }
            }
        }

        let mut is_modified = false;
        for (apex, faces) in faces_of_cone.iter() {
            self.add_sphere_piece(&topods::vertex(apex)?, faces)?;
            is_modified = true;
        }
        if is_modified && (self.shape.shape_type() == ShapeEnum::Solid || self.thickening) {
            self.offset_shape = self.solid_of_shells(false, true)?;
        }
        Ok(())
    }

    /// The body of the loop over the cones in `CorrectConicalFaces`.
    fn add_sphere_piece(&mut self, apex: &Vertex, faces: &[Shape]) -> Result<()> {
        use std::f64::consts::PI;
        let bb = Builder;
        let l = Location::default();
        let no_curve = Error::NullObject("BRepOffset_MakeOffset::CorrectConicalFaces");
        let sphere_wire = bb.make_wire();
        let mut first: Option<(Sphere, HSurface, Pnt, Vertex)> = None;
        let mut cur_first_vertex = Vertex::default();
        for f in faces {
            let face = topods::face(f)?;
            let mut deg_edge = Edge::default();
            for e in Explorer::find(&face, ShapeEnum::Edge) {
                deg_edge = topods::edge(&e)?;
                if bt::degenerated(&deg_edge) {
                    let or_edge = topods::edge(self.init_offset_edge.root(&deg_edge)?)?;
                    if top_exp::first_vertex(&or_edge, false).is_same(apex) {
                        break;
                    }
                }
            }
            let cur_edge = deg_edge.oriented(Orientation::Forward);
            bb.degenerated(&cur_edge, false)?;
            bb.same_range(&cur_edge, false)?;
            bb.same_parameter(&cur_edge, false)?;
            let (f_pnt, m_pnt, l_pnt) = get_edge_points(&cur_edge, &face)?;
            if first.is_none() {
                let norm = Vec3::from_points(&f_pnt, &m_pnt).crossed(&Vec3::from_points(&f_pnt, &l_pnt));
                let the_apex = bt::try_pnt(apex)?;
                let y_dir = norm.crossed(&Vec3::from_points(&the_apex, &f_pnt));
                let x_dir = y_dir.crossed(&norm);
                let ax2 = Ax2::new(the_apex, Dir::from_vec(norm)?, Dir::from_vec(x_dir)?)?;
                let sphere = Sphere::new(Ax3::from_ax2(&ax2), self.offset)?;
                let surf: HSurface = Arc::new(Surface::Sphere(SphericalSurface::from_sphere(&sphere)));
                let v = MakeVertex::new(&f_pnt);
                cur_first_vertex = v.clone();
                first = Some((sphere, surf, f_pnt, v));
            }
            let Some((sphere, sph_surf, first_point, first_vertex)) = &first else {
                return Err(no_curve);
            };

            let (v1, v2) = top_exp::vertices(&cur_edge, false);
            let first_vert = cur_first_vertex.clone();
            let end_vert = if l_pnt.distance(first_point) <= precision::confusion() {
                first_vertex.clone()
            } else {
                MakeVertex::new(&l_pnt)
            };
            cur_edge.set_free(true);
            bb.remove(&cur_edge, &v1)?;
            bb.remove(&cur_edge, &v2)?;
            bb.add(&cur_edge, &first_vert.oriented(Orientation::Forward))?;
            bb.add(&cur_edge, &end_vert.oriented(Orientation::Reversed))?;
            // The curve is one of the sphere.
            let (uf, vf) = elslib::parameters_sphere(sphere, &f_pnt);
            let (mut ul, _) = elslib::parameters_sphere(sphere, &l_pnt);
            if ul.abs() <= precision::confusion() {
                ul = 2.0 * PI;
            }
            let trim_curv = TrimmedCurve::with_defaults(sph_surf.v_iso(vf)?, uf, ul)?;
            bb.update_edge_curve(&cur_edge, Some(Arc::new(Curve::Trimmed(trim_curv))), &l, precision::confusion())?;
            bb.range(&cur_edge, uf, ul, true)?;
            let lin2d = Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0.0, vf), Dir2d::DX));
            let trim_lin2d: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::with_defaults(lin2d, uf, ul)?));
            bb.update_edge_pcurve(&cur_edge, Some(trim_lin2d), Some(sph_surf), &l, precision::confusion())?;
            bb.range_on_surface(&cur_edge, Some(sph_surf), &l, uf, ul)?;
            brep_lib::same_parameter_edge(&cur_edge, 1.0e-5)?;
            bb.add(&sphere_wire, &cur_edge)?;

            // The other edges of the face that end at the point get the new vertices.
            let ac2d = BRepAdaptorCurve2d::new(&cur_edge, &face)?;
            let f_pnt2d = ac2d.value(ac2d.first_parameter())?;
            let mut emap = IndexedMapOfShape::new();
            top_exp::map_shapes(&face, ShapeEnum::Edge, &mut emap);
            let mut ee = Vec::new();
            for e in emap.iter() {
                let edge = topods::edge(e)?;
                if !bt::degenerated(&edge) {
                    let (a, b) = top_exp::vertices(&edge, false);
                    if a.is_same(&v1) || b.is_same(&v1) {
                        ee.push(edge);
                    }
                }
            }
            for e in &ee {
                let e_forward = e.oriented(Orientation::Forward);
                e_forward.set_free(true);
                let (a, b) = top_exp::vertices(&e_forward, false);
                let eec = BRepAdaptorCurve2d::new(&e_forward, &face)?;
                let is_first = a.is_same(&v1);
                let (par, old_v, or) = if is_first {
                    (eec.first_parameter(), a, Orientation::Forward)
                } else {
                    (eec.last_parameter(), b, Orientation::Reversed)
                };
                let new_v = if eec.value(par)?.distance(&f_pnt2d) <= precision::confusion() {
                    &first_vert
                } else {
                    &end_vert
                };
                bb.remove(&e_forward, &old_v)?;
                bb.add(&e_forward, &new_v.oriented(or))?;
            }
            cur_first_vertex = end_vert;
        }
        let Some((_, sph_surf, _, _)) = &first else {
            return Err(no_curve);
        };

        // The piece of the sphere.
        let ends = |e: &Edge| -> Result<(Pnt2d, Pnt2d)> {
            let (c, f, l, _) = bt::curve_on_surface_sl(e, Some(sph_surf), &Location::default());
            let c = c.ok_or(Error::NullObject("BRepOffset_MakeOffset::CorrectConicalFaces"))?;
            Ok((c.value(f)?, c.value(l)?))
        };
        let (mut u_first, mut u_last) = (precision::REAL_LAST, precision::REAL_FIRST);
        let mut edges_of_wire = Vec::new();
        for x in topods::Iterator::of(&sphere_wire) {
            let edge = topods::edge(&x)?;
            let (p1, p2) = ends(&edge)?;
            edges_of_wire.push(edge);
            for p in [p1, p2] {
                if p.x() < u_first {
                    u_first = p.x();
                }
                if p.x() > u_last {
                    u_last = p.x();
                }
            }
        }
        let mut new_edges: Vec<Shape> = Vec::new();
        let mut first_edge = Edge::default();
        let mut p2d1 = Pnt2d::default();
        for i in 0..edges_of_wire.len() {
            first_edge = edges_of_wire[i].clone();
            p2d1 = ends(&first_edge)?.0;
            if (p2d1.x() - u_first).abs() <= precision::confusion() {
                edges_of_wire.remove(i);
                break;
            }
        }
        new_edges.push(first_edge.oriented(Orientation::Forward).into_shape());
        let (vf1, mut cur_vertex) = top_exp::vertices(&first_edge, false);
        for edge in &edges_of_wire {
            let (v1, v2) = top_exp::vertices(edge, false);
            if v1.is_same(&cur_vertex) || v2.is_same(&cur_vertex) {
                new_edges.push(edge.oriented(Orientation::Forward).into_shape());
                cur_vertex = if v1.is_same(&cur_vertex) { v2 } else { v1 };
            }
        }
        let (v_first, v_last) = if p2d1.y() > 0.0 { (p2d1.y(), PI / 2.0) } else { (-PI / 2.0, p2d1.y()) };
        let mf = MakeFace::surface_bounds(sph_surf, u_first, u_last, v_first, v_last, precision::confusion())?;
        let mut new_spherical_face = mf.face_result()?.clone();
        let mut deg_edge = Edge::default();
        for e in Explorer::find(&new_spherical_face, ShapeEnum::Edge) {
            deg_edge = topods::edge(&e)?;
            if bt::degenerated(&deg_edge) {
                break;
            }
        }
        let deg_vertex = top_exp::first_vertex(&deg_edge, false);
        let mut old_edge = Edge::default();
        for e in Explorer::find(&new_spherical_face, ShapeEnum::Edge) {
            old_edge = topods::edge(&e)?;
            let (v1, v2) = top_exp::vertices(&old_edge, false);
            if !v1.is_same(&deg_vertex) && !v2.is_same(&deg_vertex) {
                break;
            }
        }
        let (v1, v2) = top_exp::vertices(&old_edge, false);
        let mut substitutor = Substitution::new();
        substitutor.substitute(
            &v1.oriented(Orientation::Forward),
            &[vf1.oriented(Orientation::Forward).into_shape()],
        );
        if !v1.is_same(&v2) {
            substitutor.substitute(
                &v2.oriented(Orientation::Forward),
                &[cur_vertex.oriented(Orientation::Forward).into_shape()],
            );
        }
        substitutor.substitute(&old_edge.oriented(Orientation::Forward), &new_edges);
        substitutor.build(&new_spherical_face)?;
        if substitutor.is_copied(&new_spherical_face) {
            let copy = substitutor.copy(&new_spherical_face)?.first().cloned();
            new_spherical_face = topods::face(&copy.ok_or(Error::NoSuchObject("BRepTools_Substitution::Copy"))?)?;
        }

        // It goes into the shell.
        let shell = Iterator::next(&mut Explorer::find(&self.offset_shape, ShapeEnum::Shell));
        let shell = shell.ok_or(Error::NoSuchObject("BRepOffset_MakeOffset::CorrectConicalFaces"))?;
        shell.set_free(true);
        bb.add(&shell, &new_spherical_face)?;
        if !shell.closed() && bt::is_closed(&shell) {
            shell.set_closed(true);
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::Intersection3D`: intersects the parallel faces with each other and with the closing
    /// faces.
    pub fn intersection_3d(&mut self, inter: &mut Inter3d) -> Result<()> {
        // `build_shells_complete_inter` does it for solids of plane faces, under the same conditions as there.
        if self.inter
            && self.join == JoinType::Intersection
            && self.is_planar
            && !self.thickening
            && self.faces.is_empty()
            && is_solid(&self.shape)
        {
            return Ok(());
        }
        let mut offset_faces = Vec::new();
        make_list(&mut offset_faces, &self.init_offset_face, &self.faces);
        if !self.faces.is_empty() && self.join == JoinType::Arc {
            let in_side = self.offset < 0.0;
            inter.context_int_by_arc(
                &self.faces,
                in_side,
                &self.analyse,
                &self.init_offset_face,
                &mut self.init_offset_edge,
            )?;
        }
        if self.inter {
            inter.complet_int(&offset_faces, &self.init_offset_face)?;
            if self.join == JoinType::Intersection {
                tool::correct_orientation(
                    &self.face_comp,
                    &inter.new_edges,
                    &self.as_des,
                    &mut self.init_offset_face,
                    self.offset,
                )?;
            }
        } else {
            // Only neighbours.
            inter.connex_int_by_arc(&offset_faces, &self.face_comp, &self.analyse, &self.init_offset_face)?;
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::Intersection2D`: intersects the edges in each face that was cut.
    pub fn intersection_2d(&mut self, modif: &IndexedMapOfShape, new_edges: &IndexedMapOfShape) -> Result<()> {
        let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
        for x in modif.iter() {
            let f = topods::face(x)?;
            inter2d::compute(&self.as_des, &f, new_edges, self.tol, &self.edge_int_edges, &mut dmvv)?;
        }
        inter2d::fuse_vertices(&dmvv, &self.as_des, &mut self.image_vv)?;
        Ok(())
    }

    /// `BRepOffset_MakeOffset::MakeLoops`: cuts the faces of `modif` and the closing faces.
    pub fn make_loops(&mut self, modif: &IndexedMapOfShape) -> Result<()> {
        let lf: Vec<Shape> = modif.iter().filter(|f| !self.faces.contains(f)).cloned().collect();
        if self.join == JoinType::Intersection && self.inter && self.is_planar {
            Self::build_splits_of_trimmed_faces(&lf, &self.as_des, &mut self.image_offset)?;
        } else {
            self.make_loops.build(&lf, &self.as_des, &mut self.image_offset, &mut self.image_vv)?;
        }
        let in_side = !(self.offset > 0.0);
        self.make_loops.build_on_context(
            self.faces.keys(),
            &self.analyse,
            &self.as_des,
            &mut self.image_offset,
            in_side,
        )
    }

    /// `BRepOffset_MakeOffset::MakeFaces`: makes the faces again that were not cut, but have edges that were. C++ does
    /// not use its argument.
    pub fn make_faces(&mut self, _modif: &IndexedMapOfShape) -> Result<()> {
        let mut lof = Vec::new();
        for r in self.init_offset_face.roots() {
            let image = self.init_offset_face.image(r);
            let f = topods::face(image.first().ok_or(Error::NoSuchObject("BRepOffset_MakeOffset::MakeFaces"))?)?;
            if !self.image_offset.has_image(&f) {
                lof.push(f.into_shape());
            }
        }
        if self.join == JoinType::Intersection && self.inter && self.is_planar {
            Self::build_splits_of_trimmed_faces(&lof, &self.as_des, &mut self.image_offset)
        } else {
            self.make_loops.build_faces(&lof, &self.as_des, &mut self.image_offset)
        }
    }

    /// `BRepOffset_MakeOffset::MakeMissingWalls`: the walls between the free borders of the shell and those of the
    /// parallel shell.
    pub fn make_missing_walls(&mut self) -> Result<()> {
        // The vertex where a border starts: its edges, one after the other.
        let mut contours = IndexedDataMapOfShapeListOfShape::new();
        // Edge of a border: its face.
        let mut map_ef = DataMapOfShapeShape::new();
        fill_contours(&self.face_comp, &self.analyse, &mut contours, &mut map_ef)?;
        for (start_vertex, contour) in contours.iter() {
            self.make_walls_of_contour(&topods::vertex(start_vertex)?, contour, &map_ef)?;
        }
        Ok(())
    }

    /// The body of the loop over the contours in `MakeMissingWalls`.
    fn make_walls_of_contour(
        &mut self,
        start_vertex: &Vertex,
        contour: &[Shape],
        map_ef: &DataMapOfShapeShape,
    ) -> Result<()> {
        let null = Error::NullObject("BRepOffset_MakeOffset::MakeMissingWalls");
        let bb = Builder;
        let loc = Location::default();
        let conf = precision::confusion();
        let offset_val = self.offset.abs();
        let mut start_edge = Edge::default();
        let mut first_step = true;
        let mut prev_edge = Edge::default();
        let mut prev_vertex = start_vertex.clone();
        // The offset edge is not parallel to the edge.
        let mut is_build_from_scratch = false;
        for x in contour {
            let an_edge = topods::edge(x)?;
            let face_of_edge = topods::face(map_ef.find(&an_edge)?)?;
            if !self.init_offset_edge.has_image(&an_edge) {
                continue;
            }
            let (mut loe, mut loe2) = (Vec::new(), Vec::new());
            self.init_offset_edge.last_image(&an_edge, &mut loe);
            self.image_offset.last_image(loe.last().ok_or(null.clone())?, &mut loe2);
            let mut oe = there(topods::edge(loe2.last().ok_or(null.clone())?)?, "BRepOffset_MakeOffset::MakeMissingWalls")?;
            let (mut v4, mut v3) = top_exp::vertices(&oe, false);
            let (mut v1, mut v2) = top_exp::vertices(&an_edge, false);
            if v1.is_null() || v2.is_null() {
                return Err(null);
            }
            let (c, af, al) = bt::curve_transformed(&an_edge)?;
            if v3.is_null() && v4.is_null() {
                // The offset edge gets its vertices when it is cut at its crossings. Where that has failed, it gets
                // vertices at the parameters of the edge, which may be wrong points.
                let oe_ori = oe.orientation();
                oe.set_orientation(Orientation::Forward);
                let oec = bt::curve_transformed(&oe)?.0.ok_or(null.clone())?;
                let tol = cmax(bt::try_tolerance_vertex(&v1)?, bt::try_tolerance_vertex(&v2)?);
                let oev1 = bb.make_vertex(&oec.value(af)?, tol);
                let oev2 = bb.make_vertex(&oec.value(al)?, tol);
                bb.add(&oe, &oev1.oriented(Orientation::Forward))?;
                bb.add(&oe, &oev2.oriented(Orientation::Reversed))?;
                bb.range(&oe, af, al, false)?;
                oe.set_orientation(oe_ori);
                (v4, v3) = top_exp::vertices(&oe, false);
            }
            if v3.is_null() || v4.is_null() {
                return Err(null);
            }
            if let Some(c) = c.as_ref().filter(|c| !c.is_closed() && !c.is_periodic()) {
                let pnt_f = bt::try_pnt(&v1)?;
                let pnt_l = bt::try_pnt(&v2)?;
                let dist_e = pnt_f.square_distance(&pnt_l);
                if dist_e < precision::square_confusion() {
                    // Not closed, but both ends at one point.
                    continue;
                }
                let edge_tol = bt::tolerance_edge(&an_edge);
                if dist_e < edge_tol {
                    let pnt_of = bt::try_pnt(&v4)?;
                    let pnt_ol = bt::try_pnt(&v3)?;
                    if pnt_of.square_distance(&pnt_ol) > gp::resolution() {
                        let sin_value = cmin(2.0 * edge_tol / pnt_of.distance(&pnt_ol), 1.0);
                        let max_angle = cmin(sin_value.asin().abs(), std::f64::consts::FRAC_PI_4);
                        let current_angle =
                            Vec3::from_points(&pnt_f, &pnt_l).angle(&Vec3::from_points(&pnt_of, &pnt_ol))?;
                        if matches!(c.as_ref(), Curve::Line(_)) && current_angle.abs() > max_angle {
                            is_build_from_scratch = true;
                            self.is_perform_sewing = true;
                            continue;
                        }
                    }
                }
            }

            let mut to_reverse = false;
            if !v1.is_same(&prev_vertex) {
                std::mem::swap(&mut v1, &mut v2);
                std::mem::swap(&mut v3, &mut v4);
                to_reverse = true;
            }

            oe.set_orientation(an_edge.orientation().reverse());
            let arc_on_v2 = self.join == JoinType::Arc && self.init_offset_edge.has_image(&v2);
            let mut e4 = if first_step || is_build_from_scratch {
                let e4 = MakeEdge::from_vertices(&v1, &v4)?.edge()?.clone();
                if first_step {
                    start_edge = e4.clone();
                }
                e4
            } else {
                prev_edge.clone()
            };
            let mut e3 = if v2.is_same(start_vertex) && !arc_on_v2 {
                start_edge.clone()
            } else {
                MakeEdge::from_vertices(&v2, &v3)?.edge()?.clone()
            };
            e4.reverse();
            if is_build_from_scratch {
                e3.reverse();
                e4.reverse();
            }

            let edge_fwd = an_edge.oriented(Orientation::Forward);
            let par_v1 = bt::parameter(&v1, &edge_fwd)?;
            let par_v2 = bt::parameter(&v2, &edge_fwd)?;
            let mut the_wire = bb.make_wire();
            for e in [&an_edge, &e3, &oe, &e4] {
                if to_reverse {
                    bb.add(&the_wire, &e.reversed())?;
                } else {
                    bb.add(&the_wire, e)?;
                }
            }
            brep_lib::build_curves3d(&the_wire, self.tol, Continuity::C1, 14, 0)?;
            the_wire.set_closed(true);
            let mut new_face = Face::default();
            let mut the_surf: Option<HSurface> = None;
            let ba_curve = BRepAdaptorCurve::new(&an_edge)?;
            let ba_curve_oe = BRepAdaptorCurve::new(&oe)?;
            let mut fpar = ba_curve.first_parameter();
            let mut lpar = ba_curve.last_parameter();
            let p_on_e = ba_curve.d0(fpar)?;
            let p_on_oe = ba_curve_oe.d0(fpar)?;
            // gce_MakeDir leaves the direction X when the points coincide.
            let offset_dir = if p_on_e.distance(&p_on_oe) <= gp::resolution() {
                Dir::DX
            } else {
                Dir::from_xyz(p_on_oe.xyz() - p_on_e.xyz())?
            };
            let mut edge_line2d: Option<HCurve2d> = None;
            let mut oe_line2d: Option<HCurve2d> = None;
            let mut is_planar = false;
            if ba_curve.get_type() == CurveType::Circle && ba_curve_oe.get_type() == CurveType::Circle {
                let circ = ba_curve.circle()?;
                let circ_oe = ba_curve_oe.circle()?;
                let axis_line = Lin::new(*circ.axis());
                let mut circ_axis_dir = *circ.axis().direction();
                if circ.axis().is_parallel(circ_oe.axis(), conf) && axis_line.contains(circ_oe.location(), conf) {
                    if (circ.radius() - circ_oe.radius()).abs() <= conf {
                        let cyl = Cylinder::new(Ax3::from_ax2(circ.position()), circ.radius())?;
                        the_surf = Some(Arc::new(Surface::Cylinder(CylindricalSurface::from_cylinder(&cyl))));
                    } else if circ.location().distance(circ_oe.location()) <= conf {
                        // A plane ring, made here when the circles are whole.
                        is_planar = true;
                        if ba_curve.d0(lpar)?.distance(&p_on_e) <= precision::p_confusion() {
                            let (outer, inner) =
                                if circ.radius() > circ_oe.radius() { (&an_edge, &oe) } else { (&oe, &an_edge) };
                            let pl: HSurface =
                                Arc::new(Surface::Plane(Plane::from_pnt_dir(*circ.location(), circ_axis_dir)));
                            let mut wires = Vec::new();
                            for (i, e) in [outer, inner].into_iter().enumerate() {
                                let mut w = bb.make_wire();
                                bb.add(&w, e)?;
                                let face = bb.make_face(Some(pl.clone()), conf);
                                bb.add(&face, &w)?;
                                let is_hole = occt_inttools::fclass2d::FClass2d::new(&face, conf)?.is_hole();
                                if is_hole == (i == 0) {
                                    w = bb.make_wire();
                                    bb.add(&w, &e.reversed())?;
                                }
                                wires.push(w);
                            }
                            new_face = bb.make_face(Some(pl), conf);
                            for w in &wires {
                                bb.add(&new_face, w)?;
                            }
                        }
                    } else {
                        let mut the_cone =
                            gce::make_cone(circ.location(), circ_oe.location(), circ.radius(), circ_oe.radius())?;
                        let mut the_ax3 = Ax3::from_ax2(circ.position());
                        if circ_axis_dir.dot(the_cone.axis().direction()) < 0.0 {
                            the_ax3.z_reverse();
                            circ_axis_dir.reverse();
                        }
                        the_cone.set_position(the_ax3);
                        the_surf = Some(Arc::new(Surface::Cone(ConicalSurface::from_cone(&the_cone))));
                    }
                    if !is_planar {
                        let surf = the_surf.as_ref().ok_or(null.clone())?;
                        let el = line2d(0.0, 0.0, Dir2d::DX);
                        bb.update_edge_pcurve(&an_edge, Some(el.clone()), Some(surf), &loc, conf)?;
                        edge_line2d = Some(el);
                        let coeff = if offset_dir.dot(&circ_axis_dir) > 0.0 { 1.0 } else { -1.0 };
                        let ol = line2d(0.0, offset_val * coeff, Dir2d::DX);
                        bb.update_edge_pcurve(&oe, Some(ol.clone()), Some(surf), &loc, conf)?;
                        oe_line2d = Some(ol);
                        let a_line2d = line2d(par_v2, 0.0, Dir2d::new(0.0, coeff)?);
                        let a_line2d2 = line2d(par_v1, 0.0, Dir2d::new(0.0, coeff)?);
                        if e3.is_same(&e4) {
                            if coeff > 0.0 {
                                bb.update_edge_pcurves(&e3, Some(a_line2d), Some(a_line2d2), Some(surf), &loc, conf)?;
                            } else {
                                bb.update_edge_pcurves(&e3, Some(a_line2d2), Some(a_line2d), Some(surf), &loc, conf)?;
                                the_wire = bb.make_wire();
                                bb.add(&the_wire, &an_edge.oriented(Orientation::Reversed))?;
                                bb.add(&the_wire, &e4)?;
                                bb.add(&the_wire, &oe.oriented(Orientation::Forward))?;
                                bb.add(&the_wire, &e3)?;
                                the_wire.set_closed(true);
                            }
                        } else {
                            for e in [&e3, &e4] {
                                bb.same_parameter(e, false)?;
                                bb.same_range(e, false)?;
                            }
                            bb.update_edge_pcurve(&e3, Some(a_line2d), Some(surf), &loc, conf)?;
                            bb.range_on_surface(&e3, Some(surf), &loc, 0.0, offset_val)?;
                            bb.update_edge_pcurve(&e4, Some(a_line2d2), Some(surf), &loc, conf)?;
                            bb.range_on_surface(&e4, Some(surf), &loc, 0.0, offset_val)?;
                        }
                        new_face = MakeFace::surface_wire(surf, &the_wire, true)?.face_result()?.clone();
                    }
                }
            }
            if new_face.is_null() {
                let edge_tol = bt::tolerance_edge(&an_edge);
                // MakeFace would raise the tolerances of the input shape.
                let find_plane = FindSurface::new(&the_wire, edge_tol, true, false)?;
                is_planar = false;
                if find_plane.found() && find_plane.tolerance_reached() <= edge_tol {
                    let (gc, f, l) = bt::curve_transformed(&an_edge)?;
                    let Some(Surface::Plane(pln)) = find_plane.surface().map(AsRef::as_ref) else {
                        return Err(null);
                    };
                    let pln = pln.pln();
                    if compute_max_dist(&pln, &gc.ok_or(null.clone())?, f, l)? <= edge_tol {
                        let mf = MakeFace::surface_wire(
                            &Arc::new(Surface::Plane(Plane::from_pln(&pln))),
                            &the_wire,
                            true,
                        )?;
                        if mf.is_done() {
                            new_face = mf.face_result()?.clone();
                            for x in topods::Iterator::of(&the_wire) {
                                let e = topods::edge(&x)?;
                                if e.is_same(&an_edge) {
                                    continue;
                                }
                                let (gc, f, l) = bt::curve_transformed(&e)?;
                                bb.update_edge_tol(&e, compute_max_dist(&pln, &gc.ok_or(null.clone())?, f, l)?)?;
                            }
                            is_planar = true;
                        }
                    }
                }
                if !is_planar {
                    // A ruled surface.
                    let (edge_curve, f, l) = bt::curve_transformed(&an_edge)?;
                    (fpar, lpar) = (f, l);
                    let (offset_curve, fpar_oe, lpar_oe) = bt::curve_transformed(&oe)?;
                    let trimmed = |c: Option<HCurve>, f: f64, l: f64| -> Result<HCurve> {
                        let c = c.ok_or(Error::NullObject("BRepOffset_MakeOffset::MakeMissingWalls"))?;
                        Ok(Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(c, f, l)?)))
                    };
                    let mut thrusec = GeomFillGenerator::new();
                    thrusec.add_curve(&trimmed(edge_curve, fpar, lpar)?)?;
                    thrusec.add_curve(&trimmed(offset_curve, fpar_oe, lpar_oe)?)?;
                    thrusec.perform(precision::p_confusion())?;
                    let surf: HSurface = Arc::new(Surface::BSpline(thrusec.into_surface().ok_or(null.clone())?));
                    let (uf, ul, vf, vl) = surf.bounds();
                    let el = line2d(0.0, vf, Dir2d::DX);
                    bb.update_edge_pcurve(&an_edge, Some(el.clone()), Some(&surf), &loc, conf)?;
                    edge_line2d = Some(el);
                    let ol = line2d(0.0, vl, Dir2d::DX);
                    bb.update_edge_pcurve(&oe, Some(ol.clone()), Some(&surf), &loc, conf)?;
                    oe_line2d = Some(ol);
                    let (u_on_v1, u_on_v2) = if to_reverse { (ul, uf) } else { (uf, ul) };
                    let a_line2d = line2d(u_on_v2, 0.0, Dir2d::DY);
                    let a_line2d2 = line2d(u_on_v1, 0.0, Dir2d::DY);
                    if e3.is_same(&e4) {
                        bb.update_edge_pcurves(&e3, Some(a_line2d), Some(a_line2d2), Some(&surf), &loc, conf)?;
                        bb.update_edge_curve(&e3, Some(Arc::new(surf.u_iso(uf)?)), &loc, conf)?;
                        bb.range(&e3, vf, vl, false)?;
                    } else {
                        for e in [&e3, &e4] {
                            bb.same_parameter(e, false)?;
                            bb.same_range(e, false)?;
                        }
                        bb.update_edge_pcurve(&e3, Some(a_line2d), Some(&surf), &loc, conf)?;
                        bb.range_on_surface(&e3, Some(&surf), &loc, vf, vl)?;
                        bb.update_edge_pcurve(&e4, Some(a_line2d2), Some(&surf), &loc, conf)?;
                        bb.range_on_surface(&e4, Some(&surf), &loc, vf, vl)?;
                        bb.update_edge_curve(&e3, Some(Arc::new(surf.u_iso(u_on_v2)?)), &loc, conf)?;
                        bb.range(&e3, vf, vl, true)?;
                        bb.update_edge_curve(&e4, Some(Arc::new(surf.u_iso(u_on_v1)?)), &loc, conf)?;
                        bb.range(&e4, vf, vl, true)?;
                    }
                    new_face = MakeFace::surface_wire(&surf, &the_wire, true)?.face_result()?.clone();
                    the_surf = Some(surf);
                }
            }
            if !is_planar {
                let surf = the_surf.as_ref().ok_or(null.clone())?;
                let el = edge_line2d.as_ref().ok_or(null.clone())?;
                let ol = oe_line2d.as_ref().ok_or(null.clone())?;
                let fpar_oe = ba_curve_oe.first_parameter();
                let lpar_oe = ba_curve_oe.last_parameter();
                if (fpar - fpar_oe).abs() > conf {
                    slanted_side(if to_reverse { &e3 } else { &e4 }, surf, el.value(fpar)?, ol.value(fpar_oe)?)?;
                }
                if (lpar - lpar_oe).abs() > conf {
                    slanted_side(if to_reverse { &e4 } else { &e3 }, surf, el.value(lpar)?, ol.value(lpar_oe)?)?;
                }
                // A plane face has no pcurves to work on.
                brep_lib::same_parameter_shape(&new_face, 1.0e-5, false)?;
                tools::update(&new_face);
            }
            let or = orientation_of_edge_in_face(&an_edge, &face_of_edge);
            if orientation_of_edge_in_face(&an_edge, &new_face) != or.reverse() {
                new_face.reverse();
            }
            self.walls.push(new_face.into_shape());
            if arc_on_v2 {
                let image = self.init_offset_edge.image(&v2);
                let mut an_arc = topods::edge(image.first().ok_or(null.clone())?)?;
                let (arc_v1, arc_v2) = top_exp::vertices(&an_arc, false);
                let arc_reverse = !arc_v1.is_same(&v3);
                let arc_v2 = if arc_reverse { arc_v1 } else { arc_v2 };
                let mut ea1 = e3.reversed();
                if to_reverse {
                    ea1.reverse();
                }
                let mut ea2 = if v2.is_same(start_vertex) {
                    start_edge.clone()
                } else {
                    MakeEdge::from_vertices(&v2, &arc_v2)?.edge()?.clone()
                };
                an_arc.set_orientation(if arc_reverse { Orientation::Reversed } else { Orientation::Forward });
                if ea1.orientation() == Orientation::Reversed {
                    an_arc.reverse();
                }
                ea2.set_orientation(ea1.orientation().reverse());
                let arc_wire = bb.make_wire();
                bb.add(&arc_wire, &ea1)?;
                bb.add(&arc_wire, &an_arc)?;
                bb.add(&arc_wire, &ea2)?;
                brep_lib::build_curves3d(&arc_wire, self.tol, Continuity::C1, 14, 0)?;
                arc_wire.set_closed(true);
                let arc_face = make_face_wire(&arc_wire, true)?.1.ok_or(null.clone())?;
                tools::update(&arc_face);
                self.walls.push(arc_face.into_shape());
                prev_edge = ea2.oriented(Orientation::Forward);
                prev_vertex = v2;
            } else if is_build_from_scratch {
                prev_edge = e4;
                prev_vertex = v1;
                is_build_from_scratch = false;
            } else {
                prev_edge = e3;
                prev_vertex = v2;
            }
            first_step = false;
        }
        Ok(())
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
        let make_solid = self.shape.shape_type() == ShapeEnum::Solid || self.thickening;
        self.offset_shape = self.solid_of_shells(self.thickening && self.offset > 0.0, make_solid)?;
        Ok(())
    }

    /// What `MakeSolid` and `CorrectConicalFaces` do with the shells of the offset shape: one solid of the closed ones,
    /// if `make_solid`, and a compound when others are left over or the solid falls apart. `reversed`: the shells are
    /// turned round.
    fn solid_of_shells(&self, reversed: bool, make_solid: bool) -> Result<Shape> {
        let b = Builder;
        let mut nb_shell = 0;
        let mut s1 = Shape::default();
        let nc = b.make_compound();
        let mut sol = b.make_solid();
        sol.set_closed(true);
        for s in Explorer::find(&self.offset_shape, ShapeEnum::Shell) {
            let mut sh = topods::shell(&s)?;
            if reversed {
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
        Ok(match (sol_is_null, nc_is_null) {
            (false, false) => {
                b.add(&nc, &sol)?;
                nc.into_shape()
            }
            (true, false) if nb_shell == 1 => s1,
            (false, true) => sol.into_shape(),
            _ => nc.into_shape(),
        })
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

    /// `BRepOffset_MakeOffset::EncodeRegularity`: marks the edges at which the faces of the result are tangent because
    /// of what they were made from.
    pub fn encode_regularity(&mut self) -> Result<()> {
        if self.offset_shape.is_null() {
            return Ok(());
        }
        let b = Builder;
        let mut ms = MapOfShape::new();
        for x in Explorer::find(&self.offset_shape, ShapeEnum::Edge) {
            let oe = topods::edge(&x)?;
            brep_lib::build_curve3d(&oe, self.tol, Continuity::C1, 14, 0)?;
            if !ms.add(&oe) {
                continue;
            }
            let roe = if self.image_offset.is_image(&oe) {
                topods::edge(self.image_offset.root(&oe)?)?
            } else {
                oe.clone()
            };
            let lof_of = self.as_des.ascendant(&roe);
            let [f1, f2] = lof_of.as_slice() else {
                continue;
            };
            let f1 = topods::face(f1)?;
            let f2 = topods::face(f2)?;
            if f1.is_null() || f2.is_null() {
                continue;
            }
            let root1 = self.init_offset_face.root(&f1)?;
            let root2 = self.init_offset_face.root(&f2)?;
            let types = (root1.shape_type(), root2.shape_type());
            if f1.is_same(&f2) {
                if bt::is_closed_on_face(&oe, &f1) {
                    if self.join == JoinType::Intersection {
                        // The edges are not in `init_offset_edge` then.
                        let st = BRepAdaptorSurface::new(&f1, false)?.get_type();
                        if matches!(
                            st,
                            SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus
                        ) {
                            b.continuity_faces(&oe, &f1, &f1, Continuity::CN)?;
                        }
                    } else if self.init_offset_edge.is_image(&roe) && types == (ShapeEnum::Face, ShapeEnum::Face) {
                        let f_root = topods::face(root1)?;
                        let ei = topods::edge(self.init_offset_edge.image_from(&roe)?)?;
                        let conti = bt::continuity_faces(&ei, &f_root, &f_root);
                        if conti == Continuity::CN {
                            b.continuity_faces(&oe, &f1, &f1, Continuity::CN)?;
                        } else if conti > Continuity::C0 {
                            b.continuity_faces(&oe, &f1, &f1, Continuity::G1)?;
                        }
                    }
                }
                continue;
            }
            // Tangent are: the sphere and the pipe of a vertex and its edge, the pipe and the face of an edge and its
            // face, the faces of tangent faces, the pipes of tangent edges.
            let has_end = |e: &Shape, v: &Shape| -> Result<bool> {
                let (v1, v2) = top_exp::vertices(&topods::edge(e)?, false);
                Ok(v1.is_same(v) || v2.is_same(v))
            };
            let has_edge = |f: &Shape, e: &Shape| Explorer::find(f, ShapeEnum::Edge).any(|x| x.is_same(e));
            let is_g1 = match types {
                (ShapeEnum::Edge, ShapeEnum::Vertex) => has_end(root1, root2)?,
                (ShapeEnum::Vertex, ShapeEnum::Edge) => has_end(root2, root1)?,
                (ShapeEnum::Face, ShapeEnum::Edge) => has_edge(root1, root2),
                (ShapeEnum::Edge, ShapeEnum::Face) => has_edge(root2, root1),
                (ShapeEnum::Face, ShapeEnum::Face) => {
                    let mut le = Vec::new();
                    tool::find_common_shapes_of_type(root1, root2, ShapeEnum::Edge, &mut le);
                    match le.as_slice() {
                        [ed] if self.analyse.has_ancestor(ed) => {
                            let li = self.analyse.edge_type(&topods::edge(ed)?)?;
                            li.len() == 1 && li[0].kind() == TypeOfConcavity::Tangential
                        }
                        _ => false,
                    }
                }
                (ShapeEnum::Edge, ShapeEnum::Edge) => {
                    let mut lv = Vec::new();
                    tool::find_common_shapes_of_type(root1, root2, ShapeEnum::Vertex, &mut lv);
                    if let [v] = lv.as_slice() {
                        let mut le_tg = Vec::new();
                        self.analyse.tangent_edges(&topods::edge(root1)?, &topods::vertex(v)?, &mut le_tg)?;
                        le_tg.iter().any(|e| e.is_same(root2))
                    } else {
                        false
                    }
                }
                _ => false,
            };
            if is_g1 {
                b.continuity_faces(&oe, &f1, &f2, Continuity::G1)?;
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::CheckInputData`: false when the shape cannot be offset; `error` says why.
    pub fn check_input_data(&mut self) -> Result<bool> {
        self.error = OffsetError::NoError;
        self.bad_shape = Shape::default();
        // Is there an offset at all?
        if self.offset.abs() <= self.tol && !self.face_offset.iter().any(|(_, o)| o.abs() > self.tol) {
            self.error = OffsetError::NullOffset;
            return Ok(false);
        }
        if !is_connected_shell(&self.face_comp)? {
            self.error = OffsetError::NotConnectedShell;
            return Ok(false);
        }
        // Normals and continuity, on 21 x 21 points and at the vertices.
        let pnt_per_dim = 20;
        let mut presence_map = HashSet::new();
        for x in Explorer::find(&self.face_comp, ShapeEnum::Face) {
            let f = topods::face(&x)?;
            // The same face at another place has the same geometry.
            if !presence_map.insert(f.tshape_addr()) {
                continue;
            }
            let surf = bt::surface(&f).0.ok_or(Error::NullObject("BRepOffset_MakeOffset::CheckInputData"))?;
            let (umin, umax, vmin, vmax) = occt_bnd::brep_bnd_lib::uv_bounds(&f)?;
            if surf.continuity() == occt_geom::Shape::C0 {
                self.error = OffsetError::C0Geometry;
                return Ok(false);
            }
            // At these points the normal may be missing.
            let mut bad3d_pnts = Vec::new();
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                let e = topods::edge(&e)?;
                if bt::degenerated(&e) {
                    let v = there(top_exp::first_vertex(&e, false), "BRepOffset_MakeOffset::CheckInputData")?;
                    bad3d_pnts.push(bt::try_pnt(&v)?);
                }
            }
            for i in 0..=pnt_per_dim {
                let u = umin + (umax - umin) * f64::from(i) / f64::from(pnt_per_dim);
                for j in 0..=pnt_per_dim {
                    let v = vmin + (vmax - vmin) * f64::from(j) / f64::from(pnt_per_dim);
                    self.error = check_single_point(u, v, &surf, &bad3d_pnts)?;
                    if self.error != OffsetError::NoError {
                        return Ok(false);
                    }
                }
            }
            for v in Explorer::find(&f, ShapeEnum::Vertex) {
                let p = bt::parameters(&topods::vertex(&v)?, &f)?;
                self.error = check_single_point(p.x(), p.y(), &surf, &bad3d_pnts)?;
                if self.error != OffsetError::NoError {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// `BRepOffset_MakeOffset::RemoveInternalEdges`: removes the edges inside a face that no other face has.
    pub fn remove_internal_edges(&mut self) -> Result<()> {
        let mut dmelf = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&self.offset_shape, ShapeEnum::Edge, ShapeEnum::Face, &mut dmelf);
        for f in Explorer::find(&self.offset_shape, ShapeEnum::Face) {
            let mut liw = Vec::new();
            for w in Explorer::find(&f, ShapeEnum::Wire) {
                let mut remove_wire = true;
                let mut lie = Vec::new();
                for e in Explorer::find(&w, ShapeEnum::Edge) {
                    if e.orientation() == Orientation::Internal && dmelf.seek(&e).is_some_and(|l| l.len() == 1) {
                        lie.push(e);
                    } else {
                        remove_wire = false;
                    }
                }
                if remove_wire {
                    liw.push(w);
                } else if !lie.is_empty() {
                    remove_shapes(&w, &lie)?;
                }
            }
            if !liw.is_empty() {
                remove_shapes(&f, &liw)?;
            }
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::IntersectEdges`: makes the edges of the parallel faces longer and intersects those of
    /// each face with each other.
    pub fn intersect_edges(
        &mut self,
        the_faces: &[Shape],
        the_map_sf: &mut DataMapOfShapeOffset,
        the_mes: &mut DataMapOfShapeShape,
        the_build: &mut DataMapOfShapeShape,
        the_as_des: &HAsDes,
        the_as_des2d: &HAsDes,
    ) -> Result<()> {
        let mut dmvv = IndexedDataMapOfShapeListOfShape::new();
        // Edges made from edges.
        let mut mfv = IndexedMapOfShape::new();
        for x in the_faces {
            let f = topods::face(x)?;
            if !inter2d::connex_int_by_int(
                &f,
                the_map_sf.change_find(&f)?,
                the_mes,
                the_build,
                the_as_des,
                the_as_des2d,
                self.offset,
                bt::tolerance_face(&f),
                &self.analyse,
                &mut mfv,
                &mut self.image_vv,
                &mut self.edge_int_edges,
                &mut dmvv,
            )? {
                self.error = OffsetError::CannotExtentEdge;
                return Ok(());
            }
        }
        // Edges made from vertices.
        for x in mfv.iter() {
            let f = topods::face(x)?;
            inter2d::connex_int_by_int_in_vert(
                &f,
                the_map_sf.change_find(&f)?,
                the_mes,
                the_build,
                the_as_des,
                the_as_des2d,
                bt::tolerance_face(&f),
                &self.analyse,
                &mut dmvv,
            )?;
        }
        if !inter2d::fuse_vertices(&dmvv, the_as_des2d, &mut self.image_vv)? {
            self.error = OffsetError::CannotFuseVertices;
        }
        Ok(())
    }

    /// `BRepOffset_MakeOffset::IsPlanar`: whether all faces are plane. Fills `face_planface_map` with plane faces for
    /// those that are flat.
    fn is_planar(&mut self) -> Result<bool> {
        let bb = Builder;
        let mut is_non_planar_found = false;
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let f = topods::face(&x)?;
            let bas = BRepAdaptorSurface::new(&f, false)?;
            if bas.get_type() == SurfaceType::Plane {
                continue;
            }
            if !self.is_linearization_allowed {
                is_non_planar_found = true;
                continue;
            }
            let surf = bt::surface_transformed(&f)?.ok_or(Error::NullObject("BRepOffset_MakeOffset::IsPlanar"))?;
            let Some(mut pln) = occt_geomfill::geomlib::planar_surface(&surf, precision::confusion())? else {
                is_non_planar_found = true;
                continue;
            };
            let (u1, u2, v1, v2) = surf.bounds();
            let middle = |a: f64, b: f64| match (precision::is_infinite(a), precision::is_infinite(b)) {
                (false, false) => (a + b) / 2.0,
                (true, false) => b - 1.0,
                (false, true) => a + 1.0,
                (true, true) => 0.0,
            };
            let d = bas.d1(middle(u1, u2), middle(v1, v2))?;
            let norm = d.d1u.crossed(&d.d1v);
            let mut pln_norm = *pln.position().direction();
            if norm.dot(&Vec3::from_dir(&pln_norm)) < 0.0 {
                pln_norm.reverse();
                let ax = Ax1::new(*pln.position().location(), pln_norm);
                pln.set_axis(&ax)?;
            }
            let plane: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&pln)));
            let planar_face = bb.make_face(Some(plane), bt::tolerance_face(&f));
            let face_forward = f.oriented(Orientation::Forward);
            for w in topods::Iterator::of(&face_forward) {
                bb.add(&planar_face, &w)?;
            }
            remove_seam_and_degenerated_edges(&planar_face, &face_forward)?;
            self.face_planface_map.bind(&f, planar_face.as_shape().clone());
            if self.faces.contains(&f) {
                self.faces.remove_key(&f);
                self.faces.add(&planar_face);
            }
        }
        Ok(!is_non_planar_found)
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

/// std::max of C++.
fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// The shape, or an error when it is null, where C++ would read through the null handle.
fn there<T: std::ops::Deref<Target = Shape>>(s: T, what: &'static str) -> Result<T> {
    if s.is_null() {
        Err(Error::NullObject(what))
    } else {
        Ok(s)
    }
}

/// The shape turned the way `or`, or against it when it is turned round itself.
fn turned_as(s: &Shape, or: Orientation) -> Shape {
    s.oriented(if s.orientation() == Orientation::Reversed { or.reverse() } else { or })
}

fn line2d(x: f64, y: f64, d: Dir2d) -> HCurve2d {
    Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(x, y), d)))
}

/// In `MakeMissingWalls`: gives the side of a wall whose ends have different parameters on both borders the straight
/// line from `p` to `p_oe` as pcurve, and the curve in space that belongs to it.
fn slanted_side(e: &Edge, surf: &HSurface, p: Pnt2d, p_oe: Pnt2d) -> Result<()> {
    let conf = precision::confusion();
    let a_line2d = gce::make_line2d(p, p_oe)?;
    let (first_par, last_par) = (0.0, p.distance(&p_oe));
    let ac2d = Geom2dAdaptorCurve::with_bounds(&a_line2d, first_par, last_par)?;
    let con_s = CurveOnSurface::new(ac2d.into(), GeomAdaptorSurface::new(surf)?.into())?;
    let r = build_curve3d(conf, &con_s, first_par, last_par, occt_geom::Shape::C1, 14, 30)?;
    let loc = Location::default();
    let bb = Builder;
    bb.update_edge_curve(e, r.curve, &loc, r.max_deviation)?;
    bb.update_edge_pcurve(e, Some(a_line2d), Some(surf), &loc, r.max_deviation)?;
    bb.range(e, first_par, last_par, false)?;
    Ok(())
}

/// `OrientationOfEdgeInFace`: External when the edge is not in the face.
pub fn orientation_of_edge_in_face(the_edge: &Edge, the_face: &Face) -> Orientation {
    Explorer::find(the_face, ShapeEnum::Edge)
        .find(|e| e.is_same(the_edge))
        .map_or(Orientation::External, |e| e.orientation())
}

/// `GetEdgePoints`: the first, the middle and the last point of the edge.
pub fn get_edge_points(an_edge: &Edge, a_face: &Face) -> Result<(Pnt, Pnt, Pnt)> {
    let (Some(curve), f, l, _) = bt::curve_on_surface(an_edge, a_face) else {
        return Err(Error::NullObject("GetEdgePoints"));
    };
    let f2d = curve.value(f)?;
    let l2d = curve.value(l)?;
    let m2d = curve.value(0.5 * (f + l))?;
    let surf = bt::surface_transformed(a_face)?.ok_or(Error::NullObject("GetEdgePoints"))?;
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
    let mut edges: Vec<Edge> = Vec::new();
    for x in Explorer::find(a_shape, ShapeEnum::Face) {
        let face = topods::face(&x)?;
        for w in topods::Iterator::of(&face) {
            let mut wexp = WireExplorer::with_face(&topods::wire(&w)?, &face)?;
            while wexp.more() {
                occt_parallel::tick();
                let edge = wexp.current().clone();
                wexp.next()?;
                if bt::degenerated(&edge) {
                    continue;
                }
                if analyser.edge_type(&edge)?.first().is_some_and(|i| i.kind() == TypeOfConcavity::FreeBound) {
                    map_ef.bind(&edge, x.clone());
                    edges.push(edge);
                }
            }
        }
    }
    while !edges.is_empty() {
        occt_parallel::tick();
        let start_edge = edges.remove(0);
        let (start_vertex, mut cur_vertex) = top_exp::vertices(&start_edge, true);
        let mut contour = vec![start_edge.into_shape()];
        while !cur_vertex.is_same(&start_vertex) {
            occt_parallel::tick();
            let next = edges.iter().position(|e| {
                let (v1, v2) = top_exp::vertices(e, false);
                v1.is_same(&cur_vertex) || v2.is_same(&cur_vertex)
            });
            // C++ searches for ever when the border does not close.
            let next = next.ok_or(Error::NotDone("FillContours: the free border does not close"))?;
            let edge = edges.remove(next);
            let (v1, v2) = top_exp::vertices(&edge, false);
            cur_vertex = if v1.is_same(&cur_vertex) { v2 } else { v1 };
            contour.push(edge.into_shape());
        }
        contours.add(&start_vertex, contour);
    }
    Ok(())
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
        let tol_v = bt::try_tolerance_vertex(&topods::vertex(&v)?)?;
        if tol_v > *tol {
            *tol = tol_v;
        }
    }
    Ok(())
}

/// `UpdateInitOffset`: links the shapes in `init_offset` to what `image_offset` made of their images, as far as it is
/// in `offset_shape`.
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

/// `UpdateTolerance`: raises the tolerances of the edges and vertices of the new faces to what they need, and forgets the
/// points on curves of the vertices. Closing faces and the faces of `the_init_shape` stay as they are.
pub fn update_tolerance(s: &Shape, faces: &IndexedMapOfShape, the_init_shape: &Shape) -> Result<()> {
    let b = Builder;
    let mut view = MapOfShape::new();
    for f in faces.iter() {
        for e in Explorer::find(f, ShapeEnum::Edge) {
            view.add(&e);
        }
    }
    let mut map_init_f = MapOfShape::new();
    if !the_init_shape.is_null() {
        for f in Explorer::find(the_init_shape, ShapeEnum::Face) {
            map_init_f.add(&f);
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                view.add(&e);
                for v in topods::Iterator::of(&e) {
                    view.add(&v);
                }
            }
        }
    }
    let null = Error::NullObject("BRepOffset_MakeOffset::UpdateTolerance");
    for f in Explorer::find(s, ShapeEnum::Face) {
        if faces.contains(&f) || map_init_f.contains(&f) {
            continue;
        }
        let bas = BRepAdaptorSurface::new(&topods::face(&f)?, false)?;
        for x in Explorer::find(&f, ShapeEnum::Edge) {
            let e = topods::edge(&x)?;
            let mut is_updated = false;
            let curr_tol = bt::tolerance_edge(&e);
            if bas.get_type() == SurfaceType::Plane {
                // The check of the edge does not see a plane without a pcurve.
                let (crv, first, last) = bt::curve_transformed(&e)?;
                let max_dist = compute_max_dist(&bas.plane()?, &crv.ok_or(null.clone())?, first, last)?;
                if max_dist > curr_tol {
                    b.update_edge_tol(&e, max_dist)?;
                    is_updated = true;
                }
            }
            if view.add(&e) {
                e.set_locked(false);
                let tol = EdgeCheck::new(&e)?.tolerance()?;
                if tol > curr_tol {
                    b.update_edge_tol(&e, tol)?;
                    is_updated = true;
                }
            }
            if is_updated {
                let tol = bt::tolerance_edge(&e);
                let (v1, v2) = top_exp::vertices(&e, false);
                for v in [v1, v2] {
                    if v.is_null() {
                        return Err(null);
                    }
                    v.set_locked(false);
                    if view.add(&v) {
                        let tv = v.tshape().ok_or(null.clone())?;
                        tv.vertex_data_mut().ok_or(null.clone())?.tolerance = 0.0;
                        b.update_vertex_tol(&v, VertexCheck::new(&v).tolerance()?)?;
                        tv.vertex_data_mut().ok_or(null.clone())?.points.clear();
                    }
                    b.update_vertex_tol(&v, tol)?;
                }
            }
        }
    }
    Ok(())
}

/// `CorrectSolid`: `the_sol` keeps the outer shell and those inside it; the others become solids in `the_sol_list`.
pub fn correct_solid(the_sol: &mut Solid, the_sol_list: &mut Vec<Shape>) -> Result<()> {
    let bb = Builder;
    let mut outer_shell = Shape::default();
    let mut vols = Vec::new();
    let mut vol_max = 0.0;
    let mut outer_vol: f64 = 0.0;
    for sh in topods::Iterator::of(the_sol) {
        let mass = occt_gprop::brep_gprop::volume_properties(&sh, true, false)?.mass();
        if mass.abs() > vol_max {
            outer_vol = mass;
            vol_max = outer_vol.abs();
            outer_shell = sh;
        }
        vols.push(mass);
    }
    if outer_vol.abs() < precision::confusion() {
        return Ok(());
    }
    if outer_vol < 0.0 {
        outer_shell.reverse();
    }
    let new_sol = bb.make_solid();
    new_sol.set_closed(true);
    bb.add(&new_sol, &outer_shell)?;
    let mut sol_class = SolidClassifier::new(&new_sol)?;
    for (x, vol) in topods::Iterator::of(the_sol).zip(vols) {
        let mut sh = topods::shell(&x)?;
        if sh.is_same(&outer_shell) {
            continue;
        }
        let v = Iterator::next(&mut Explorer::find(&sh, ShapeEnum::Vertex));
        let v = topods::vertex(&v.ok_or(Error::NoSuchObject("BRepOffset_MakeOffset::CorrectSolid"))?)?;
        sol_class.perform(&bt::try_pnt(&v)?, bt::try_tolerance_vertex(&v)?)?;
        if sol_class.state() == State::In {
            if vol > 0.0 {
                sh.reverse();
            }
            bb.add(&new_sol, &sh)?;
        } else {
            if vol < 0.0 {
                sh.reverse();
            }
            let sol = bb.make_solid();
            sol.set_closed(true);
            bb.add(&sol, &sh)?;
            the_sol_list.push(sol.into_shape());
        }
    }
    *the_sol = new_sol;
    Ok(())
}

/// `checkSinglePoint`: whether the surface has a normal at the point. It may be missing at one of the points
/// `the_bad_points`.
pub fn check_single_point(
    the_u_param: f64,
    the_v_param: f64,
    the_surf: &HSurface,
    the_bad_points: &[Pnt],
) -> Result<OffsetError> {
    let d = the_surf.d1(the_u_param, the_v_param)?;
    let sq_conf = precision::square_confusion();
    if d.d1u.square_magnitude() < sq_conf || d.d1v.square_magnitude() < sq_conf {
        return Ok(if the_bad_points.iter().any(|p| d.p.square_distance(p) < sq_conf) {
            OffsetError::NoError
        } else {
            OffsetError::BadNormalsOnGeometry
        });
    }
    if d.d1u.is_parallel(&d.d1v, precision::confusion())? {
        return Ok(OffsetError::BadNormalsOnGeometry);
    }
    Ok(OffsetError::NoError)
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

/// `TrimEdges`: links the edges of the initial shape to the new edges, and shortens each new edge to its outermost
/// crossings with others. False when an edge cannot be shortened. C++ asks `if (theNewEdges.Add(NE))` before
/// `TrimEdge`; that is the index of the edge and never 0, so an edge is shortened again for each of its faces.
pub fn trim_edges(
    the_shape: &Shape,
    the_offset: f64,
    analyse: &Analyse,
    the_map_sf: &DataMapOfShapeOffset,
    the_mes: &DataMapOfShapeShape,
    the_build: &DataMapOfShapeShape,
    the_as_des: &HAsDes,
    the_as_des2d: &HAsDes,
    the_new_edges: &mut IndexedMapOfShape,
    the_e_trim_e_inf: &mut DataMapOfShapeShape,
    the_edges_origins: &mut DataMapOfShapeListOfShape,
) -> Result<bool> {
    let mut l_faces: Vec<Shape> = Explorer::find(the_shape, ShapeEnum::Face).collect();
    let mut mf_generated = MapOfShape::new();
    let mut dmef = IndexedDataMapOfShapeListOfShape::new();
    for fg in analyse.new_faces() {
        l_faces.push(fg.clone());
        mf_generated.add(fg);
        top_exp::map_shapes_and_unique_ancestors(fg, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef, false);
    }
    for fi in &l_faces {
        let nf = the_map_sf.find(fi)?.face().as_shape();
        let nf = the_mes.seek(nf).unwrap_or(nf);
        let mut ve_map = IndexedMapOfShape::new();
        let fi_forward = fi.oriented(Orientation::Forward);
        top_exp::map_shapes(&fi_forward, ShapeEnum::Edge, &mut ve_map);
        top_exp::map_shapes(&fi_forward, ShapeEnum::Vertex, &mut ve_map);
        for s in ve_map.iter() {
            if let Some(ne) = the_build.seek(s) {
                for nec in Explorer::find(ne, ShapeEnum::Edge) {
                    append_to_list(the_edges_origins.bound_or_default(&nec), s);
                }
                if ne.shape_type() == ShapeEnum::Edge {
                    the_new_edges.add(ne);
                    if !trim_edge(&topods::edge(ne)?, the_as_des2d, the_as_des, the_e_trim_e_inf)? {
                        return Ok(false);
                    }
                } else {
                    // Several edges. Those that no neighbour crosses leave the AsDes.
                    for nec in Explorer::find(ne, ShapeEnum::Edge) {
                        the_new_edges.add(&nec);
                        if !the_as_des2d.descendant(&nec).is_empty() {
                            if !trim_edge(&topods::edge(&nec)?, the_as_des2d, the_as_des, the_e_trim_e_inf)? {
                                return Ok(false);
                            }
                        } else if the_as_des.has_ascendant(&nec) {
                            the_as_des.remove(&nec)?;
                        }
                    }
                }
            } else {
                if s.shape_type() != ShapeEnum::Edge {
                    continue;
                }
                if mf_generated.contains(fi) {
                    let l = dmef.seek(s).ok_or(Error::NoSuchObject("TrimEdges"))?;
                    if l.len() == 1 {
                        continue;
                    }
                }
                let mut ne = the_map_sf.find(fi)?.generated(s)?.oriented(s.orientation());
                append_to_list(the_edges_origins.bound_or_default(&ne), s);
                if let Some(e) = the_mes.seek(&ne) {
                    ne = e.oriented(s.orientation());
                    the_new_edges.add(&ne);
                    if !trim_edge(&topods::edge(&ne)?, the_as_des2d, the_as_des, the_e_trim_e_inf)? {
                        return Ok(false);
                    }
                } else {
                    let an_edge = there(topods::edge(&ne)?, "TrimEdges")?;
                    if BRepAdaptorCurve::new(&an_edge)?.get_type() == CurveType::Line {
                        let (_, new_edge) = inter2d::extent_edge(&an_edge, the_offset)?;
                        the_e_trim_e_inf.bind(&an_edge, new_edge.into_shape());
                    }
                }
                the_as_des.add(nf, &ne);
            }
        }
    }
    Ok(true)
}

/// `TrimEdge`: shortens the edge to its first and last descendant in `as_des2d` and puts these two vertices into
/// `as_des`. False when a vertex cannot be placed on the edge. C++ takes the edge by reference, but leaves its
/// orientation as it was.
pub fn trim_edge(
    ne: &Edge,
    as_des2d: &HAsDes,
    as_des: &HAsDes,
    the_e_trim_e_inf: &mut DataMapOfShapeShape,
) -> Result<bool> {
    let some = |v: &Vertex| if v.is_null() { None } else { Some(v.clone()) };
    let (v1, v2) = top_exp::vertices(ne, false);
    let (mut v1, mut v2) = (some(&v1), some(&v2));
    let (t1, t2) = bt::range(ne);
    let source_edge = AlgoTools::make_split_edge(ne, v1.as_ref(), t1, v2.as_ref(), t2)?;

    let mut u_min = precision::infinite();
    let mut u_max = -u_min;
    let le = as_des2d.descendant(ne);
    let mut trimmed = false;
    if le.len() > 1 {
        for x in &le {
            let mut v = topods::vertex(x)?;
            if ne.orientation() == Orientation::Reversed {
                v.reverse();
            }
            let u = match bt::parameter_opt(&v, ne) {
                Some(u) => u,
                None => {
                    let c = bt::curve_transformed(ne)?.0.ok_or(Error::NullObject("TrimEdge"))?;
                    let projector = ProjectPointOnCurve::new(&bt::try_pnt(&v)?, &c)?;
                    if projector.nb_points() == 0 {
                        return Ok(false);
                    }
                    projector.lower_distance_parameter()?
                }
            };
            if u < u_min {
                u_min = u;
                v1 = Some(v.clone());
            }
            if u > u_max {
                u_max = u;
                v2 = Some(v);
            }
        }
        let (Some(v1), Some(v2)) = (v1, v2) else {
            return Ok(false);
        };
        if !v1.is_same(&v2) {
            let b = Builder;
            ne.set_free(true);
            let forward = ne.oriented(Orientation::Forward);
            let (vf, vl) = top_exp::vertices(&forward, false);
            for v in [vf, vl] {
                if !v.is_null() {
                    b.remove(&forward, &v)?;
                }
            }
            b.add(&forward, &v1.oriented(Orientation::Forward))?;
            b.add(&forward, &v2.oriented(Orientation::Reversed))?;
            b.range(&forward, u_min, u_max, false)?;
            as_des.add(ne, &v1.oriented(Orientation::Forward));
            as_des.add(ne, &v2.oriented(Orientation::Reversed));
            brep_lib::same_parameter_shape(ne, precision::confusion(), true)?;
            trimmed = true;
        }
    }
    if !trimmed {
        if BRepAdaptorCurve::new(ne)?.get_type() == CurveType::Line && as_des.has_ascendant(ne) {
            as_des.remove(ne)?;
        }
    } else if !the_e_trim_e_inf.is_bound(ne) {
        the_e_trim_e_inf.bind(ne, source_edge.into_shape());
    }
    Ok(true)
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

/// `BuildShellsCompleteInter`: the shells round the volume that the faces enclose, or nothing when there is none.
pub fn build_shells_complete_inter(the_lf: &[Shape], the_image: &mut Image) -> Result<Option<Shape>> {
    let make_volume = |lf: Vec<Shape>, intersect: bool| -> MakerVolume {
        let mut mv = MakerVolume::as_occt();
        mv.builder.set_arguments(lf);
        mv.set_intersect(intersect);
        mv.set_avoid_internal_shapes(true);
        mv.perform();
        mv
    };
    // The faces are intersected because some of them may be tangent.
    let mv1 = make_volume(the_lf.to_vec(), true);
    if mv1.builder.has_errors() {
        return Ok(None);
    }
    update_history(the_lf, &mv1.builder, the_image)?;
    let result1 = mv1.builder.shape();
    if result1.shape_type() == ShapeEnum::Solid {
        return get_sub_shapes(result1, ShapeEnum::Shell);
    }

    // An image has one origin only, so all origins of the pieces are collected here.
    let mut origins = DataMapOfShapeListOfShape::new();
    for fr in the_image.roots() {
        let mut lf_im = Vec::new();
        the_image.last_image(fr, &mut lf_im);
        for f_im in &lf_im {
            origins.bound_or_default(f_im).push(fr.clone());
        }
    }

    // Faces between two solids are left out.
    let mut dmfs = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(result1, ShapeEnum::Face, ShapeEnum::Solid, &mut dmfs);
    if dmfs.is_empty() {
        return Ok(None);
    }
    let lf: Vec<Shape> = dmfs.iter().filter(|(_, ls)| ls.len() == 1).map(|(f, _)| f.clone()).collect();
    let mv2 = make_volume(lf, false);
    if mv2.builder.has_errors() {
        return Ok(None);
    }
    let result2 = mv2.builder.shape();
    if result2.shape_type() == ShapeEnum::Solid {
        return get_sub_shapes(result2, ShapeEnum::Shell);
    }
    if !Explorer::find(result2, ShapeEnum::Face).more() {
        return Ok(None);
    }

    // Several solids: only the faces that still look where their origins look bound the result.
    let mut lf = Vec::new();
    for x in Explorer::find(result2, ShapeEnum::Face) {
        let f = topods::face(&x)?;
        for f_or in origins.seek(&f).into_iter().flatten() {
            if tool::check_planes_normals(&f, &topods::face(f_or)?, 1.0e-8)? {
                lf.push(x);
                break;
            }
        }
    }
    let mv3 = make_volume(lf, false);
    if mv3.builder.has_errors() {
        return Ok(None);
    }
    get_sub_shapes(mv3.builder.shape(), ShapeEnum::Shell)
}

/// `GetSubShapes`: a compound of the subshapes of the type, or nothing when there are none.
pub fn get_sub_shapes(the_shape: &Shape, the_ss_type: ShapeEnum) -> Result<Option<Shape>> {
    let mut ex = Explorer::find(the_shape, the_ss_type);
    if !ex.more() {
        return Ok(None);
    }
    let result = Builder.make_compound();
    while ex.more() {
        occt_parallel::tick();
        Builder.add(&result, ex.current())?;
        ex.next();
    }
    Ok(Some(result.into_shape()))
}

/// `RemoveSeamAndDegeneratedEdges`: takes out of a face that has become plane the edges a plane does not need, and builds
/// its wires anew.
pub fn remove_seam_and_degenerated_edges(the_face: &Face, the_old_face: &Face) -> Result<()> {
    let face = the_face.oriented(Orientation::Forward);
    let mut found = false;
    let mut eseq = Vec::new();
    for x in Explorer::find(&face, ShapeEnum::Edge) {
        let e = topods::edge(&x)?;
        if bt::degenerated(&e) || tools::is_really_closed(&e, the_old_face) {
            found = true;
        } else {
            eseq.push(e);
        }
    }
    if !found {
        return Ok(());
    }
    let bb = Builder;
    let wires: Vec<Shape> = topods::Iterator::of(&face).collect();
    face.set_free(true);
    for w in &wires {
        bb.remove(&face, w)?;
    }
    while !eseq.is_empty() {
        occt_parallel::tick();
        let new_wire = bb.make_wire();
        let cur_edge = eseq.remove(0);
        bb.add(&new_wire, &cur_edge)?;
        let (first_vertex, mut cur_vertex) = top_exp::vertices(&cur_edge, true);
        while !cur_vertex.is_same(&first_vertex) {
            occt_parallel::tick();
            let next = eseq.iter().position(|e| top_exp::vertices(e, true).0.is_same(&cur_vertex));
            // Without a next edge the wire stays open.
            let Some(next) = next else {
                break;
            };
            let e = eseq.remove(next);
            bb.add(&new_wire, &e)?;
            cur_vertex = top_exp::vertices(&e, true).1;
        }
        bb.add(&face, &new_wire)?;
    }
    Ok(())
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
