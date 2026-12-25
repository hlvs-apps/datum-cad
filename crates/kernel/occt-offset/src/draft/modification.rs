// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_Modification.{hxx,cxx}`: the new surfaces, curves and points of a shape whose faces are tilted. The
//! computation
//! is in `modification_1` (`Draft_Modification_1.cxx`).

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_brepbuilder2::Error as ModError;
use occt_geom::geom2d::HCurve2d;
use occt_geom::HCurve;
use occt_gp::{Dir, Pln, Pnt};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, Edge, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, Location, Shape, ShapeEnum,
    Vertex,
};

use super::{DraftErrorStatus, EdgeInfo, FaceInfo, VertexInfo};
use crate::error::{Error, Result};

/// `Draft_Modification`
#[derive(Clone, Default)]
pub struct DraftModification {
    pub(super) f_map: IndexedDataMapOfShape<FaceInfo>,
    pub(super) e_map: IndexedDataMapOfShape<EdgeInfo>,
    pub(super) v_map: IndexedDataMapOfShape<VertexInfo>,
    pub(super) comp: bool,
    pub(super) shape: Shape,
    pub(super) bad_shape: Shape,
    pub(super) err_stat: DraftErrorStatus,
    pub(super) cur_face: Face,
    pub(super) conne_f: Vec<Shape>,
    pub(super) ef_map: IndexedDataMapOfShapeListOfShape,
}

impl DraftModification {
    pub fn new(s: &Shape) -> Self {
        let mut m = Self::default();
        m.init(s);
        m
    }

    /// Removes all faces, and the shape's faces round each edge.
    pub fn clear(&mut self) {
        self.comp = false;
        self.f_map.clear();
        self.e_map.clear();
        self.v_map.clear();
        self.ef_map.clear();
        self.bad_shape = Shape::default();
        self.err_stat = DraftErrorStatus::NoError;
    }

    /// Changes the shape and removes all faces.
    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
        self.clear();
        top_exp::map_shapes_and_ancestors(&self.shape, ShapeEnum::Edge, ShapeEnum::Face, &mut self.ef_map);
    }

    /// Adds the face `f` and the faces tangent to it. `angle`: the draft angle; `direction`: that of pulling;
    /// `neutral_plane`: where the faces keep their place; `flag`: which side of it grows (C++ default: true). False
    /// when
    /// the face cannot be drafted; `problematic_shape` says where.
    pub fn add(&mut self, f: &Face, direction: &Dir, angle: f64, neutral_plane: &Pln, flag: bool) -> Result<bool> {
        if !self.bad_shape.is_null() {
            return Err(Error::Construction("Draft_Modification::Add"));
        }
        if self.comp {
            self.clear();
        }
        self.cur_face = f.clone();
        self.internal_add(f, direction, angle, neutral_plane, flag)
    }

    /// Removes the face `f` and those that were added with it.
    pub fn remove(&mut self, f: &Face) -> Result<()> {
        let Some(info) = self.f_map.seek(f).filter(|_| !self.comp) else {
            return Err(Error::NoSuchObject("Draft_Modification::Remove"));
        };
        self.cur_face = info.root_face().clone();
        self.conne_f = self.faces_of_root();
        if self.conne_f.iter().any(|f| f.is_same(&self.bad_shape)) {
            self.bad_shape = Shape::default();
        }
        for f in &self.conne_f {
            self.f_map.remove_from_index(self.f_map.find_index(f));
        }
        let of_root = |(e, i): (&Shape, &EdgeInfo)| i.root_face().is_same(&self.cur_face).then(|| e.clone());
        self.conne_f = self.e_map.iter().filter_map(of_root).collect();
        for e in &self.conne_f {
            self.e_map.remove_from_index(self.e_map.find_index(e));
        }
        Ok(())
    }

    /// The faces that were added with `cur_face`.
    fn faces_of_root(&self) -> Vec<Shape> {
        let of_root = |(f, i): (&Shape, &FaceInfo)| i.root_face().is_same(&self.cur_face).then(|| f.clone());
        self.f_map.iter().filter_map(of_root).collect()
    }

    /// Whether `perform` has computed all new surfaces, curves and points.
    pub fn is_done(&self) -> bool {
        self.comp && self.bad_shape.is_null()
    }

    pub fn error(&self) -> DraftErrorStatus {
        self.err_stat
    }

    /// The face, edge or vertex that could not be computed. Null when there is none.
    pub fn problematic_shape(&self) -> &Shape {
        &self.bad_shape
    }

    /// All faces that were added with `f`, `f` among them.
    pub fn connected_faces(&mut self, f: &Face) -> Result<&[Shape]> {
        let info = self.f_map.seek(f).ok_or(Error::NoSuchObject("Draft_Modification::ConnectedFaces"))?;
        if !self.is_done() {
            return Err(Error::NotDone("Draft_Modification::ConnectedFaces"));
        }
        self.cur_face = info.root_face().clone();
        self.conne_f = self.faces_of_root();
        Ok(&self.conne_f)
    }

    /// All faces that were added.
    pub fn modified_faces(&mut self) -> Result<&[Shape]> {
        if !self.bad_shape.is_null() {
            return Err(Error::NotDone("Draft_Modification::ModifiedFaces"));
        }
        let of_draft = |(f, i): (&Shape, &FaceInfo)| (!i.root_face().is_null()).then(|| f.clone());
        self.conne_f = self.f_map.iter().filter_map(of_draft).collect();
        Ok(&self.conne_f)
    }

    fn check_done(&self) -> occt_brepbuilder2::Result<()> {
        if self.is_done() {
            Ok(())
        } else {
            Err(ModError::Domain("Draft_Modification"))
        }
    }
}

impl Modification for DraftModification {
    fn new_surface(&self, f: &Face) -> occt_brepbuilder2::Result<Option<NewSurface>> {
        self.check_done()?;
        Ok(self.f_map.seek(f).filter(|i| i.new_geometry()).map(|i| NewSurface {
            surface: i.geometry.clone(),
            loc: Location::default(),
            tol: bt::tolerance_face(f),
            rev_wires: false,
            rev_face: false,
        }))
    }

    fn new_curve(&self, e: &Edge) -> occt_brepbuilder2::Result<Option<(Option<HCurve>, Location, f64)>> {
        self.check_done()?;
        Ok(self.e_map.seek(e).filter(|i| i.new_geometry()).map(|i| {
            let (tol, tol_e) = (i.tolerance(), bt::tolerance_edge(e));
            (i.geometry.clone(), Location::default(), if tol < tol_e { tol_e } else { tol })
        }))
    }

    fn new_point(&self, v: &Vertex) -> occt_brepbuilder2::Result<Option<(Pnt, f64)>> {
        self.check_done()?;
        Ok(self.v_map.seek(v).map(|i| (i.geometry, bt::tolerance_vertex(v))))
    }

    fn new_curve2d(
        &self,
        e: &Edge,
        f: &Face,
        new_e: &Edge,
        new_f: Option<&Face>,
    ) -> occt_brepbuilder2::Result<Option<(Option<HCurve2d>, f64)>> {
        self.check_done()?;
        if self.e_map.seek(e).is_none() {
            return Ok(None);
        }
        Err(ModError::NotImplemented("Draft_Modification::NewCurve2d"))
    }

    fn new_parameter(&self, v: &Vertex, e: &Edge) -> occt_brepbuilder2::Result<Option<(f64, f64)>> {
        self.check_done()?;
        if self.v_map.seek(v).is_none() {
            return Ok(None);
        }
        Err(ModError::NotImplemented("Draft_Modification::NewParameter"))
    }

    fn continuity(
        &self,
        e: &Edge,
        f1: &Face,
        f2: &Face,
        _new_e: &Edge,
        _new_f1: &Face,
        _new_f2: &Face,
    ) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
