// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset_1.cxx`: with the join by intersection, the offset faces are made larger, cut along all their
//! intersections, and the pieces that do not belong to the result are found and rebuilt until none is left.
//!
//! The class `BRepOffset_BuildOffsetFaces` of the `.cxx` is here with the static functions round it. The two methods of
//! `BRepOffset_MakeOffset` that use it are at the end.

// The functions that are not ported do not read their arguments, and nobody calls some of them. This goes with the
// last.
#![allow(unused_variables, dead_code)]

use occt_bop::{tools as bop_tools, Builder as BopBuilder, MakerVolume, Splitter};
use occt_bopds::AlgoTools;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepalgo::{HAsDes, Image};
use occt_geom::{CurveType, GeomCurve};
use occt_gp::Vec3;
use occt_inttools::Context;
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape,
    MapOfShape, Orientation, Shape, ShapeEnum,
};

use crate::analyse::Analyse;
use crate::error::{Error, Error::NotImplemented, Result};
use crate::make_offset::{append_to_list, MakeOffset};
use crate::shape_maps::{
    DataMapOfShapeIndexedMapOfShape, DataMapOfShapeListOfShape, DataMapOfShapeMapOfShape, DataMapOfShapeShape, ImagesOf,
};

/// What `AddToContainer` can add a shape to. `add_to` is false when the shape was there already; a list and a compound
/// take every shape.
pub trait Container {
    fn add_to(&mut self, the_s: &Shape) -> Result<bool>;
}

impl Container for Vec<Shape> {
    fn add_to(&mut self, the_s: &Shape) -> Result<bool> {
        self.push(the_s.clone());
        Ok(true)
    }
}

impl Container for MapOfShape {
    fn add_to(&mut self, the_s: &Shape) -> Result<bool> {
        Ok(self.add(the_s))
    }
}

impl Container for IndexedMapOfShape {
    fn add_to(&mut self, the_s: &Shape) -> Result<bool> {
        let nb = self.extent();
        Ok(self.add(the_s) > nb)
    }
}

impl Container for Shape {
    fn add_to(&mut self, the_s: &Shape) -> Result<bool> {
        Builder.add(self, the_s)?;
        Ok(true)
    }
}

/// `AddToContainer` with a key: appends the value to the list of the key.
pub fn add_to_list_of(the_key: &Shape, the_value: &Shape, the_map: &mut DataMapOfShapeListOfShape) {
    the_map.bound_or_default(the_key).push(the_value.clone());
}

/// `TakeModified`: adds the images of the shape to the container, or the shape itself when it has none. With a fence
/// only
/// those that are new to it. True when there are images.
pub fn take_modified(
    the_s: &Shape,
    the_images: &impl ImagesOf,
    the_container: &mut impl Container,
    mut the_mfence: Option<&mut MapOfShape>,
) -> Result<bool> {
    let images = the_images.seek_images(the_s);
    for s in images.map_or(std::slice::from_ref(the_s), Vec::as_slice) {
        if the_mfence.as_mut().is_none_or(|m| m.add(s)) {
            the_container.add_to(s)?;
        }
    }
    Ok(images.is_some())
}

/// `ProcessMicroEdge`: whether the edge is too small for an intersection. The vertices of a small straight one grow to
/// cover it.
pub fn process_micro_edge(the_edge: &Edge, the_ctx: &mut Context) -> Result<bool> {
    let (v1, v2) = top_exp::vertices(the_edge, false);
    if v1.is_null() || v2.is_null() {
        return Ok(false);
    }
    let micro = AlgoTools::is_micro_edge(the_edge, true);
    if micro && BRepAdaptorCurve::new(the_edge)?.get_type() == CurveType::Line {
        let len = bt::pnt(&v1).distance(&bt::pnt(&v2));
        Builder.update_vertex_tol(&v1, len / 2.0)?;
        Builder.update_vertex_tol(&v2, len / 2.0)?;
    }
    Ok(micro)
}

/// `UpdateOrigins`: gives the origins of the arguments to what the boolean made of them.
pub fn update_origins(the_la: &[Shape], the_origins: &mut DataMapOfShapeListOfShape, the_gf: &BopBuilder) {
    for s in the_la {
        let lsim = the_gf.modified(s);
        if lsim.is_empty() {
            continue;
        }
        for sim in lsim {
            // Read again for every image: C++ holds a pointer to this list, and an image can be the argument itself.
            let ls = the_origins.seek(s).cloned().unwrap_or_else(|| vec![s.clone()]);
            match the_origins.change_seek(sim) {
                Some(ls_or) => ls.iter().for_each(|x| append_to_list(ls_or, x)),
                None => {
                    the_origins.bind(sim, ls);
                }
            }
        }
    }
}

/// `UpdateImages`: replaces the images of the arguments by what the boolean made of them. `the_modified` gets the
/// arguments that changed.
pub fn update_images(
    the_la: &[Shape],
    the_images: &mut DataMapOfShapeListOfShape,
    the_gf: &BopBuilder,
    the_modified: &mut MapOfShape,
) -> Result<()> {
    for s in the_la {
        let Some(lsim) = the_images.change_seek(s) else {
            let lsim = the_gf.modified(s);
            if !lsim.is_empty() {
                the_images.bind(s, lsim.to_vec());
                the_modified.add(s);
            }
            continue;
        };
        let mut fence = MapOfShape::new();
        let mut lsim_new: Vec<Shape> = Vec::new();
        let mut modified = false;
        for sim in lsim.iter() {
            modified |= take_modified(sim, the_gf.images(), &mut lsim_new, Some(&mut fence))?;
        }
        if modified {
            *lsim = lsim_new;
            the_modified.add(s);
        }
    }
    Ok(())
}

/// `FindCommonParts`: appends the subshapes of the type that both lists have. C++ default: edges.
pub fn find_common_parts(the_ls1: &[Shape], the_ls2: &[Shape], the_lsc: &mut Vec<Shape>, the_type: ShapeEnum) {
    let mut ms1 = IndexedMapOfShape::new();
    for s in the_ls1 {
        top_exp::map_shapes(s, the_type, &mut ms1);
    }
    if ms1.is_empty() {
        return;
    }
    let mut fence = MapOfShape::new();
    for s in the_ls2 {
        for st in Explorer::find(s, the_type) {
            if ms1.contains(&st) && fence.add(&st) {
                the_lsc.push(st);
            }
        }
    }
}

/// `NbPoints`: how many points of the edge are looked at.
pub fn nb_points(the_edge: &Edge) -> Result<i32> {
    Ok(match BRepAdaptorCurve::new(the_edge)?.get_type() {
        CurveType::Line => 1,
        _ => 11,
    })
}

/// `FindShape`: the subshape of `the_s_where` that is the same as `the_s_what`, with its orientation there. The
/// analysis
/// knows subshapes that were added to a face.
pub fn find_shape(the_s_what: &Shape, the_s_where: &Shape, the_analyse: Option<&Analyse>) -> Option<Shape> {
    Explorer::find(the_s_where, the_s_what.shape_type()).find(|s| s.is_same(the_s_what)).or_else(|| {
        the_analyse?.descendants(the_s_where, false)?.into_iter().find(|s| s.is_same(the_s_what))
    })
}

/// `BuildSplitsOfTrimmedFace`: cuts the face along the edges and appends the pieces.
pub fn build_splits_of_trimmed_face(the_face: &Face, the_edges: &Shape, the_lf_images: &mut Vec<Shape>) {
    let mut splitter = Splitter::new();
    splitter.add_argument(the_face.as_shape().clone());
    splitter.add_argument(the_edges.clone());
    splitter.set_to_fill_history(false);
    splitter.perform();
    if splitter.has_errors() {
        return;
    }
    the_lf_images.extend(Explorer::find(splitter.shape(), ShapeEnum::Face));
}

/// `BuildSplitsOfFace`: all faces that the edges bound on the plane of the face. The list is emptied first.
pub fn build_splits_of_face(
    the_face: &Face,
    the_edges: &Shape,
    the_faces_origins: &mut DataMapOfShapeShape,
    the_lf_images: &mut Vec<Shape>,
) -> Result<()> {
    // BRepLib::BuildPCurveForEdgesOnPlane is missing in occt-brepbuilder.
    Err(NotImplemented("BuildSplitsOfFace"))
}

/// `GetAverageTangent`: the sum of the tangents at `the_nb_p` steps along each edge.
pub fn get_average_tangent(the_s: &Shape, the_nb_p: i32) -> Result<Vec3> {
    let mut va = Vec3::default();
    for s in Explorer::find(the_s, ShapeEnum::Edge) {
        let e = topods::edge(&s)?;
        let (Some(c), t1, t2) = bt::curve_transformed(&e)? else {
            return Err(Error::NullObject("GetAverageTangent"));
        };
        let mut v_sum = Vec3::default();
        let mut t = t1;
        let dt = (t2 - t1) / the_nb_p as f64;
        // C++ goes on for ever on an edge without length; one point too many is enough for rounding.
        for _ in 0..=the_nb_p + 1 {
            if t > t2 {
                break;
            }
            v_sum = v_sum.added(&c.d1(t)?.d1.normalized()?);
            t += dt;
        }
        if e.orientation() == Orientation::Reversed {
            v_sum.reverse();
        }
        va = va.added(&v_sum);
    }
    Ok(va)
}

/// `BRepOffset_BuildOffsetFaces`: builds the pieces of the offset faces. It works on the maps of its caller.
pub struct BuildOffsetFaces<'a> {
    // Input data
    /// The faces to be split.
    pub faces: Option<&'a [Shape]>,
    /// Ascendants and descendants of the edges and faces.
    pub as_des: Option<HAsDes>,
    /// Analysis of the initial shape.
    pub analyzer: Option<&'a Analyse>,
    /// Offset edge: the original edges it comes from.
    pub edges_origins: Option<&'a mut DataMapOfShapeListOfShape>,
    /// Offset face: the original face.
    pub faces_origins: Option<&'a mut DataMapOfShapeShape>,
    /// Trimmed edge: the unbounded edge.
    pub e_trim_e_inf: Option<&'a mut DataMapOfShapeShape>,

    // Intermediate data
    /// Images of the offset edges.
    oe_images: DataMapOfShapeListOfShape,
    /// Origins of the pieces of offset edges.
    oe_origins: DataMapOfShapeListOfShape,
    /// Images of the offset faces.
    of_images: IndexedDataMapOfShapeListOfShape,
    /// Edges whose orientation is changed in some piece of a face.
    invalid_edges: IndexedMapOfShape,
    /// Edges whose orientation is kept in some piece of a face.
    valid_edges: IndexedMapOfShape,
    /// Edges whose vertices changed places.
    inverted_edges: IndexedMapOfShape,
    /// Pieces of edges not to be used when building pieces of faces.
    edges_to_avoid: IndexedMapOfShape,
    /// Edges found invalid in this step, not to be used in the next one.
    last_inv_edges: MapOfShape,
    /// Edges to be used for building pieces.
    modified_edges: MapOfShape,
    /// Edges fully inside the solids built from the pieces of offset faces.
    inside_edges: IndexedMapOfShape,
    /// Pieces of offset faces that consist of invalid edges.
    invalid_faces: IndexedDataMapOfShapeListOfShape,
    /// Valid faces marked as invalid on purpose, to be rebuilt when there are invalid edges but no invalid faces.
    art_invalid_faces: DataMapOfShapeIndexedMapOfShape,
    /// How often a face was found invalid. A limit on it ends the rebuilding.
    already_inv_faces: DataMapOfShape<i32>,
    /// Images of the hole faces of the original face.
    f_new_holes: DataMapOfShapeListOfShape,
    /// Pairs of shapes to be intersected while rebuilding.
    ss_interfs: DataMapOfShapeListOfShape,
    /// The same for the faces marked as invalid on purpose.
    ss_interfs_art: DataMapOfShapeListOfShape,
    /// All possible pairs. Others are not intersected.
    intersection_pairs: DataMapOfShape<DataMapOfShapeMapOfShape>,
    /// Faces to be rebuilt: the invalid ones and those close to them.
    faces_to_rebuild: IndexedDataMapOfShapeListOfShape,
    /// Faces to be left out when the pieces of the same offset face are rebuilt.
    f_self_reb_avoid: MapOfShape,
    /// Solids built from the pieces of faces.
    solids: Shape,
    context: Context,

    // Output
    /// What became of the faces and edges.
    image: &'a mut Image,
}

impl<'a> BuildOffsetFaces<'a> {
    /// The setters of C++ (`SetFaces`, `SetAsDesInfo`, `SetAnalysis`, `SetEdgesOrigins`, `SetFacesOrigins`,
    /// `SetInfEdges`) are the open fields.
    pub fn new(the_image: &'a mut Image) -> Self {
        Self {
            faces: None,
            as_des: None,
            analyzer: None,
            edges_origins: None,
            faces_origins: None,
            e_trim_e_inf: None,
            oe_images: DataMapOfShape::new(),
            oe_origins: DataMapOfShape::new(),
            of_images: IndexedDataMapOfShapeListOfShape::new(),
            invalid_edges: IndexedMapOfShape::new(),
            valid_edges: IndexedMapOfShape::new(),
            inverted_edges: IndexedMapOfShape::new(),
            edges_to_avoid: IndexedMapOfShape::new(),
            last_inv_edges: MapOfShape::new(),
            modified_edges: MapOfShape::new(),
            inside_edges: IndexedMapOfShape::new(),
            invalid_faces: IndexedDataMapOfShapeListOfShape::new(),
            art_invalid_faces: DataMapOfShape::new(),
            already_inv_faces: DataMapOfShape::new(),
            f_new_holes: DataMapOfShape::new(),
            ss_interfs: DataMapOfShape::new(),
            ss_interfs_art: DataMapOfShape::new(),
            intersection_pairs: DataMapOfShape::new(),
            faces_to_rebuild: IndexedDataMapOfShapeListOfShape::new(),
            f_self_reb_avoid: MapOfShape::new(),
            solids: Shape::default(),
            context: Context::new(),
            image: the_image,
        }
    }

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfTrimmedFaces`
    pub fn build_splits_of_trimmed_faces(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::BuildSplitsOfTrimmedFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfExtendedFaces`: builds the pieces of the enlarged faces, and rebuilds
    /// the
    /// invalid ones until none is left.
    pub fn build_splits_of_extended_faces(&mut self) -> Result<()> {
        if self.faces.is_none_or(<[Shape]>::is_empty)
            || self.edges_origins.as_ref().is_none_or(|m| m.is_empty())
            || self.faces_origins.as_ref().is_none_or(|m| m.is_empty())
            || self.e_trim_e_inf.as_ref().is_none_or(|m| m.is_empty())
        {
            return Ok(());
        }
        // All trimmed offset edges are cut at their crossings, so that no piece crosses itself.
        self.intersect_trimmed_edges()?;
        let mut verts_to_avoid = MapOfShape::new();
        // A face is rebuilt three times at most, so there are 2 to 5 rounds.
        for _ in 0..10 {
            self.invalid_faces.clear();
            self.art_invalid_faces.clear();
            self.invalid_edges.clear();
            self.inverted_edges.clear();
            self.ss_interfs.clear();
            self.ss_interfs_art.clear();
            self.intersection_pairs.clear();
            self.solids.nullify();
            self.faces_to_rebuild.clear();
            self.f_self_reb_avoid.clear();

            self.build_splits_of_faces()?;
            if self.invalid_faces.is_empty() {
                break;
            }
            self.find_faces_to_rebuild()?;
            if self.faces_to_rebuild.is_empty() {
                break;
            }
            self.modified_edges.clear();
            self.intersect_faces(&mut verts_to_avoid)?;
        }
        // Gaps between the pieces would keep them from closing a volume.
        self.fill_gaps()?;
        self.fill_history()
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateIntersectedEdges`
    pub fn update_intersected_edges(&mut self, the_la: &[Shape], the_gf: &mut BopBuilder) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::UpdateIntersectedEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectTrimmedEdges`
    pub fn intersect_trimmed_edges(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::IntersectTrimmedEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfFaces`
    pub fn build_splits_of_faces(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::BuildSplitsOfFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::GetEdges`: the edges to build the pieces of the face from, or nothing when there
    /// are no new ones.
    pub fn get_edges(
        &mut self,
        the_face: &Face,
        the_inv_map: Option<&mut IndexedMapOfShape>,
    ) -> Result<Option<Shape>> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::GetEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::CheckIfArtificial`
    pub fn check_if_artificial(
        &mut self,
        the_f: &Shape,
        the_lf_images: &[Shape],
        the_ce: &Shape,
        the_map_e_inv: &IndexedMapOfShape,
        the_men_inv: &mut MapOfShape,
    ) -> Result<bool> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::CheckIfArtificial"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidEdges`
    pub fn find_invalid_edges(
        &mut self,
        the_f: &Face,
        the_lf_images: &[Shape],
        the_dmfmve: &mut DataMapOfShapeMapOfShape,
        the_dmfmne: &mut DataMapOfShapeMapOfShape,
        the_dmfmie: &mut DataMapOfShapeIndexedMapOfShape,
        the_dmfmvie: &mut DataMapOfShapeMapOfShape,
        the_dme_or_le_im: &mut DataMapOfShapeListOfShape,
        the_edges_invalid_by_vertex: &mut MapOfShape,
        the_edges_valid_by_vertex: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindInvalidEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidEdges`: the edges that are invalid when all faces are looked at
    /// together.
    pub fn find_invalid_edges_of_faces(
        &mut self,
        the_lf_offset: &[Shape],
        the_loc_inv_edges: &mut DataMapOfShapeIndexedMapOfShape,
        the_loc_valid_edges: &mut DataMapOfShapeMapOfShape,
        the_neutral_edges: &mut DataMapOfShapeMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindInvalidEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::MakeInvertedEdgesInvalid`
    pub fn make_inverted_edges_invalid(&mut self, the_lf_offset: &[Shape]) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::MakeInvertedEdgesInvalid"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidFaces`
    pub fn find_invalid_faces(
        &mut self,
        the_lf_images: &mut Vec<Shape>,
        the_dmfmve: &DataMapOfShapeMapOfShape,
        the_dmfmie: &DataMapOfShapeIndexedMapOfShape,
        the_me_neutral: &MapOfShape,
        the_edges_invalid_by_vertex: &MapOfShape,
        the_edges_valid_by_vertex: &MapOfShape,
        the_mf_holes: &MapOfShape,
        the_mf_inv_in_hole: &mut IndexedMapOfShape,
        the_inv_faces: &mut Vec<Shape>,
        the_inverted_faces: &mut Vec<Shape>,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindInvalidFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesInsideHoleWires`
    pub fn find_faces_inside_hole_wires(
        &mut self,
        the_f_origin: &Face,
        the_f_offset: &Face,
        the_lf_images: &[Shape],
        the_dme_or_le_im: &DataMapOfShapeListOfShape,
        the_ef_map: &IndexedDataMapOfShapeListOfShape,
        the_mf_holes: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindFacesInsideHoleWires"))
    }

    /// `BRepOffset_BuildOffsetFaces::CheckInverted`
    pub fn check_inverted(
        &mut self,
        the_e_im: &Edge,
        the_f_or: &Face,
        the_dmve: &IndexedDataMapOfShapeListOfShape,
        the_m_edges: &IndexedMapOfShape,
    ) -> Result<bool> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::CheckInverted"))
    }

    /// `BRepOffset_BuildOffsetFaces::CheckInvertedBlock`
    pub fn check_inverted_block(
        &mut self,
        the_cb: &Shape,
        the_lcbf: &[Shape],
        the_dmcbv_inverted: &mut DataMapOfShapeMapOfShape,
        the_dmcbv_all: &mut DataMapOfShapeMapOfShape,
    ) -> Result<bool> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::CheckInvertedBlock"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsByInvertedEdges`
    pub fn remove_invalid_splits_by_inverted_edges(&mut self, the_me_removed: &mut IndexedMapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsByInvertedEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsFromValid`
    pub fn remove_invalid_splits_from_valid(&mut self, the_dmfmvie: &DataMapOfShapeMapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsFromValid"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInsideFaces`: C++ also gets `theMEInside`; it is always the member
    /// `inside_edges`.
    pub fn remove_inside_faces(
        &mut self,
        the_inverted_faces: &[Shape],
        the_mf_to_check_int: &IndexedMapOfShape,
        the_mf_inv_in_hole: &IndexedMapOfShape,
        the_f_holes: &Shape,
        the_me_removed: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveInsideFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::ShapesConnections`
    pub fn shapes_connections(
        &mut self,
        the_dmf_or: &DataMapOfShapeShape,
        the_builder: &mut BopBuilder,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::ShapesConnections"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveHangingParts`
    pub fn remove_hanging_parts(
        &mut self,
        the_mv: &MakerVolume,
        the_dmf_im_f: &DataMapOfShapeShape,
        the_mf_inv: &IndexedMapOfShape,
        the_mf_to_rem: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveHangingParts"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveValidSplits`
    pub fn remove_valid_splits(
        &mut self,
        the_sp_rem: &MapOfShape,
        the_gf: &mut BopBuilder,
        the_me_removed: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveValidSplits"))
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplits`
    pub fn remove_invalid_splits(
        &mut self,
        the_sp_rem: &MapOfShape,
        the_gf: &mut BopBuilder,
        the_me_removed: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::RemoveInvalidSplits"))
    }

    /// `BRepOffset_BuildOffsetFaces::FilterEdgesImages`
    pub fn filter_edges_images(&mut self, the_s: &Shape) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FilterEdgesImages"))
    }

    /// `BRepOffset_BuildOffsetFaces::FilterInvalidFaces`: C++ gets the member `inside_edges` for `the_me_removed` when
    /// edges were removed, else the empty map; `use_inside_edges` tells which.
    pub fn filter_invalid_faces(
        &mut self,
        the_dmef: &IndexedDataMapOfShapeListOfShape,
        use_inside_edges: bool,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FilterInvalidFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::CheckEdgesCreatedByVertex`
    pub fn check_edges_created_by_vertex(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::CheckEdgesCreatedByVertex"))
    }

    /// `BRepOffset_BuildOffsetFaces::FilterInvalidEdges`: C++ gets the member `inside_edges` for `the_me_inside` when
    /// edges were removed, else `the_me_removed`, which is empty then.
    pub fn filter_invalid_edges(
        &mut self,
        the_dmfmie: &DataMapOfShapeIndexedMapOfShape,
        the_me_removed: &IndexedMapOfShape,
        the_me_use_in_rebuild: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FilterInvalidEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesToRebuild`
    pub fn find_faces_to_rebuild(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindFacesToRebuild"))
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectFaces`
    pub fn intersect_faces(&mut self, the_verts_to_avoid: &mut MapOfShape) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::IntersectFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::PrepareFacesForIntersection`
    pub fn prepare_faces_for_intersection(
        &mut self,
        the_look_vert_to_avoid: bool,
        the_fle: &mut IndexedDataMapOfShapeListOfShape,
        the_m_done: &mut DataMapOfShapeListOfShape,
        the_dmsf: &mut DataMapOfShapeListOfShape,
        the_me_inf_e_trim: &mut DataMapOfShapeListOfShape,
        the_dmve_full: &mut DataMapOfShapeListOfShape,
        the_dmef_inv: &mut IndexedDataMapOfShapeListOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::PrepareFacesForIntersection"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindVerticesToAvoid`
    pub fn find_vertices_to_avoid(
        &mut self,
        the_dmef_inv: &IndexedDataMapOfShapeListOfShape,
        the_dmve_full: &DataMapOfShapeListOfShape,
        the_mvr_inv: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindVerticesToAvoid"))
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesForIntersection`
    pub fn find_faces_for_intersection(
        &mut self,
        the_f_inv: &Shape,
        the_me: &IndexedMapOfShape,
        the_dmsf: &DataMapOfShapeListOfShape,
        the_mv_inv_all: &MapOfShape,
        the_art_case: bool,
        the_mf_avoid: &mut IndexedMapOfShape,
        the_mf_int: &mut IndexedMapOfShape,
        the_mf_int_ext: &mut IndexedMapOfShape,
        the_lf_im_int: &mut Vec<Shape>,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FindFacesForIntersection"))
    }

    /// `BRepOffset_BuildOffsetFaces::ProcessCommonEdges`
    pub fn process_common_edges(
        &mut self,
        the_lec: &[Shape],
        the_me: &IndexedMapOfShape,
        the_me_inf_e_trim: &DataMapOfShapeListOfShape,
        the_all_invs: &MapOfShape,
        the_force_use: bool,
        the_mecv: &mut IndexedMapOfShape,
        the_me_check_ext: &mut MapOfShape,
        the_dmee_trim: &mut DataMapOfShapeListOfShape,
        the_lf_ei: &mut Vec<Shape>,
        the_lf_ej: &mut Vec<Shape>,
        the_me_to_int: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::ProcessCommonEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateIntersectedFaces`
    pub fn update_intersected_faces(
        &mut self,
        the_f_inv: &Shape,
        the_fi: &Shape,
        the_fj: &Shape,
        the_lf_inv: &[Shape],
        the_lf_imi: &[Shape],
        the_lf_imj: &[Shape],
        the_lf_ei: &[Shape],
        the_lf_ej: &[Shape],
        the_me_to_int: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::UpdateIntersectedFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectFaces`: one pair of faces.
    pub fn intersect_pair_of_faces(
        &mut self,
        the_f_inv: &Shape,
        the_fi: &Shape,
        the_fj: &Shape,
        the_lf_inv: &[Shape],
        the_lf_imi: &[Shape],
        the_lf_imj: &[Shape],
        the_lf_ei: &mut Vec<Shape>,
        the_lf_ej: &mut Vec<Shape>,
        the_mecv: &mut IndexedMapOfShape,
        the_me_to_int: &mut IndexedMapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::IntersectFaces"))
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectAndTrimEdges`: C++ gets a pointer to the member `ss_interfs_art`, or null when
    /// the face is not one of the valid ones marked as invalid; `use_ss_interfs_art` tells which.
    pub fn intersect_and_trim_edges(
        &mut self,
        the_mf_int: &IndexedMapOfShape,
        the_me_int: &IndexedMapOfShape,
        the_dmee_trim: &DataMapOfShapeListOfShape,
        the_ms_inv: &IndexedMapOfShape,
        the_mve: &IndexedMapOfShape,
        the_verts_to_avoid: &MapOfShape,
        the_new_verts_to_avoid: &MapOfShape,
        the_me_check_ext: &MapOfShape,
        use_ss_interfs_art: bool,
        the_mv_bounds: &mut MapOfShape,
        the_e_images: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::IntersectAndTrimEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::GetInvalidEdges`
    pub fn get_invalid_edges(
        &mut self,
        the_verts_to_avoid: &MapOfShape,
        the_mv_bounds: &MapOfShape,
        the_gf: &mut BopBuilder,
        the_me_inv: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::GetInvalidEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateValidEdges`
    pub fn update_valid_edges(
        &mut self,
        the_fle: &IndexedDataMapOfShapeListOfShape,
        the_oen_edges: &IndexedDataMapOfShapeListOfShape,
        the_mv_bounds: &MapOfShape,
        the_me_inv_on_art: &MapOfShape,
        the_me_check_ext: &mut MapOfShape,
        the_verts_to_avoid: &mut MapOfShape,
        the_e_images: &mut DataMapOfShapeListOfShape,
        the_ee_trim: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::UpdateValidEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::TrimNewIntersectionEdges`
    pub fn trim_new_intersection_edges(
        &mut self,
        the_le: &[Shape],
        the_ee_trim: &DataMapOfShapeListOfShape,
        the_mv_bounds: &MapOfShape,
        the_me_check_ext: &mut MapOfShape,
        the_e_images: &mut DataMapOfShapeListOfShape,
        the_meb: &mut MapOfShape,
        the_mv_old: &mut MapOfShape,
        the_me_new: &mut MapOfShape,
        the_dme_or: &mut DataMapOfShapeListOfShape,
        the_melf: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::TrimNewIntersectionEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectEdges`: the pieces of all edges, in a compound.
    pub fn intersect_edges(
        &mut self,
        the_la: &[Shape],
        the_le: &[Shape],
        the_mv_bounds: &MapOfShape,
        the_verts_to_avoid: &MapOfShape,
        the_me_new: &mut MapOfShape,
        the_me_check_ext: &mut MapOfShape,
        the_e_images: &mut DataMapOfShapeListOfShape,
        the_dme_or: &mut DataMapOfShapeListOfShape,
        the_melf: &mut DataMapOfShapeListOfShape,
    ) -> Result<Shape> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::IntersectEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::GetBounds`: the edges of the pieces of the faces, in a compound.
    pub fn get_bounds(&mut self, the_l_faces: &[Shape], the_meb: &MapOfShape) -> Result<Shape> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::GetBounds"))
    }

    /// `BRepOffset_BuildOffsetFaces::GetBoundsToUpdate`: the bounds, in a compound.
    pub fn get_bounds_to_update(
        &mut self,
        the_lf: &[Shape],
        the_meb: &MapOfShape,
        the_la_bounds: &mut Vec<Shape>,
        the_la_valid: &mut Vec<Shape>,
    ) -> Result<Shape> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::GetBoundsToUpdate"))
    }

    /// `BRepOffset_BuildOffsetFaces::GetInvalidEdgesByBounds`
    pub fn get_invalid_edges_by_bounds(
        &mut self,
        the_splits: &Shape,
        the_bounds: &Shape,
        the_mv_old: &MapOfShape,
        the_me_new: &MapOfShape,
        the_dme_or: &DataMapOfShapeListOfShape,
        the_melf: &DataMapOfShapeListOfShape,
        the_e_images: &DataMapOfShapeListOfShape,
        the_me_check_ext: &MapOfShape,
        the_me_inv_on_art: &MapOfShape,
        the_verts_to_avoid: &mut MapOfShape,
        the_me_inv: &mut MapOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::GetInvalidEdgesByBounds"))
    }

    /// `BRepOffset_BuildOffsetFaces::FilterSplits`: the pieces that are left, in a compound.
    pub fn filter_splits(
        &mut self,
        the_le: &[Shape],
        the_me_filter: &MapOfShape,
        the_is_inv: bool,
        the_e_images: &mut DataMapOfShapeListOfShape,
    ) -> Result<Shape> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FilterSplits"))
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateNewIntersectionEdges`
    pub fn update_new_intersection_edges(
        &mut self,
        the_le: &[Shape],
        the_melf: &DataMapOfShapeListOfShape,
        the_e_images: &DataMapOfShapeListOfShape,
        the_ee_trim: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::UpdateNewIntersectionEdges"))
    }

    /// `BRepOffset_BuildOffsetFaces::FillGaps`
    pub fn fill_gaps(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FillGaps"))
    }

    /// `BRepOffset_BuildOffsetFaces::FillHistory`
    pub fn fill_history(&mut self) -> Result<()> {
        Err(NotImplemented("BRepOffset_BuildOffsetFaces::FillHistory"))
    }
}

/// `checkConnectionsOfFace`: whether the face shares more than one vertex with the other faces.
pub fn check_connections_of_face(the_face: &Shape, the_lf: &[Shape]) -> bool {
    let mut shape_vert = IndexedMapOfShape::new();
    for f in the_lf {
        if !f.is_same(the_face) {
            top_exp::map_shapes(f, ShapeEnum::Vertex, &mut shape_vert);
        }
    }
    let mut face_vertices = IndexedMapOfShape::new();
    top_exp::map_shapes(the_face, ShapeEnum::Vertex, &mut face_vertices);
    face_vertices.iter().filter(|v| shape_vert.contains(v)).count() > 1
}

/// `addAsNeutral`: marks the edge as invalid in one face and as valid in the other.
pub fn add_as_neutral(
    the_e: &Shape,
    the_f_inv: &Shape,
    the_f_val: &Shape,
    the_loc_inv_edges: &mut DataMapOfShapeIndexedMapOfShape,
    the_loc_valid_edges: &mut DataMapOfShapeMapOfShape,
) {
    the_loc_inv_edges.bound_or_default(the_f_inv).add(the_e);
    the_loc_valid_edges.bound_or_default(the_f_val).add(the_e);
}

/// `GetVerticesOnEdges`: the vertices of the block, and those of them that lie on the given edges.
pub fn get_vertices_on_edges(
    the_cb: &Shape,
    the_edges: &IndexedMapOfShape,
    the_vertices_on_edges: &mut MapOfShape,
    the_all_vertices: &mut MapOfShape,
) {
    for e in Explorer::find(the_cb, ShapeEnum::Edge) {
        let is_on_given_edges = the_edges.contains(&e);
        for v in topods::Iterator::of(&e) {
            the_all_vertices.add(&v);
            if is_on_given_edges {
                the_vertices_on_edges.add(&v);
            }
        }
    }
}

/// `buildPairs`: makes a pair of each two shapes of the map.
pub fn build_pairs(the_s_map: &IndexedMapOfShape, the_int_pairs: &mut DataMapOfShapeMapOfShape) {
    let nb = the_s_map.extent();
    if nb < 2 {
        return;
    }
    for i1 in 1..=nb {
        the_int_pairs.bound_or_default(the_s_map.find_key(i1));
    }
    for i1 in 1..=nb {
        let s1 = the_s_map.find_key(i1);
        for i2 in i1 + 1..=nb {
            let s2 = the_s_map.find_key(i2);
            the_int_pairs.bound_or_default(s1).add(s2);
            the_int_pairs.bound_or_default(s2).add(s1);
        }
    }
}

/// `buildIntersectionPairs`: for each invalid face, the pairs of faces that touch its pieces. Faces that touch only
/// removed
/// pieces make a pair when they touch each other.
pub fn build_intersection_pairs(
    of_images: &IndexedDataMapOfShapeListOfShape,
    invalid_faces: &IndexedDataMapOfShapeListOfShape,
    the_builder: &BopBuilder,
    the_mf_removed: &MapOfShape,
    the_f_origins: &DataMapOfShapeShape,
    the_int_pairs: &mut DataMapOfShape<DataMapOfShapeMapOfShape>,
) -> Result<()> {
    let c_type = ShapeEnum::Vertex;
    let mut dmvf = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(the_builder.shape(), c_type, ShapeEnum::Face, &mut dmvf);
    // The original faces of a piece.
    let add_origins = |f: &Shape, to: &mut IndexedMapOfShape| -> Result<()> {
        let mut lf_or: Vec<Shape> = Vec::new();
        take_modified(f, the_builder.origins(), &mut lf_or, None)?;
        for f_or in lf_or.iter().filter_map(|f| the_f_origins.seek(f)) {
            to.add(f_or);
        }
        Ok(())
    };
    for (f_inv, lf_inv) in invalid_faces.iter() {
        let cf = Builder.make_compound();
        let cf_rem = Builder.make_compound();
        let lf_im = of_images.seek(f_inv).ok_or(Error::NoSuchObject("buildIntersectionPairs"))?;
        for lf in [lf_inv, lf_im] {
            for f in lf {
                let mut ims: Vec<Shape> = Vec::new();
                take_modified(f, the_builder.images(), &mut ims, None)?;
                for im in &ims {
                    let to = if the_mf_removed.contains(im) { &cf_rem } else { &cf };
                    Builder.add(to, im)?;
                }
            }
        }
        let lcb = bop_tools::make_connexity_blocks_compounds(&cf, ShapeEnum::Edge, ShapeEnum::Face);
        if lcb.is_empty() {
            continue;
        }
        let f_inter_map = the_int_pairs.bound(f_inv, DataMapOfShapeMapOfShape::new());
        // The faces round the pieces that are left.
        for cb in &lcb {
            let mut mf_inter = IndexedMapOfShape::new();
            for cs in Explorer::find(cb, c_type) {
                for f_connected in dmvf.seek(&cs).into_iter().flatten() {
                    add_origins(f_connected, &mut mf_inter)?;
                }
            }
            build_pairs(&mf_inter, f_inter_map);
        }
        // The faces round the removed pieces that share an edge.
        for cb in &bop_tools::make_connexity_blocks_compounds(&cf_rem, ShapeEnum::Edge, ShapeEnum::Face) {
            let mut dmef = IndexedDataMapOfShapeListOfShape::new();
            for cs in Explorer::find(cb, c_type) {
                for f_connected in dmvf.seek(&cs).into_iter().flatten() {
                    top_exp::map_shapes_and_ancestors(f_connected, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef);
                }
            }
            for lf_connected in dmef.values() {
                if lf_connected.len() < 2 {
                    continue;
                }
                let mut mf_inter = IndexedMapOfShape::new();
                for f_connected in lf_connected {
                    add_origins(f_connected, &mut mf_inter)?;
                }
                build_pairs(&mf_inter, f_inter_map);
            }
        }
    }
    Ok(())
}

/// `mapShapes`: puts the subshapes of the type into the map.
pub fn map_shapes<'a>(
    the_vec_shapes: impl IntoIterator<Item = &'a Shape>,
    the_type: ShapeEnum,
    the_map: &mut MapOfShape,
) {
    for s in the_vec_shapes {
        for x in Explorer::find(s, the_type) {
            the_map.add(&x);
        }
    }
}

/// `FindOrigins`: appends the original edges of those edges of the two lists of faces that are in the map.
pub fn find_origins(
    the_lf_im1: &[Shape],
    the_lf_im2: &[Shape],
    the_me: &IndexedMapOfShape,
    the_origins: &DataMapOfShapeListOfShape,
    the_le_or: &mut Vec<Shape>,
) {
    let mut fence = MapOfShape::new();
    for f in the_lf_im1.iter().chain(the_lf_im2) {
        for e in Explorer::find(f, ShapeEnum::Edge) {
            if !the_me.contains(&e) {
                continue;
            }
            for e_or in the_origins.seek(&e).into_iter().flatten() {
                if fence.add(e_or) && e_or.shape_type() == ShapeEnum::Edge {
                    the_le_or.push(e_or.clone());
                }
            }
        }
    }
}

impl MakeOffset {
    /// `BRepOffset_MakeOffset::BuildSplitsOfTrimmedFaces`: cuts trimmed offset faces with the edges in the AsDes.
    pub fn build_splits_of_trimmed_faces(the_lf: &[Shape], the_as_des: &HAsDes, the_image: &mut Image) -> Result<()> {
        let mut bfaces = BuildOffsetFaces::new(the_image);
        bfaces.faces = Some(the_lf);
        bfaces.as_des = Some(the_as_des.clone());
        bfaces.build_splits_of_trimmed_faces()
    }

    /// `BRepOffset_MakeOffset::BuildSplitsOfExtendedFaces`: cuts enlarged offset faces with the edges in the AsDes and
    /// leaves out the pieces that do not belong to the result.
    pub fn build_splits_of_extended_faces(
        the_lf: &[Shape],
        the_analyse: &Analyse,
        the_as_des: &HAsDes,
        the_edges_origins: &mut DataMapOfShapeListOfShape,
        the_faces_origins: &mut DataMapOfShapeShape,
        the_e_trim_e_inf: &mut DataMapOfShapeShape,
        the_image: &mut Image,
    ) -> Result<()> {
        let mut bfaces = BuildOffsetFaces::new(the_image);
        bfaces.faces = Some(the_lf);
        bfaces.as_des = Some(the_as_des.clone());
        bfaces.analyzer = Some(the_analyse);
        bfaces.edges_origins = Some(the_edges_origins);
        bfaces.faces_origins = Some(the_faces_origins);
        bfaces.e_trim_e_inf = Some(the_e_trim_e_inf);
        bfaces.build_splits_of_extended_faces()
    }
}
