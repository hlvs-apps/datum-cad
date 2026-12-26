// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_MakeOffset_1.cxx`: with the join by intersection, the offset faces are made larger, cut along all their
//! intersections, and the pieces that do not belong to the result are found and rebuilt until none is left.
//!
//! The class `BRepOffset_BuildOffsetFaces` of the `.cxx` is here with the static functions round it. The two methods of
//! `BRepOffset_MakeOffset` that use it are at the end.

use std::collections::HashSet;

use occt_bop::tools::make_connexity_blocks_compounds as make_connexity_blocks;
use occt_bop::{Bop, Builder as BopBuilder, BuilderFace, MakerVolume, Operation, OrientedShapeKey, Section, Splitter};
use occt_bopds::boptools::{AlgoTools3D, ShapeSet};
use occt_bopds::AlgoTools;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepalgo::{HAsDes, Image};
use occt_brepbuilder::tools::outer_wire;
use occt_brepbuilder2::brep_lib::build_pcurve_for_edge_on_plane;
use occt_geom::{CurveType, GeomCurve};
use occt_gp::{precision, Pnt2d, Vec3};
use occt_inttools::Context;
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Builder, DataMapOfShape, Edge, Explorer, Face, IndexedDataMapOfShape,
    IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum, State, Vertex,
};

use crate::analyse::Analyse;
use crate::error::{Error, Result};
use crate::make_offset::{append_to_list, MakeOffset};
use crate::shape_maps::{
    DataMapOfShapeIndexedMapOfShape, DataMapOfShapeListOfShape, DataMapOfShapeMapOfShape, DataMapOfShapeShape, ImagesOf,
};
use crate::tool::{check_planes_normals, inter_3d};

/// `FindFromKey` of a map of lists.
fn find_list<'m>(m: &'m IndexedDataMapOfShapeListOfShape, k: &Shape) -> Result<&'m Vec<Shape>> {
    m.seek(k).ok_or(Error::NoSuchObject("BRepOffset_BuildOffsetFaces: FindFromKey"))
}

/// The list of the key, a new one when there is none.
fn list_of<'m>(m: &'m mut IndexedDataMapOfShapeListOfShape, k: &Shape) -> &'m mut Vec<Shape> {
    let i = m.add(k, Vec::new());
    m.change_from_index(i)
}

/// Calls the function with the lists of two different keys.
fn with_two_lists(
    m: &mut IndexedDataMapOfShapeListOfShape,
    k1: &Shape,
    k2: &Shape,
    f: impl FnOnce(&mut Vec<Shape>, &mut Vec<Shape>) -> Result<()>,
) -> Result<()> {
    let mut l1 = std::mem::take(list_of(m, k1));
    let mut l2 = std::mem::take(list_of(m, k2));
    let r = f(&mut l1, &mut l2);
    *list_of(m, k1) = l1;
    *list_of(m, k2) = l2;
    r
}

/// `NCollection_MapAlgo::HasIntersection`
fn has_intersection(m1: &MapOfShape, m2: &MapOfShape) -> bool {
    m1.iter().any(|s| m2.contains(s))
}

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

/// `TakeModified`: adds the images of the shape to the container, or the shape itself when it has none. True when there
/// are images.
pub fn take_modified(the_s: &Shape, the_images: &impl ImagesOf, the_container: &mut impl Container) -> Result<bool> {
    let images = the_images.seek_images(the_s);
    for s in images.map_or(std::slice::from_ref(the_s), Vec::as_slice) {
        the_container.add_to(s)?;
    }
    Ok(images.is_some())
}

/// `TakeModified` with a fence: adds only what is new to it.
pub fn take_modified_once(
    the_s: &Shape,
    the_images: &impl ImagesOf,
    the_container: &mut impl Container,
    the_mfence: &mut impl Container,
) -> Result<bool> {
    let images = the_images.seek_images(the_s);
    for s in images.map_or(std::slice::from_ref(the_s), Vec::as_slice) {
        if the_mfence.add_to(s)? {
            the_container.add_to(s)?;
        }
    }
    Ok(images.is_some())
}

/// `ProcessMicroEdge`: whether the edge is too small for an intersection. The vertices of a small straight one grow to
/// cover it.
pub fn process_micro_edge(the_edge: &Edge) -> Result<bool> {
    let (v1, v2) = top_exp::vertices(the_edge, false);
    if v1.is_null() || v2.is_null() {
        return Ok(false);
    }
    let micro = AlgoTools::is_micro_edge(the_edge, true)?;
    if micro && BRepAdaptorCurve::new(the_edge)?.get_type() == CurveType::Line {
        let len = bt::try_pnt(&v1)?.distance(&bt::try_pnt(&v2)?);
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
            modified |= take_modified_once(sim, the_gf.images(), &mut lsim_new, &mut fence)?;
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
/// analysis knows subshapes that were added to a face.
pub fn find_shape(the_s_what: &Shape, the_s_where: &Shape, the_analyse: Option<&Analyse>) -> Option<Shape> {
    Explorer::find(the_s_where, the_s_what.shape_type()).find(|s| s.is_same(the_s_what)).or_else(|| {
        the_analyse?.descendants(the_s_where, false)?.into_iter().find(|s| s.is_same(the_s_what))
    })
}

/// `BuildSplitsOfTrimmedFace`: cuts the face along the edges and appends the pieces.
pub fn build_splits_of_trimmed_face(the_face: &Face, the_edges: &Shape, the_lf_images: &mut Vec<Shape>) {
    let mut splitter = Splitter::as_occt();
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
    the_lf_images.clear();
    let mut le: Vec<Shape> = Vec::new();
    for e in Explorer::find(the_edges, ShapeEnum::Edge) {
        le.push(e.oriented(Orientation::Forward));
        le.push(e.oriented(Orientation::Reversed));
    }
    let or = the_face.orientation();
    let ff = the_face.oriented(Orientation::Forward);
    for e in &le {
        build_pcurve_for_edge_on_plane(&topods::edge(e)?, &ff)?;
    }
    let mut bf = BuilderFace::new();
    bf.set_face(&ff);
    bf.set_shapes(le);
    bf.perform()?;
    if bf.has_errors() {
        return Ok(());
    }
    for f in bf.areas() {
        let f_sp = f.oriented(or);
        the_faces_origins.bind(&f_sp, the_face.as_shape().clone());
        the_lf_images.push(f_sp);
    }
    Ok(())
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

    // Intermediate data; a test looks at it after each step.
    /// Images of the offset edges.
    pub oe_images: DataMapOfShapeListOfShape,
    /// Origins of the pieces of offset edges.
    pub oe_origins: DataMapOfShapeListOfShape,
    /// Images of the offset faces.
    pub of_images: IndexedDataMapOfShapeListOfShape,
    /// Edges whose orientation is changed in some piece of a face.
    pub invalid_edges: IndexedMapOfShape,
    /// Edges whose orientation is kept in some piece of a face.
    pub valid_edges: IndexedMapOfShape,
    /// Edges whose vertices changed places.
    pub inverted_edges: IndexedMapOfShape,
    /// Pieces of edges not to be used when building pieces of faces.
    pub edges_to_avoid: IndexedMapOfShape,
    /// Edges found invalid in this step, not to be used in the next one.
    pub last_inv_edges: MapOfShape,
    /// Edges to be used for building pieces.
    pub modified_edges: MapOfShape,
    /// Edges fully inside the solids built from the pieces of offset faces.
    pub inside_edges: IndexedMapOfShape,
    /// Pieces of offset faces that consist of invalid edges.
    pub invalid_faces: IndexedDataMapOfShapeListOfShape,
    /// Valid faces marked as invalid on purpose, to be rebuilt when there are invalid edges but no invalid faces.
    pub art_invalid_faces: DataMapOfShapeIndexedMapOfShape,
    /// How often a face was found invalid. A limit on it ends the rebuilding.
    pub already_inv_faces: DataMapOfShape<i32>,
    /// Images of the hole faces of the original face.
    pub f_new_holes: DataMapOfShapeListOfShape,
    /// Pairs of shapes to be intersected while rebuilding.
    pub ss_interfs: DataMapOfShapeListOfShape,
    /// The same for the faces marked as invalid on purpose.
    pub ss_interfs_art: DataMapOfShapeListOfShape,
    /// All possible pairs. Others are not intersected.
    pub intersection_pairs: DataMapOfShape<DataMapOfShapeMapOfShape>,
    /// Faces to be rebuilt: the invalid ones and those close to them.
    pub faces_to_rebuild: IndexedDataMapOfShapeListOfShape,
    /// Faces to be left out when the pieces of the same offset face are rebuilt.
    pub f_self_reb_avoid: MapOfShape,
    /// Solids built from the pieces of faces.
    pub solids: Shape,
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

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfTrimmedFaces`: cuts the faces, whose bounds are known already, along
    /// their edges in the AsDes.
    pub fn build_splits_of_trimmed_faces(&mut self) -> Result<()> {
        let Some(faces) = self.faces.filter(|l| !l.is_empty()) else {
            return Ok(());
        };
        // All edges are cut at their crossings.
        self.intersect_trimmed_edges()?;
        for s in faces {
            let f = topods::face(s)?;
            let Some(ce) = self.get_edges(&f, None)? else {
                if !self.image.has_image(&f) {
                    let i = self.of_images.add(&f, Vec::new());
                    self.of_images.change_from_index(i).push(s.clone());
                }
                continue;
            };
            let mut lf_images: Vec<Shape> = Vec::new();
            build_splits_of_trimmed_face(&f, &ce, &mut lf_images);
            self.of_images.add(&f, lf_images);
        }
        self.fill_history()
    }

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfExtendedFaces`: builds the pieces of the enlarged faces, and rebuilds
    /// the invalid ones until none is left.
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
            self.clear_step();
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

    /// Empties what belongs to one round of `build_splits_of_extended_faces`.
    pub fn clear_step(&mut self) {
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
    }

    /// `myEdgesOrigins->Seek`: null when the caller gave no origins.
    fn edge_origins(&self, e: &Shape) -> Option<&Vec<Shape>> {
        self.edges_origins.as_ref()?.seek(e)
    }

    /// `myFacesOrigins->Find`
    fn face_origin(&self, f: &Shape) -> Result<Shape> {
        let m = self.faces_origins.as_ref().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces: faces origins"))?;
        Ok(m.find(f)?.clone())
    }

    /// `myAsDes->Descendant`
    fn descendant(&self, f: &Shape) -> Result<Vec<Shape>> {
        let as_des = self.as_des.as_ref().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces: AsDes"))?;
        Ok(as_des.descendant(f))
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateIntersectedEdges`: the pieces of trimmed edges come from the same unbounded
    /// edges.
    pub fn update_intersected_edges(&mut self, the_la: &[Shape], the_gf: &BopBuilder) {
        // C++ reads the map also when nobody has set it; here there is nothing to copy then.
        let Some(e_trim_e_inf) = self.e_trim_e_inf.as_mut() else {
            return;
        };
        for s in the_la {
            let Some(e_inf) = e_trim_e_inf.seek(s).cloned() else {
                continue;
            };
            for e_im in the_gf.modified(s) {
                if !e_trim_e_inf.is_bound(e_im) {
                    e_trim_e_inf.bind(e_im, e_inf.clone());
                }
            }
        }
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectTrimmedEdges`: cuts the edges of all faces at their crossings.
    pub fn intersect_trimmed_edges(&mut self) -> Result<()> {
        let mut ls: Vec<Shape> = Vec::new();
        for f in self.faces.unwrap_or_default() {
            for e in self.descendant(f)? {
                if process_micro_edge(&topods::edge(&e)?)? {
                    continue;
                }
                if self.modified_edges.add(&e) {
                    ls.push(e);
                }
            }
        }
        if ls.len() < 2 {
            return Ok(());
        }
        let mut gfe = BopBuilder::as_occt();
        gfe.set_arguments(ls.clone());
        gfe.perform();
        if gfe.has_errors() {
            return Ok(());
        }
        let mut la: Vec<Shape> = Vec::new();
        for e in &ls {
            let le_im = gfe.modified(e);
            if le_im.is_empty() {
                continue;
            }
            la.push(e.clone());
            self.oe_images.bind(e, le_im.to_vec());
            for e_im in le_im {
                append_to_list(self.oe_origins.bound_or_default(e_im), e);
            }
        }
        if let Some(origins) = self.edges_origins.as_mut() {
            update_origins(&la, origins, &gfe);
        }
        self.update_intersected_edges(&la, &gfe);
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::BuildSplitsOfFaces`: builds the pieces of the faces and looks for the invalid ones.
    pub fn build_splits_of_faces(&mut self) -> Result<()> {
        let mut lf_done: Vec<Shape> = Vec::new();
        // Neutral edges of each enlarged face: valid in one piece, invalid in another.
        let mut dmfmne = DataMapOfShapeMapOfShape::new();
        // Valid, invalid and valid inverted edges of each face.
        let mut dmfmve = DataMapOfShapeMapOfShape::new();
        let mut dmfmie = DataMapOfShapeIndexedMapOfShape::new();
        let mut dmfmvie = DataMapOfShapeMapOfShape::new();
        // Pieces that may lie inside.
        let mut mf_to_check_int = IndexedMapOfShape::new();
        // Edges that come from a vertex.
        let mut me_invalid_by_vertex = MapOfShape::new();
        let mut me_valid_by_vertex = MapOfShape::new();
        // Old edges and their new ones.
        let mut dme_or_le_im = DataMapOfShapeListOfShape::new();

        for s in self.faces.unwrap_or_default() {
            let f = topods::face(s)?;
            if self.of_images.seek(&f).is_some_and(Vec::is_empty) {
                continue;
            }
            let mut map_e_inv = IndexedMapOfShape::new();
            let Some(ce) = self.get_edges(&f, Some(&mut map_e_inv))? else {
                continue;
            };
            let mut lf_images: Vec<Shape> = Vec::new();
            self.splits_of_face(&f, &ce, &mut lf_images)?;
            if !map_e_inv.is_empty() {
                // Are all possible faces built?
                let mut men_inv = MapOfShape::new();
                let mut artificial_case = lf_images.is_empty()
                    || self.check_if_artificial(&f, &lf_images, &ce, &map_e_inv, &mut men_inv)?;
                // The same with the invalid edges.
                let ce1 = Builder.make_compound();
                Builder.add(&ce1, &ce)?;
                for e in map_e_inv.iter() {
                    Builder.add(&ce1, e)?;
                }
                let mut lf_images1: Vec<Shape> = Vec::new();
                self.splits_of_face(&f, &ce1, &mut lf_images1)?;
                // Which faces are new?
                let mut i = 0;
                while i < lf_images1.len() {
                    occt_parallel::tick();
                    let f_im = &lf_images1[i];
                    let mut all_inv = true;
                    // In the artificial case a face of invalid edges and their neighbours is looked at once more.
                    let mut to_recheck = artificial_case;
                    let mut all_known = true;
                    for e in Explorer::find(f_im, ShapeEnum::Edge) {
                        if !map_e_inv.contains(&e) {
                            all_inv = false;
                            if !men_inv.contains(&e) {
                                to_recheck = false;
                                all_known = false;
                                break;
                            }
                        }
                    }
                    if all_known && to_recheck {
                        to_recheck = check_connections_of_face(f_im, &lf_images1);
                    }
                    if all_known && !to_recheck {
                        if all_inv {
                            mf_to_check_int.add(f_im);
                        }
                        lf_images1.remove(i);
                    } else {
                        i += 1;
                    }
                }
                if artificial_case {
                    if lf_images.len() == lf_images1.len() {
                        artificial_case = false;
                    } else {
                        lf_images = lf_images1;
                    }
                }
                if artificial_case {
                    // The face is made invalid.
                    let mut me_inv = IndexedMapOfShape::new();
                    for f_im in &lf_images {
                        for e in Explorer::find(f_im, ShapeEnum::Edge) {
                            if map_e_inv.contains(&e) {
                                self.invalid_edges.add(&e);
                                me_inv.add(&e);
                            } else {
                                self.valid_edges.add(&e);
                            }
                        }
                    }
                    let i = self.of_images.add(&f, Vec::new());
                    *self.of_images.change_from_index(i) = lf_images;
                    self.art_invalid_faces.bind(&f, me_inv.clone());
                    dmfmie.bind(&f, me_inv);
                    lf_done.push(s.clone());
                    continue;
                }
            }
            self.find_invalid_edges(
                &f,
                &lf_images,
                &mut dmfmve,
                &mut dmfmne,
                &mut dmfmie,
                &mut dmfmvie,
                &mut dme_or_le_im,
                &mut me_invalid_by_vertex,
                &mut me_valid_by_vertex,
            )?;
            let i = self.of_images.add(&f, Vec::new());
            *self.of_images.change_from_index(i) = lf_images;
            lf_done.push(s.clone());
        }
        if self.invalid_edges.is_empty() && self.art_invalid_faces.is_empty() && dmfmie.is_empty() {
            return Ok(());
        }
        // Edges that are not judged in one piece, but in another on the same place.
        self.find_invalid_edges_of_faces(&lf_done, &mut dmfmie, &mut dmfmve, &mut dmfmne)?;
        // Inverted edges inside loops of invalid edges are invalid too.
        self.make_inverted_edges_invalid(&lf_done)?;

        // The faces round each edge: without some of them there would be holes.
        let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
        for lf_im in self.of_images.values() {
            for f_im in lf_im {
                top_exp::map_shapes_and_ancestors(f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
            }
        }
        let empty_map = MapOfShape::new();
        let mut mf_inv_in_hole = IndexedMapOfShape::new();
        let f_holes = Builder.make_compound();
        // Faces with nothing but inverted and invalid edges.
        let mut inverted_faces: Vec<Shape> = Vec::new();
        for s in &lf_done {
            let f = topods::face(s)?;
            let mut lf_images = self.take_images(&f)?;
            let mut lf_inv: Vec<Shape> = Vec::new();
            let artificial_case = self.art_invalid_faces.is_bound(&f);
            if artificial_case {
                lf_inv.clone_from(&lf_images);
            } else {
                let mne = dmfmne.seek(&f).unwrap_or(&empty_map);
                let mut mf_holes = MapOfShape::new();
                let f_or = topods::face(&self.face_origin(&f)?)?;
                self.find_faces_inside_hole_wires(&f_or, &f, &lf_images, &dme_or_le_im, &ef_map, &mut mf_holes)?;
                for h in mf_holes.iter() {
                    Builder.add(&f_holes, h)?;
                }
                self.find_invalid_faces(
                    &mut lf_images,
                    &dmfmve,
                    &dmfmie,
                    mne,
                    &me_invalid_by_vertex,
                    &me_valid_by_vertex,
                    &mf_holes,
                    &mut mf_inv_in_hole,
                    &mut lf_inv,
                    &mut inverted_faces,
                )?;
            }
            if !lf_inv.is_empty() {
                if self.already_inv_faces.seek(&f).is_some_and(|n| *n > 2) {
                    if lf_inv.len() == lf_images.len() && !artificial_case {
                        lf_images.clear();
                    }
                    lf_inv.clear();
                }
                self.invalid_faces.add(&f, lf_inv);
            }
            *self.change_images(&f)? = lf_images;
        }
        if self.invalid_faces.is_empty() {
            self.invalid_edges.clear();
            return Ok(());
        }
        let mut me_removed = IndexedMapOfShape::new();
        self.remove_invalid_splits_by_inverted_edges(&mut me_removed)?;
        if self.invalid_faces.is_empty() {
            self.invalid_edges.clear();
            return Ok(());
        }
        self.remove_invalid_splits_from_valid(&dmfmvie)?;
        self.remove_inside_faces(&inverted_faces, &mf_to_check_int, &mf_inv_in_hole, &f_holes, &mut me_removed)?;

        let cf_im = Builder.make_compound();
        for f_im in self.of_images.values().iter().flatten() {
            Builder.add(&cf_im, f_im)?;
        }
        let mut dmef = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&cf_im, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef);
        self.filter_edges_images(&cf_im)?;
        self.filter_invalid_faces(&dmef, !me_removed.is_empty())?;
        if self.invalid_faces.is_empty() {
            self.invalid_edges.clear();
            return Ok(());
        }
        let mut me_use_in_rebuild = MapOfShape::new();
        self.filter_invalid_edges(&dmfmie, &me_removed, &mut me_use_in_rebuild)?;
        self.check_edges_created_by_vertex()?;

        self.last_inv_edges.clear();
        for e in self.invalid_edges.iter() {
            self.last_inv_edges.add(e);
            if !me_use_in_rebuild.contains(e) {
                self.edges_to_avoid.add(e);
            }
        }
        for f in self.invalid_faces.keys() {
            *self.already_inv_faces.bound_or_default(f) += 1;
        }
        Ok(())
    }

    /// `BuildSplitsOfFace` with the member `myFacesOrigins`.
    fn splits_of_face(&mut self, the_face: &Face, the_edges: &Shape, the_lf_images: &mut Vec<Shape>) -> Result<()> {
        let origins =
            self.faces_origins.as_mut().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces: faces origins"))?;
        build_splits_of_face(the_face, the_edges, origins, the_lf_images)
    }

    /// `myOFImages.ChangeFromKey`
    fn change_images(&mut self, f: &Shape) -> Result<&mut Vec<Shape>> {
        self.of_images.change_seek(f).ok_or(Error::NoSuchObject("BRepOffset_BuildOffsetFaces: images of a face"))
    }

    /// `myOFImages.FindFromKey`
    fn images_of(&self, f: &Shape) -> Result<&Vec<Shape>> {
        find_list(&self.of_images, f)
    }

    /// The images of the face, taken out of the map while a function changes them.
    fn take_images(&mut self, f: &Shape) -> Result<Vec<Shape>> {
        Ok(std::mem::take(self.change_images(f)?))
    }

    /// `BRepOffset_BuildOffsetFaces::GetEdges`: the edges to build the pieces of the face from, or nothing when there
    /// are no new ones.
    pub fn get_edges(
        &mut self,
        the_face: &Face,
        mut the_inv_map: Option<&mut IndexedMapOfShape>,
    ) -> Result<Option<Shape>> {
        // The bounds of the face.
        let mut mf_bounds = MapOfShape::new();
        for e in Explorer::find(the_face, ShapeEnum::Edge) {
            match self.oe_images.seek(&e) {
                Some(le_im) => le_im.iter().for_each(|x| {
                    mf_bounds.add(x);
                }),
                None => {
                    mf_bounds.add(&e);
                }
            }
        }
        let mut found = false;
        let mut update = false;
        let edges = Builder.make_compound();
        let mut me_fence = MapOfShape::new();
        for e in self.descendant(the_face)? {
            if !update {
                update = self.modified_edges.contains(&e);
            }
            let le_im = self.oe_images.seek(&e);
            let has_images = le_im.is_some();
            for e_im in le_im.map_or(std::slice::from_ref(&e), Vec::as_slice) {
                if has_images && !me_fence.add(e_im) {
                    continue;
                }
                if self.edges_to_avoid.contains(e_im) {
                    if let Some(m) = the_inv_map.as_mut() {
                        m.add(e_im);
                    }
                    if !update {
                        update = self.last_inv_edges.contains(e_im);
                    }
                    continue;
                }
                if process_micro_edge(&topods::edge(e_im)?)? {
                    continue;
                }
                Builder.add(&edges, e_im)?;
                if !found {
                    found = !mf_bounds.contains(e_im);
                }
                if has_images && !update {
                    update = self.modified_edges.contains(e_im);
                }
            }
        }
        Ok((found && update).then(|| edges.into_shape()))
    }

    /// `BRepOffset_BuildOffsetFaces::CheckIfArtificial`: whether the face is to be made invalid: some of its edges are
    /// in no piece. `the_men_inv` gets the edges next to the invalid ones that no piece has.
    pub fn check_if_artificial(
        &mut self,
        the_f: &Shape,
        the_lf_images: &[Shape],
        the_ce: &Shape,
        the_map_e_inv: &IndexedMapOfShape,
        the_men_inv: &mut MapOfShape,
    ) -> Result<bool> {
        let mut me_used = IndexedMapOfShape::new();
        for f_im in the_lf_images {
            top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut me_used);
            top_exp::map_shapes(f_im, ShapeEnum::Vertex, &mut me_used);
        }
        let mut mve = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_ce, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve);
        for e_inv in the_map_e_inv.iter() {
            for v in Explorer::find(e_inv, ShapeEnum::Vertex) {
                for en_inv in mve.seek(&v).into_iter().flatten() {
                    if !me_used.contains(en_inv) {
                        the_men_inv.add(en_inv);
                    }
                }
            }
        }
        if the_men_inv.is_empty() {
            return Ok(false);
        }
        let mut me_found = IndexedMapOfShape::new();
        top_exp::map_shapes(the_ce, ShapeEnum::Edge, &mut me_found);
        for e in self.descendant(the_f)? {
            match self.oe_images.seek(&e) {
                Some(le_im) => {
                    let mut checked = false;
                    let mut used = false;
                    for e_im in le_im {
                        if !me_found.contains(e_im) || the_men_inv.contains(e_im) {
                            continue;
                        }
                        checked = true;
                        if me_used.contains(e_im) {
                            used = true;
                            break;
                        }
                    }
                    if checked && !used {
                        return Ok(true);
                    }
                }
                None => {
                    if me_found.contains(&e) && !the_men_inv.contains(&e) && !me_used.contains(&e) {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidEdges`: judges the edges of the pieces of one face. An edge is invalid
    /// when its orientation in the face, or the places of its vertices, are not those of the original edge. An edge that
    /// comes from a vertex, where two faces meet that share no edge, is judged by the original edges round the vertex.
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
        let f_or = topods::face(&self.face_origin(the_f)?)?;
        let analyzer = self.analyzer;
        let mut me_inv = IndexedMapOfShape::new();
        let mut me_val = MapOfShape::new();
        // Internal edges.
        let mut me_int = MapOfShape::new();
        // For the check of inverted edges.
        let mut dmve = IndexedDataMapOfShapeListOfShape::new();
        let mut dmef = IndexedDataMapOfShapeListOfShape::new();
        let mut m_edges = IndexedMapOfShape::new();
        // From the original shapes to their offset images.
        let mut images = DataMapOfShapeListOfShape::new();
        for f_im in the_lf_images {
            for e in Explorer::find(f_im, ShapeEnum::Edge) {
                m_edges.add(&e);
                append_to_list(list_of(&mut dmef, &e), f_im);
                for v in topods::Iterator::of(&e) {
                    append_to_list(list_of(&mut dmve, &v), &e);
                }
                for s_or in self.edge_origins(&e).into_iter().flatten() {
                    if let Some(s_in_f) = find_shape(s_or, &f_or, analyzer) {
                        append_to_list(images.bound_or_default(&s_in_f), &e);
                    }
                }
            }
        }
        // The edges round each vertex of the original face, filled when first needed.
        let mut dmvef_or = IndexedDataMapOfShapeListOfShape::new();
        for f_im in the_lf_images {
            let mut mve = MapOfShape::new();
            let mut mie = IndexedMapOfShape::new();
            for s_im in Explorer::find(f_im, ShapeEnum::Edge) {
                let e_im = topods::edge(&s_im)?;
                if e_im.orientation() == Orientation::Internal {
                    me_int.add(&e_im);
                    continue;
                }
                let Some(le_or) = self.edge_origins(&e_im).filter(|l| !l.is_empty()).cloned() else {
                    continue;
                };
                let nb_v_or = le_or.iter().filter(|s| s.shape_type() == ShapeEnum::Vertex).count();
                if nb_v_or > 1 && le_or.len() - nb_v_or > 1 {
                    continue;
                }
                let mut me = MapOfShape::new();
                let mut mv = MapOfShape::new();
                let mut mf = MapOfShape::new();
                let mut invalid = false;
                let mut is_checked = false;
                let nb_p = nb_points(&e_im)?;
                let mut nb_inv = 0;
                let use_vertex =
                    nb_v_or == 1 && find_list(&dmef, &e_im)?.len() == 1 && !self.oe_origins.is_bound(&e_im);
                for s_or in &le_or {
                    let is_vertex = s_or.shape_type() == ShapeEnum::Vertex;
                    let mut e_or_f: Option<Shape> = None;
                    if is_vertex {
                        if !use_vertex {
                            continue;
                        }
                        // The edges of the original face at the vertex.
                        if dmvef_or.is_empty() {
                            top_exp::map_shapes_and_ancestors(
                                &f_or,
                                ShapeEnum::Vertex,
                                ShapeEnum::Edge,
                                &mut dmvef_or,
                            );
                        }
                        if let Some(lef_or) = dmvef_or.seek(s_or) {
                            let ce_or = Builder.make_compound();
                            // An edge from a vertex between tangent edges is not judged.
                            let mut all_tgt = true;
                            let v_ref = get_average_tangent(
                                lef_or.first().ok_or(Error::NoSuchObject("FindInvalidEdges"))?,
                                nb_p,
                            )?;
                            for e_or in lef_or {
                                Builder.add(&ce_or, e_or)?;
                                let v_cur = get_average_tangent(e_or, nb_p)?;
                                if !v_ref.is_parallel(&v_cur, precision::angular())? {
                                    all_tgt = false;
                                }
                            }
                            if !all_tgt {
                                e_or_f = Some(ce_or.into_shape());
                            }
                        }
                    } else {
                        e_or_f = find_shape(s_or, &f_or, analyzer);
                        append_to_list(the_dme_or_le_im.bound_or_default(s_or), &e_im);
                    }
                    let Some(e_or_f) = e_or_f else {
                        continue;
                    };
                    if is_vertex {
                        // Do the original edges at the vertex still share it?
                        let mut mv_total = MapOfShape::new();
                        let mut nb_checked = 0;
                        for e_or in topods::Iterator::of(&e_or_f) {
                            let Some(l_im) = images.seek(&e_or) else {
                                continue;
                            };
                            nb_checked += 1;
                            let mut mv_loc = IndexedDataMapOfShapeListOfShape::new();
                            for im in l_im {
                                top_exp::map_shapes_and_ancestors(im, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mv_loc);
                            }
                            for (v, l) in mv_loc.iter() {
                                if l.len() > 1 && !mv_total.add(v) {
                                    invalid = true;
                                    the_edges_invalid_by_vertex.add(&e_im);
                                    break;
                                }
                            }
                            if invalid {
                                break;
                            }
                        }
                        if !invalid && nb_checked < 2 {
                            continue;
                        }
                        the_edges_valid_by_vertex.add(&e_im);
                    } else {
                        // The mean tangents, each with the orientation of its edge, must point the same way.
                        let v_sum1 = get_average_tangent(&e_im, nb_p)?.normalized()?;
                        let v_sum2 = get_average_tangent(&e_or_f, nb_p)?.normalized()?;
                        let cos = v_sum1.dot(&v_sum2);
                        if cos.abs() < 0.9999 {
                            continue;
                        }
                        me.add(&e_or_f);
                        for v in Explorer::find(&e_or_f, ShapeEnum::Vertex) {
                            mv.add(&v);
                        }
                        if let Some(a) = analyzer {
                            for x in a.ancestors(&e_or_f)? {
                                mf.add(x);
                            }
                        }
                        if cos < precision::confusion() {
                            invalid = true;
                            nb_inv += 1;
                        }
                    }
                    is_checked = true;
                }
                if !is_checked {
                    continue;
                }
                let mut local_only = nb_v_or > 1 && le_or.len() - nb_v_or > 1;
                let nb_e = me.extent();
                let nb_v = mv.extent();
                if nb_e > 1 && nb_v == 2 * nb_e {
                    // The edge comes from edges that are not connected, and could fill parts that it should not. It
                    // counts for this face only, when it comes from more than two faces that all agree, and is not on
                    // the bounds of the pieces.
                    let mut skip = true;
                    if mf.extent() > 2 && (nb_inv == 0 || nb_inv == nb_e) && the_lf_images.len() > 2 {
                        skip = false;
                        'vertices: for v in topods::Iterator::of(&e_im) {
                            for e in find_list(&dmve, &v)? {
                                if find_list(&dmef, e)?.len() < 2 {
                                    skip = true;
                                    break 'vertices;
                                }
                            }
                        }
                    }
                    if skip {
                        continue;
                    }
                    local_only = true;
                }
                if invalid {
                    if !local_only {
                        self.invalid_edges.add(&e_im);
                    }
                    mie.add(&e_im);
                    me_inv.add(&e_im);
                    continue;
                }
                let inverted =
                    if nb_e == 0 || local_only { false } else { self.check_inverted(&e_im, &f_or, &dmve, &m_edges)? };
                if !inverted || nb_v_or == 0 {
                    if !local_only {
                        self.valid_edges.add(&e_im);
                    }
                    mve.add(&e_im);
                    me_val.add(&e_im);
                }
            }
            if !mve.is_empty() {
                the_dmfmve.bind(f_im, mve);
            }
            if !mie.is_empty() {
                the_dmfmie.bind(f_im, mie);
            }
        }

        let mut mvie = MapOfShape::new();
        let mut mne = MapOfShape::new();
        for e_im in me_inv.iter() {
            // Valid in one piece of the face and invalid in another: neutral.
            if me_val.contains(e_im) {
                mne.add(e_im);
                continue;
            }
            // The inverted images of the origins of invalid edges are invalid too.
            if !self.inverted_edges.contains(e_im) {
                continue;
            }
            for oe_or in self.oe_origins.seek(e_im).into_iter().flatten() {
                for e_im1 in self.oe_images.find(oe_or)? {
                    if m_edges.contains(e_im1)
                        && !me_inv.contains(e_im1)
                        && !me_int.contains(e_im1)
                        && self.inverted_edges.contains(e_im1)
                    {
                        self.invalid_edges.add(e_im1);
                        mvie.add(e_im1);
                    }
                }
            }
        }
        if !mne.is_empty() {
            the_dmfmne.bind(the_f, mne);
        }
        if !mvie.is_empty() {
            the_dmfmvie.bind(the_f, mvie);
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidEdges`: looks for edges that are judged in one piece and not in another
    /// that lies on the same place, and decides whether they are neutral in the face of the other.
    pub fn find_invalid_edges_of_faces(
        &mut self,
        the_lf_offset: &[Shape],
        the_loc_inv_edges: &mut DataMapOfShapeIndexedMapOfShape,
        the_loc_valid_edges: &mut DataMapOfShapeMapOfShape,
        the_neutral_edges: &mut DataMapOfShapeMapOfShape,
    ) -> Result<()> {
        // The pieces in which an edge is not judged.
        let mut me_unclassified: IndexedDataMapOfShape<MapOfShape> = IndexedDataMapOfShape::new();
        let mut f_split_f_offset = DataMapOfShapeShape::new();
        // Faces that the analysis added are left out.
        let mut new_faces = MapOfShape::new();
        if let Some(a) = self.analyzer {
            let mut map_new_tmp = MapOfShape::new();
            for f in a.new_faces() {
                map_new_tmp.add(f);
            }
            for f_offset in the_lf_offset {
                if map_new_tmp.contains(&self.face_origin(f_offset)?) {
                    new_faces.add(f_offset);
                }
            }
        }
        let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
        for f in the_lf_offset {
            if new_faces.contains(f) {
                continue;
            }
            for f_im in self.images_of(f)? {
                top_exp::map_shapes_and_ancestors(f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
                let me_invalid = the_loc_inv_edges.seek(f_im);
                let me_valid = the_loc_valid_edges.seek(f_im);
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    if self.invalid_edges.contains(&e) != self.valid_edges.contains(&e)
                        && !me_invalid.is_some_and(|m| m.contains(&e))
                        && !me_valid.is_some_and(|m| m.contains(&e))
                    {
                        let i = me_unclassified.add(&e, MapOfShape::new());
                        me_unclassified.change_from_index(i).add(f_im);
                        f_split_f_offset.bind(f_im, f.clone());
                    }
                }
            }
        }
        for (e, mf_unclassified) in me_unclassified.iter() {
            for f_classified in find_list(&ef_map, e)? {
                if mf_unclassified.contains(f_classified) {
                    continue;
                }
                let mut edge_set_class = ShapeSet::new();
                edge_set_class.add(f_classified, ShapeEnum::Edge);
                let e_classified = find_shape(e, f_classified, None).ok_or(Error::NullObject("FindInvalidEdges"))?;
                let ori_class = e_classified.orientation();
                let dn_class = AlgoTools3D::get_normal_to_face_on_edge(
                    &topods::edge(&e_classified)?,
                    &topods::face(f_classified)?,
                    &mut self.context,
                )?;
                let is_invalid = the_loc_inv_edges.seek(f_classified).is_some_and(|m| m.contains(e));
                for f_unclassified in mf_unclassified.iter() {
                    let mut edge_set_unclass = ShapeSet::new();
                    edge_set_unclass.add(f_unclassified, ShapeEnum::Edge);
                    if !edge_set_class.is_equal(&edge_set_unclass) {
                        continue;
                    }
                    let dn_unclass = AlgoTools3D::get_normal_to_face_on_edge(
                        &topods::edge(e)?,
                        &topods::face(f_unclassified)?,
                        &mut self.context,
                    )?;
                    let is_same_ori = dn_class.is_equal(&dn_unclass, precision::angular());
                    // Other pieces of the same face that have the edge with another orientation.
                    let f_offset = f_split_f_offset.find(f_unclassified)?;
                    for f_sp in self.images_of(f_offset)? {
                        if f_sp.is_same(f_unclassified) || !mf_unclassified.contains(f_sp) {
                            continue;
                        }
                        let mut ori_unclass = find_shape(e, f_sp, None).map_or(Orientation::External, |s| s.orientation());
                        if !is_same_ori {
                            ori_unclass = ori_unclass.reverse();
                        }
                        if ori_class != ori_unclass {
                            the_neutral_edges.bound_or_default(f_offset).add(e);
                            if is_invalid && is_same_ori {
                                add_as_neutral(e, f_classified, f_sp, the_loc_inv_edges, the_loc_valid_edges);
                            } else {
                                add_as_neutral(e, f_sp, f_classified, the_loc_inv_edges, the_loc_valid_edges);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::MakeInvertedEdgesInvalid`: inverted edges with both ends on one closed loop of
    /// invalid edges become invalid.
    pub fn make_inverted_edges_invalid(&mut self, the_lf_offset: &[Shape]) -> Result<()> {
        if self.invalid_edges.is_empty() || self.inverted_edges.is_empty() {
            return Ok(());
        }
        let cbe_inv = Builder.make_compound();
        for e in self.invalid_edges.iter() {
            Builder.add(&cbe_inv, e)?;
        }
        let lcb = make_connexity_blocks(&cbe_inv, ShapeEnum::Vertex, ShapeEnum::Edge);
        // From each vertex of a closed loop to the loop.
        let mut dmvcb = DataMapOfShapeShape::new();
        for cb in &lcb {
            let mut dmve = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(cb, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve);
            if dmve.values().iter().any(|l| l.len() != 2) {
                continue;
            }
            for v in dmve.keys() {
                dmvcb.bind(v, cb.clone());
            }
        }
        for f in the_lf_offset {
            let lf_im = find_list(&self.of_images, f)?;
            for f_im in lf_im {
                for s in Explorer::find(f_im, ShapeEnum::Edge) {
                    let e = topods::edge(&s)?;
                    if !self.invalid_edges.contains(&e) && self.inverted_edges.contains(&e) {
                        let cb1 = dmvcb.seek(&top_exp::first_vertex(&e, false));
                        let cb2 = dmvcb.seek(&top_exp::last_vertex(&e, false));
                        if let (Some(cb1), Some(cb2)) = (cb1, cb2) {
                            if cb1.is_same(cb2) {
                                self.invalid_edges.add(&e);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FindInvalidFaces`: judges the pieces of a face by their edges. A piece is invalid
    /// when two of its edges that are not connected have changed their orientation, or when all edges that were judged
    /// are invalid in it. It is removed when all of these are valid in another piece of the face. It stays when some
    /// edges are valid in it.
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
        let treat_inverted_as_invalid = the_lf_images.len() == 1;
        // Edges that are neutral no more.
        let mut men_rem = IndexedMapOfShape::new();
        // Faces to look at again.
        let mut lfpt: Vec<Shape> = Vec::new();
        let mut dmef = IndexedDataMapOfShapeListOfShape::new();
        for f_im in the_lf_images.iter() {
            top_exp::map_shapes_and_ancestors(f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef);
        }
        let mut i = 0;
        while i < the_lf_images.len() {
            occt_parallel::tick();
            let s_im = the_lf_images[i].clone();
            let f_im = topods::face(&s_im)?;
            let mve = the_dmfmve.seek(&f_im);
            let mie = the_dmfmie.seek(&f_im);
            let mut has_valid = false;
            let mut all_valid = true;
            let mut all_invalid = true;
            let mut has_really_invalid = false;
            let mut all_inv_neutral = true;
            let mut is_invalid_by_inverted = true;
            let mut has_inverted = false;
            let mut nb_checked = 0;
            for e_im in Explorer::find(outer_wire(&f_im)?.as_shape(), ShapeEnum::Edge) {
                let is_valid = self.valid_edges.contains(&e_im);
                let mut is_invalid = self.invalid_edges.contains(&e_im);
                let is_neutral = the_me_neutral.contains(&e_im);
                if !is_valid && !is_invalid && !is_neutral {
                    continue;
                }
                // Edges from a vertex count on the bounds only.
                if (the_edges_invalid_by_vertex.contains(&e_im) || the_edges_valid_by_vertex.contains(&e_im))
                    && find_list(&dmef, &e_im)?.len() != 1
                {
                    continue;
                }
                nb_checked += 1;
                let is_invalid_loc = mie.is_some_and(|m| m.contains(&e_im));
                has_really_invalid =
                    is_invalid && is_invalid_loc && !is_valid && !the_edges_invalid_by_vertex.contains(&e_im);
                if has_really_invalid {
                    break;
                }
                let is_valid_loc = mve.is_some_and(|m| m.contains(&e_im));
                let is_inverted = self.inverted_edges.contains(&e_im);
                if !is_invalid && !is_invalid_loc && treat_inverted_as_invalid {
                    is_invalid = is_inverted;
                }
                if is_valid_loc && is_neutral {
                    has_valid = true;
                }
                all_valid &= is_valid_loc;
                all_invalid &= is_invalid || is_invalid_loc;
                all_inv_neutral &= all_invalid && is_neutral;
                is_invalid_by_inverted &= is_invalid_loc || is_inverted;
                has_inverted |= is_inverted;
            }
            if nb_checked == 0 {
                i += 1;
                continue;
            }
            if !has_really_invalid && (all_inv_neutral && !has_valid) && nb_checked > 1 {
                if has_inverted {
                    // The piece is there because parts overlap, not because more than two faces meet: it stays.
                    i += 1;
                    continue;
                }
                top_exp::map_shapes(&f_im, ShapeEnum::Edge, &mut men_rem);
                the_lf_images.remove(i);
                continue;
            }
            if has_really_invalid
                || (all_invalid && !(has_valid || all_valid) && (!all_inv_neutral || nb_checked != 1))
            {
                the_inv_faces.push(s_im);
                if the_mf_holes.contains(&f_im) {
                    the_mf_inv_in_hole.add(&f_im);
                }
                i += 1;
                continue;
            }
            if the_mf_holes.contains(&f_im) {
                top_exp::map_shapes(&f_im, ShapeEnum::Edge, &mut men_rem);
                the_lf_images.remove(i);
                continue;
            }
            if is_invalid_by_inverted && !(has_valid || all_valid) {
                // Nothing but inverted and locally invalid edges.
                the_inverted_faces.push(s_im.clone());
            }
            if !all_inv_neutral {
                lfpt.push(s_im);
            } else {
                top_exp::map_shapes(&f_im, ShapeEnum::Edge, &mut men_rem);
            }
            i += 1;
        }
        if lfpt.is_empty() || men_rem.is_empty() {
            return Ok(());
        }
        // Once more, with fewer neutral edges.
        for s_im in lfpt {
            let f_im = topods::face(&s_im)?;
            let mve = the_dmfmve.seek(&f_im);
            let mut has_valid = false;
            let mut all_valid = true;
            let mut all_invalid = true;
            for e_im in Explorer::find(outer_wire(&f_im)?.as_shape(), ShapeEnum::Edge) {
                let mut is_invalid = self.invalid_edges.contains(&e_im);
                let is_neutral = the_me_neutral.contains(&e_im) && !men_rem.contains(&e_im);
                let is_valid_loc = mve.is_some_and(|m| m.contains(&e_im));
                if !is_invalid && treat_inverted_as_invalid {
                    is_invalid = self.inverted_edges.contains(&e_im);
                }
                if is_valid_loc && is_neutral {
                    has_valid = true;
                }
                all_valid = all_valid && is_valid_loc;
                all_invalid = all_invalid && is_invalid;
            }
            if all_invalid && !has_valid && !all_valid {
                the_inv_faces.push(s_im);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesInsideHoleWires`: the pieces that lie in the images of the holes of the
    /// original face, without those whose removal would leave a gap.
    pub fn find_faces_inside_hole_wires(
        &mut self,
        the_f_origin: &Face,
        the_f_offset: &Face,
        the_lf_images: &[Shape],
        the_dme_or_le_im: &DataMapOfShapeListOfShape,
        the_ef_map: &IndexedDataMapOfShapeListOfShape,
        the_mf_holes: &mut MapOfShape,
    ) -> Result<()> {
        if the_lf_images.is_empty() {
            return Ok(());
        }
        let outer = outer_wire(the_f_origin)?;
        let hole_wires: Vec<Shape> = Explorer::find(the_f_origin, ShapeEnum::Wire)
            .filter(|w| !w.is_same(&outer) && w.orientation() != Orientation::Internal)
            .collect();
        if hole_wires.is_empty() {
            return Ok(());
        }
        let mut new_holes = self.f_new_holes.bound_or_default(the_f_origin).clone();
        if new_holes.is_empty() {
            // The faces of the holes: new planar faces inside the images of the edges of each hole wire.
            let mut me_splits = IndexedMapOfShape::new();
            for f_im in the_lf_images {
                top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut me_splits);
            }
            for hole_wire in &hole_wires {
                let mut me_im_wire = IndexedMapOfShape::new();
                for e_or in topods::Iterator::of(hole_wire) {
                    for e_im in the_dme_or_le_im.seek(&e_or).into_iter().flatten() {
                        if me_splits.contains(e_im) {
                            me_im_wire.add(e_im);
                        }
                    }
                }
                if me_im_wire.is_empty() {
                    continue;
                }
                let le: Vec<Shape> = me_im_wire
                    .iter()
                    .flat_map(|e| [e.oriented(Orientation::Forward), e.oriented(Orientation::Reversed)])
                    .collect();
                let mut bf = BuilderFace::new();
                bf.set_face(&the_f_offset.oriented(Orientation::Forward));
                bf.set_shapes(le);
                bf.perform()?;
                let lf_new = bf.areas();
                if lf_new.is_empty() {
                    continue;
                }
                // An inverted outer edge means that the offset has filled the hole.
                let mut dmef_new = IndexedDataMapOfShapeListOfShape::new();
                for f_new in lf_new {
                    top_exp::map_shapes_and_ancestors(f_new, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef_new);
                }
                if dmef_new.iter().any(|(e, l)| l.len() == 1 && self.inverted_edges.contains(e)) {
                    continue;
                }
                new_holes.extend_from_slice(lf_new);
            }
            self.f_new_holes.bind(the_f_origin, new_holes.clone());
        }
        // The faces round each edge of the pieces, and of the pieces in holes.
        let mut ef_splits_map = IndexedDataMapOfShapeListOfShape::new();
        let mut ef_holes_map = IndexedDataMapOfShapeListOfShape::new();
        for s_im in the_lf_images {
            let f_im = topods::face(s_im)?;
            top_exp::map_shapes_and_ancestors(&f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_splits_map);
            let Some((p3d, _)) = AlgoTools3D::point_in_face(&f_im, &mut self.context)? else {
                continue;
            };
            let tol = bt::tolerance_face(&f_im);
            for f_new in &new_holes {
                if self.context.is_valid_point_for_face(&p3d, &topods::face(f_new)?, tol)? {
                    the_mf_holes.add(&f_im);
                    top_exp::map_shapes_and_ancestors(&f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_holes_map);
                    break;
                }
            }
        }
        // A piece stays when an edge on the bounds of the holes, but not of the pieces, has no other face.
        for (e, lf_holes) in ef_holes_map.iter() {
            let [f_hole] = lf_holes.as_slice() else {
                continue;
            };
            if !the_mf_holes.contains(f_hole) {
                continue;
            }
            if find_list(&ef_splits_map, e)?.len() == 1 {
                continue;
            }
            if find_list(the_ef_map, e)?.len() == 2 {
                the_mf_holes.remove(f_hole);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::CheckInverted`: whether the direction from the first to the last vertex of the
    /// offset edge is opposite to that of the original edge. Such edges go into the map of inverted edges.
    pub fn check_inverted(
        &mut self,
        the_e_im: &Edge,
        the_f_or: &Face,
        the_dmve: &IndexedDataMapOfShapeListOfShape,
        the_m_edges: &IndexedMapOfShape,
    ) -> Result<bool> {
        // The ends of the offset edge, or of all pieces of the edge it comes from.
        let (mut vi1, mut vi2) = top_exp::vertices(the_e_im, false);
        let mut le_images: Vec<Shape> = Vec::new();
        if let Some(l_offset_or) = self.oe_origins.seek(the_e_im) {
            let images = Builder.make_wire();
            let mut m_im_fence = MapOfShape::new();
            for e_offset_or in l_offset_or {
                for im in self.oe_images.find(e_offset_or)? {
                    if the_m_edges.contains(im) && m_im_fence.add(im) {
                        Builder.add(&images, im)?;
                        le_images.push(im.clone());
                    }
                }
            }
            // Vertices with one edge.
            let mut dm_im_ve = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(&images, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dm_im_ve);
            let lv_alone: Vec<&Shape> = dm_im_ve.iter().filter(|(_, l)| l.len() == 1).map(|(v, _)| v).collect();
            if let [first, .., last] = lv_alone.as_slice() {
                let vw1 = topods::vertex(first)?;
                let vw2 = topods::vertex(last)?;
                let pi1 = bt::try_pnt(&vi1)?;
                let dist1 = pi1.square_distance(&bt::try_pnt(&vw1)?);
                let dist2 = pi1.square_distance(&bt::try_pnt(&vw2)?);
                (vi1, vi2) = if dist1 < dist2 { (vw1, vw2) } else { (vw2, vw1) };
            }
        } else {
            le_images.push(the_e_im.as_shape().clone());
        }
        // The original edges whose offsets meet at each of these vertices.
        let mut loe: [Vec<Shape>; 2] = [Vec::new(), Vec::new()];
        for (vi, loe) in [&vi1, &vi2].into_iter().zip(&mut loe) {
            let mut m_fence = MapOfShape::new();
            for ei in find_list(the_dmve, vi)? {
                for eo in self.edge_origins(ei).into_iter().flatten() {
                    if eo.shape_type() == ShapeEnum::Edge
                        && m_fence.add(eo)
                        && find_shape(eo, the_f_or, None).is_some()
                    {
                        append_to_list(loe, eo);
                    }
                }
            }
        }
        if loe[0].len() < 2 || loe[1].len() < 2 {
            return Ok(false);
        }
        // The vertex that most of these edges share.
        let mut vo = [Vertex::default(), Vertex::default()];
        for (loe, vo) in loe.iter().zip(&mut vo) {
            let mut dmve_loc = IndexedDataMapOfShapeListOfShape::new();
            for e in loe {
                top_exp::map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve_loc);
            }
            let mut nb_e_max = 0;
            for (v, l) in dmve_loc.iter() {
                if l.len() > 1 && l.len() > nb_e_max {
                    *vo = topods::vertex(v)?;
                    nb_e_max = l.len();
                }
            }
            if vo.is_null() {
                return Ok(false);
            }
        }
        if vo[0].is_same(&vo[1]) {
            return Ok(false);
        }
        let vi = Vec3::from_points(&bt::try_pnt(&vi1)?, &bt::try_pnt(&vi2)?);
        let vo = Vec3::from_points(&bt::try_pnt(&vo[0])?, &bt::try_pnt(&vo[1])?);
        let inverted = (vi.angle(&vo)? - std::f64::consts::PI).abs() < 1.0e-4;
        if inverted {
            for e in &le_images {
                self.inverted_edges.add(e);
            }
        }
        Ok(inverted)
    }

    /// `BRepOffset_BuildOffsetFaces::CheckInvertedBlock`: whether the block of faces can be removed for its inverted
    /// edges.
    pub fn check_inverted_block(
        &mut self,
        the_cb: &Shape,
        the_lcbf: &[Shape],
        the_dmcbv_inverted: &mut DataMapOfShapeMapOfShape,
        the_dmcbv_all: &mut DataMapOfShapeMapOfShape,
    ) -> Result<bool> {
        // 1. More than one face.
        if the_cb.nb_children() < 2 {
            return Ok(false);
        }
        // 2. Two connected inverted edges that are not pieces of one edge.
        let mut mecb_inv = MapOfShape::new();
        let cecb_inv = Builder.make_compound();
        for e in Explorer::find(the_cb, ShapeEnum::Edge) {
            if self.inverted_edges.contains(&e) && mecb_inv.add(&e) {
                Builder.add(&cecb_inv, &e)?;
            }
        }
        if mecb_inv.extent() < 2 {
            return Ok(false);
        }
        let has_unique = make_connexity_blocks(&cecb_inv, ShapeEnum::Vertex, ShapeEnum::Edge).iter().any(|cbe| {
            let mut nb_unique = 0;
            let mut me_origins = MapOfShape::new();
            for e in topods::Iterator::of(cbe) {
                let Some(le_or) = self.oe_origins.seek(&e) else {
                    me_origins.add(&e);
                    nb_unique += 1;
                    continue;
                };
                nb_unique += le_or.iter().filter(|e_or| me_origins.add(e_or)).count();
            }
            nb_unique >= 2
        });
        if !has_unique {
            return Ok(false);
        }
        // 3. No vertex of its inverted edges is in another block.
        for cb in std::iter::once(the_cb).chain(the_lcbf) {
            if !the_dmcbv_inverted.is_bound(cb) {
                let mv_inverted = the_dmcbv_inverted.bound(cb, MapOfShape::new());
                let mv_all = the_dmcbv_all.bound(cb, MapOfShape::new());
                get_vertices_on_edges(cb, &self.inverted_edges, mv_inverted, mv_all);
            }
            if !cb.is_same(the_cb) {
                let mv_inverted = the_dmcbv_inverted.find(the_cb)?;
                let mv_all1 = the_dmcbv_all.find(cb)?;
                if mv_inverted.iter().any(|v| mv_all1.contains(v)) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsByInvertedEdges`: removes invalid pieces that have two inverted
    /// edges that are not connected. `the_me_removed` gets the edges of what is removed.
    pub fn remove_invalid_splits_by_inverted_edges(&mut self, the_me_removed: &mut IndexedMapOfShape) -> Result<()> {
        if self.inverted_edges.is_empty() {
            return Ok(());
        }
        // Pieces of one face that touch in a vertex only have to be rebuilt; their edges are not used.
        let mut me_avoid = IndexedMapOfShape::new();
        let mut dmvf = DataMapOfShapeListOfShape::new();
        for i in 1..=self.of_images.extent() {
            let lf_im = self.of_images.find_from_index(i).clone();
            let cf_im = Builder.make_compound();
            let mut dmef = DataMapOfShapeListOfShape::new();
            for f in &lf_im {
                Builder.add(&cf_im, f)?;
                // Edges inside are not used either.
                for e in Explorer::find(f, ShapeEnum::Edge) {
                    if dmef.is_bound(&e) {
                        me_avoid.add(&e);
                    }
                    append_to_list(dmef.bound_or_default(&e), f);
                }
                for v in Explorer::find(f, ShapeEnum::Vertex) {
                    append_to_list(dmvf.bound_or_default(&v), f);
                }
            }
            let lcbf = make_connexity_blocks(&cf_im, ShapeEnum::Edge, ShapeEnum::Face);
            if lcbf.len() == 1 {
                continue;
            }
            let mut dmcbv_inverted = DataMapOfShapeMapOfShape::new();
            let mut dmcbv_all = DataMapOfShapeMapOfShape::new();
            for cb in &lcbf {
                if !self.check_inverted_block(cb, &lcbf, &mut dmcbv_inverted, &mut dmcbv_all)? {
                    top_exp::map_shapes(cb, ShapeEnum::Edge, &mut me_avoid);
                }
            }
        }
        // The others can be removed when more than three faces meet at one end.
        let mut me_rem = MapOfShape::new();
        for e in self.inverted_edges.iter() {
            if !me_avoid.contains(e)
                && topods::Iterator::of(e).any(|v| dmvf.seek(&v).is_some_and(|l| l.len() > 3))
            {
                me_rem.add(e);
            }
        }
        if me_rem.is_empty() {
            return Ok(());
        }
        let mut inv_faces = IndexedDataMapOfShapeListOfShape::new();
        let mut mf_rem = MapOfShape::new();
        let mut mf_to_update = IndexedMapOfShape::new();
        for i in 1..=self.invalid_faces.extent() {
            let f = self.invalid_faces.find_key(i).clone();
            let lf_im = self.invalid_faces.change_from_index(i);
            let mut k = 0;
            while k < lf_im.len() {
                occt_parallel::tick();
                let f_im = &lf_im[k];
                let ce_inv = Builder.make_compound();
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    if me_rem.contains(&e) {
                        Builder.add(&ce_inv, &e)?;
                    }
                }
                if make_connexity_blocks(&ce_inv, ShapeEnum::Vertex, ShapeEnum::Edge).len() >= 2 {
                    mf_to_update.add(&f);
                    mf_rem.add(f_im);
                    lf_im.remove(k);
                } else {
                    k += 1;
                }
            }
            if !lf_im.is_empty() {
                inv_faces.add(&f, lf_im.clone());
            }
        }
        if mf_rem.is_empty() {
            return Ok(());
        }
        self.invalid_faces = inv_faces;
        for f in mf_to_update.iter() {
            self.change_images(f)?.retain(|f_im| {
                let remove = mf_rem.contains(f_im);
                if remove {
                    top_exp::map_shapes(f_im, ShapeEnum::Edge, the_me_removed);
                }
                !remove
            });
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplitsFromValid`: takes blocks of invalid pieces out of the images: a
    /// block of one face, a block whose faces all have other images, and faces that are connected by inverted edges.
    pub fn remove_invalid_splits_from_valid(&mut self, the_dmfmvie: &DataMapOfShapeMapOfShape) -> Result<()> {
        let mut m_fence = MapOfShape::new();
        let mut mf_to_rem = MapOfShape::new();
        let cf_inv = Builder.make_compound();
        let mut dmifof = DataMapOfShapeShape::new();
        for (f, lf_inv) in self.invalid_faces.iter() {
            // Valid faces marked as invalid stay.
            if self.art_invalid_faces.is_bound(f) {
                continue;
            }
            for f_im in lf_inv {
                if m_fence.add(f_im) {
                    Builder.add(&cf_inv, f_im)?;
                    dmifof.bind(f_im, f.clone());
                }
            }
        }
        for cb in &make_connexity_blocks(&cf_inv, ShapeEnum::Edge, ShapeEnum::Face) {
            let faces: Vec<Shape> = Explorer::find(cb, ShapeEnum::Face).collect();
            // Are there valid images left?
            let mut to_remove = true;
            if faces.len() > 1 {
                for f_im in &faces {
                    let f = dmifof.find(f_im)?;
                    if self.images_of(f)?.len() == find_list(&self.invalid_faces, f)?.len() {
                        to_remove = false;
                        break;
                    }
                }
            }
            if to_remove {
                for f in &faces {
                    mf_to_rem.add(f);
                }
                continue;
            }
            let mut dmef = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(cb, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef);
            let mut dmff = DataMapOfShapeListOfShape::new();
            for f_cb in &faces {
                dmff.bound_or_default(dmifof.find(f_cb)?).push(f_cb.clone());
            }
            // Of the pieces of one face all are removed or none.
            for (f, lf_cb) in dmff.iter() {
                let valid_inverted = the_dmfmvie.seek(f);
                let mut remove = false;
                for f_cb in lf_cb {
                    let mut by_inverted = true;
                    for e_cb in Explorer::find(f_cb, ShapeEnum::Edge) {
                        if valid_inverted.is_some_and(|m| m.contains(&e_cb))
                            || (find_list(&dmef, &e_cb)?.len() > 1 && !self.inverted_edges.contains(&e_cb))
                        {
                            by_inverted = false;
                            break;
                        }
                    }
                    if by_inverted {
                        remove = true;
                        break;
                    }
                }
                if remove {
                    for f_cb in lf_cb {
                        mf_to_rem.add(f_cb);
                    }
                }
            }
        }
        if !mf_to_rem.is_empty() {
            for i in 1..=self.invalid_faces.extent() {
                let f = self.invalid_faces.find_key(i).clone();
                self.change_images(&f)?.retain(|f_im| !mf_to_rem.contains(f_im));
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInsideFaces`: builds solids from all pieces and removes the pieces inside
    /// them, the solids that are made of invalid pieces only, and what hangs on the solids. The edges of what is removed
    /// go into `the_me_removed`; those inside the solids are kept in the member `inside_edges`, which C++ gets as the
    /// argument `theMEInside`.
    pub fn remove_inside_faces(
        &mut self,
        the_inverted_faces: &[Shape],
        the_mf_to_check_int: &IndexedMapOfShape,
        the_mf_inv_in_hole: &IndexedMapOfShape,
        the_f_holes: &Shape,
        the_me_removed: &mut IndexedMapOfShape,
    ) -> Result<()> {
        let mut ls: Vec<Shape> = Vec::new();
        let mut m_fence = MapOfShape::new();
        let mut mf_inv = IndexedMapOfShape::new();
        let mut dmf_im_f = DataMapOfShapeShape::new();
        for (f, lf_im) in self.of_images.iter() {
            // The pieces of one face are one argument, so that they are not intersected with each other.
            let cf_im = Builder.make_compound();
            for f_im in self.invalid_faces.seek(f).into_iter().flatten() {
                if m_fence.add(f_im) {
                    Builder.add(&cf_im, f_im)?;
                    dmf_im_f.bind(f_im, f.clone());
                    mf_inv.add(f_im);
                }
            }
            for f_im in lf_im {
                if m_fence.add(f_im) {
                    Builder.add(&cf_im, f_im)?;
                    dmf_im_f.bind(f_im, f.clone());
                }
            }
            ls.push(cf_im.into_shape());
        }
        // Faces of nothing but invalid edges, which are no pieces, make the solids more complete.
        for f_sp in the_mf_to_check_int.iter() {
            if m_fence.add(f_sp) {
                ls.push(f_sp.clone());
            }
        }
        let mut mv = MakerVolume::as_occt();
        mv.builder.set_arguments(ls);
        mv.set_intersect(true);
        mv.perform();
        if mv.builder.has_errors() {
            return Ok(());
        }
        self.shapes_connections(&dmf_im_f, &mv.builder)?;

        let sols = mv.builder.shape().clone();
        let mut dmfs = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&sols, ShapeEnum::Face, ShapeEnum::Solid, &mut dmfs);
        if dmfs.is_empty() {
            return Ok(());
        }
        let mut mf_to_rem = MapOfShape::new();
        // The solids tell inside from outside only when they have all faces.
        if mv.builder.has_deleted() {
            let mut me_holes = IndexedMapOfShape::new();
            top_exp::map_shapes(the_f_holes, ShapeEnum::Edge, &mut me_holes);
            let mut me_sols = IndexedMapOfShape::new();
            top_exp::map_shapes(&sols, ShapeEnum::Edge, &mut me_sols);
            for (f, lf_im) in self.of_images.iter() {
                if lf_im.is_empty() {
                    continue;
                }
                // Of an invalid face it is enough when it touches the solids.
                let invalid = self.invalid_faces.contains(f);
                let mut connected = false;
                let mut face_kept = false;
                for f_im in lf_im {
                    if !mv.builder.is_deleted(f_im) {
                        face_kept = true;
                        continue;
                    }
                    for e in Explorer::find(f_im, ShapeEnum::Edge) {
                        if me_holes.contains(&e) {
                            face_kept = true;
                            mf_to_rem.add(f_im);
                            break;
                        }
                        if !face_kept && invalid && !connected {
                            connected = me_sols.contains(&e);
                        }
                    }
                }
                if !face_kept && !connected {
                    return Ok(());
                }
            }
        }
        let mut me_boundary = IndexedMapOfShape::new();
        for (f_im, l_sol) in dmfs.iter() {
            if l_sol.len() > 1 {
                mf_to_rem.add(f_im);
            } else if f_im.orientation() != Orientation::Internal {
                top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut me_boundary);
            }
        }
        // The pieces of invalid faces are invalid.
        let mv_ims = mv.builder.images();
        for i in 1..=mf_inv.extent() {
            let f_inv = mf_inv.find_key(i).clone();
            take_modified(&f_inv, mv_ims, &mut mf_inv)?;
        }
        for f in the_inverted_faces {
            take_modified(f, mv_ims, &mut mf_inv)?;
        }
        // An invalid face in a hole is really invalid only when its normal has turned. Else it can go.
        for f_inv in the_mf_inv_in_hole.iter() {
            let modified = mv.builder.modified(f_inv);
            let lf_inv_im = if modified.is_empty() { std::slice::from_ref(f_inv) } else { modified };
            let Some(f_offset) = dmf_im_f.seek(f_inv) else {
                continue;
            };
            for f_inv_im in lf_inv_im {
                let Some([f_sol]) = dmfs.seek(f_inv_im).map(Vec::as_slice) else {
                    continue;
                };
                let Some(fx) = find_shape(f_inv_im, f_sol, None) else {
                    continue;
                };
                if check_planes_normals(&topods::face(&fx)?, &topods::face(f_offset)?, 1.0e-8)? {
                    mf_to_rem.add(f_inv_im);
                }
            }
        }

        let solids = Builder.make_compound();
        let mut mf_keep = MapOfShape::new();
        for sol in Explorer::find(&sols, ShapeEnum::Solid) {
            let mut all_inv = true;
            let mut all_removed = true;
            for fs in Explorer::find(&sol, ShapeEnum::Face) {
                if fs.orientation() == Orientation::Internal {
                    mf_to_rem.add(&fs);
                    continue;
                }
                if mf_to_rem.contains(&fs) {
                    continue;
                }
                all_removed = false;
                all_inv &= mf_inv.contains(&fs);
            }
            if all_inv && !all_removed {
                // The faces go, but those that were to go anyway stay.
                for fs in Explorer::find(&sol, ShapeEnum::Face) {
                    if mf_to_rem.contains(&fs) {
                        if !mf_keep.add(&fs) {
                            mf_keep.remove(&fs);
                        }
                    } else {
                        mf_to_rem.add(&fs);
                    }
                }
            } else {
                Builder.add(&solids, &sol)?;
                self.solids = solids.as_shape().clone();
            }
        }
        for f in mf_keep.iter() {
            mf_to_rem.remove(f);
        }
        self.remove_hanging_parts(&mv, &dmf_im_f, &mf_inv, &mut mf_to_rem)?;
        self.remove_valid_splits(&mf_to_rem, &mv.builder, the_me_removed);
        self.remove_invalid_splits(&mf_to_rem, &mv.builder, the_me_removed);
        self.inside_edges.clear();
        for e in the_me_removed.iter() {
            if !me_boundary.contains(e) {
                self.inside_edges.add(e);
            }
        }
        // The pairs to intersect follow from what was cut and removed here.
        if !mf_to_rem.is_empty() {
            build_intersection_pairs(
                &self.of_images,
                &self.invalid_faces,
                &mv.builder,
                &mf_to_rem,
                &dmf_im_f,
                &mut self.intersection_pairs,
            )?;
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::ShapesConnections`: from the intersections that the boolean has found: which faces
    /// cross invalid edges, and so have to be intersected when the faces are rebuilt.
    pub fn shapes_connections(&mut self, the_dmf_or: &DataMapOfShapeShape, the_builder: &BopBuilder) -> Result<()> {
        // From an invalid edge to all invalid edges that it is connected to.
        let ce_inv = Builder.make_compound();
        for e in self.invalid_edges.iter() {
            Builder.add(&ce_inv, e)?;
        }
        let mut ecb_map = DataMapOfShapeShape::new();
        for cb in &make_connexity_blocks(&ce_inv, ShapeEnum::Vertex, ShapeEnum::Edge) {
            for e in topods::Iterator::of(cb) {
                ecb_map.bind(&e, cb.clone());
            }
        }
        // From the pieces of invalid edges to these.
        let mut dme_or = DataMapOfShapeListOfShape::new();
        for e_inv in self.invalid_edges.iter() {
            let le_im = the_builder.modified(e_inv);
            if le_im.is_empty() {
                dme_or.bound(e_inv, Vec::new()).push(e_inv.clone());
                continue;
            }
            for e_im in le_im {
                add_to_list_of(e_im, e_inv, &mut dme_or);
            }
        }
        let ds = the_builder.ds().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces::ShapesConnections"))?;
        for ff in ds.interf_ff() {
            let curves = ff.curves();
            if curves.is_empty() {
                continue;
            }
            let f_im = [ds.shape(ff.index1()), ds.shape(ff.index2())];
            let (Some(f1), Some(f2)) = (the_dmf_or.seek(f_im[0]), the_dmf_or.seek(f_im[1])) else {
                continue;
            };
            if f1.is_same(f2) {
                continue;
            }
            let f = [f1, f2];
            let inv = [self.invalid_faces.contains(f1), self.invalid_faces.contains(f2)];
            if !inv[0] && !inv[1] {
                continue;
            }
            // Are there edges of intersection?
            let mut me_int = MapOfShape::new();
            for pb in curves.iter().flat_map(|nc| nc.pave_blocks()) {
                let (has_edge, n_e_int) = pb.borrow().has_edge_out();
                if has_edge {
                    me_int.add(ds.shape(n_e_int));
                }
            }
            if me_int.is_empty() {
                continue;
            }
            // Pieces of the invalid face that have an invalid edge and an edge of intersection.
            for i in 0..2 {
                if !inv[i] {
                    continue;
                }
                let f_op = f[1 - i];
                let mut found = false;
                let modified = the_builder.modified(f_im[i]);
                let lf_im = if modified.is_empty() { std::slice::from_ref(f_im[i]) } else { modified };
                for f_im_im in lf_im {
                    let mut has_inv = false;
                    let mut has_int = false;
                    for e in Explorer::find(f_im_im, ShapeEnum::Edge) {
                        if !has_inv {
                            has_inv = dme_or.is_bound(&e);
                        }
                        if !has_int {
                            has_int = me_int.contains(&e);
                        }
                        if has_inv && has_int {
                            break;
                        }
                    }
                    if !has_int || !has_inv {
                        continue;
                    }
                    found = true;
                    // The other face goes to all invalid edges of the piece.
                    for e in Explorer::find(f_im_im, ShapeEnum::Edge) {
                        for e_or in dme_or.seek(&e).into_iter().flatten() {
                            append_to_list(self.ss_interfs.bound_or_default(e_or), f_op);
                        }
                    }
                }
                if found {
                    append_to_list(self.ss_interfs.bound_or_default(f[i]), f_op);
                }
            }
            // The same when one of the faces is valid but marked as invalid.
            for i in 0..2 {
                let f_art = f[i];
                let f_opposite = f[1 - i];
                if !self.art_invalid_faces.is_bound(f_art) {
                    continue;
                }
                if self.invalid_faces.contains(f_opposite) && !self.art_invalid_faces.is_bound(f_opposite) {
                    continue;
                }
                // The invalid edges of the other face and those connected to them do not count.
                let mut me_avoid = IndexedMapOfShape::new();
                if let Some(fe_inv) = self.art_invalid_faces.seek(f_opposite) {
                    for e in fe_inv.iter() {
                        if let Some(cb) = ecb_map.seek(e) {
                            top_exp::map_shapes(cb, ShapeEnum::Edge, &mut me_avoid);
                        }
                    }
                } else if let Some(lf_im) = self.of_images.seek(f_opposite) {
                    for x in lf_im {
                        for e in Explorer::find(x, ShapeEnum::Edge) {
                            if let Some(cb) = ecb_map.seek(&e) {
                                top_exp::map_shapes(cb, ShapeEnum::Edge, &mut me_avoid);
                            }
                        }
                    }
                }
                let f_art_im = f_im[i];
                let f_opposite_im = f_im[1 - i];
                let n_f_op = ds.index(f_opposite_im);
                for e in Explorer::find(f_art_im, ShapeEnum::Edge) {
                    if !self.invalid_edges.contains(&e) || self.inverted_edges.contains(&e) || me_avoid.contains(&e) {
                        continue;
                    }
                    let n_e = ds.index(&e);
                    if n_e < 0 {
                        continue;
                    }
                    if !ds.has_interf(n_e, n_f_op) {
                        continue;
                    }
                    let lv: Vec<&Shape> = ds
                        .interf_ef()
                        .iter()
                        .filter(|ef| {
                            ef.contains(n_e) && ef.contains(n_f_op) && ef.common_part().shape_type() == ShapeEnum::Vertex
                        })
                        .map(|ef| ds.shape(ef.index_new()))
                        .collect();
                    if lv.is_empty() {
                        continue;
                    }
                    // An edge of the other face must cross this face too.
                    let n_f_art = ds.index(f_art_im);
                    if !Explorer::find(f_opposite_im, ShapeEnum::Edge).any(|e_op| ds.has_interf(ds.index(&e_op), n_f_art))
                    {
                        continue;
                    }
                    add_to_list_of(f_art, f_opposite, &mut self.ss_interfs_art);
                    // The vertices where the edge crosses the face trim the new edge later.
                    add_to_list_of(&e, f_opposite, &mut self.ss_interfs_art);
                    for v in lv {
                        add_to_list_of(&e, v, &mut self.ss_interfs_art);
                    }
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveHangingParts`: finds blocks of invalid faces outside the solids that have no
    /// connection to invalid parts of them, or that come from one offset face.
    pub fn remove_hanging_parts(
        &mut self,
        the_mv: &MakerVolume,
        the_dmf_im_f: &DataMapOfShapeShape,
        the_mf_inv: &IndexedMapOfShape,
        the_mf_to_rem: &mut MapOfShape,
    ) -> Result<()> {
        // All faces that are not in the solids.
        let mut mfs = IndexedMapOfShape::new();
        top_exp::map_shapes(the_mv.builder.shape(), ShapeEnum::Face, &mut mfs);
        let mut cf_hangs = Builder.make_compound().into_shape();
        let mv_ims = the_mv.builder.images();
        for arg in the_mv.builder.arguments() {
            for f in Explorer::find(arg, ShapeEnum::Face) {
                take_modified_once(&f, mv_ims, &mut cf_hangs, &mut mfs)?;
            }
        }
        let lcb_hangs = make_connexity_blocks(&cf_hangs, ShapeEnum::Edge, ShapeEnum::Face);
        if lcb_hangs.is_empty() {
            return Ok(());
        }
        let mut dmef = IndexedDataMapOfShapeListOfShape::new();
        let mut dmve = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_mv.builder.shape(), ShapeEnum::Edge, ShapeEnum::Face, &mut dmef);
        top_exp::map_shapes_and_ancestors(the_mv.builder.shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve);
        let mut me_inv = MapOfShape::new();
        for e in self.invalid_edges.iter() {
            take_modified(e, mv_ims, &mut me_inv)?;
        }
        let mut me_inverted = MapOfShape::new();
        for e in self.inverted_edges.iter() {
            take_modified(e, mv_ims, &mut me_inverted)?;
        }
        let mv_ors = the_mv.builder.origins();
        let mut blocks_to_remove: Vec<&Shape> = Vec::new();
        for cbh in &lcb_hangs {
            // A block with inverted edges goes.
            if Explorer::find(cbh, ShapeEnum::Edge).any(|e| !dmef.contains(&e) && me_inverted.contains(&e)) {
                blocks_to_remove.push(cbh);
                continue;
            }
            let mut has_invalid_face = false;
            let mut is_connected = false;
            let mut block_me = IndexedMapOfShape::new();
            top_exp::map_shapes(cbh, ShapeEnum::Edge, &mut block_me);
            // The offset faces that the block comes from.
            let mut m_offset_f = MapOfShape::new();
            for f in Explorer::find(cbh, ShapeEnum::Face) {
                if !has_invalid_face {
                    has_invalid_face = the_mf_inv.contains(&f);
                }
                if !is_connected {
                    is_connected = Explorer::find(&f, ShapeEnum::Edge)
                        .any(|e| dmef.seek(&e).into_iter().flatten().any(|x| the_mf_inv.contains(x)));
                }
                if !is_connected {
                    is_connected = Explorer::find(&f, ShapeEnum::Vertex).any(|v| {
                        dmve.seek(&v).into_iter().flatten().any(|e| !block_me.contains(e) && me_inv.contains(e))
                    });
                }
                for f_or in mv_ors.seek_images(&f).map_or(std::slice::from_ref(&f), Vec::as_slice) {
                    if let Some(f_offset) = the_dmf_im_f.seek(f_or) {
                        m_offset_f.add(f_offset);
                    }
                }
            }
            if has_invalid_face && (!is_connected || m_offset_f.extent() == 1) {
                blocks_to_remove.push(cbh);
            }
        }
        for cbh in blocks_to_remove {
            for f in Explorer::find(cbh, ShapeEnum::Face) {
                the_mf_to_rem.add(&f);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveValidSplits`: takes the given pieces, and those of which all parts are among
    /// them, out of the images. Their edges go into `the_me_removed`.
    pub fn remove_valid_splits(
        &mut self,
        the_sp_rem: &MapOfShape,
        the_gf: &BopBuilder,
        the_me_removed: &mut IndexedMapOfShape,
    ) {
        for i in 1..=self.of_images.extent() {
            self.of_images.change_from_index(i).retain(|s_im| {
                if the_sp_rem.contains(s_im) {
                    top_exp::map_shapes(s_im, ShapeEnum::Edge, the_me_removed);
                    return false;
                }
                let ls_im_im = the_gf.modified(s_im);
                if !ls_im_im.is_empty() {
                    let mut all_rem = true;
                    for s_im_im in ls_im_im {
                        if the_sp_rem.contains(s_im_im) {
                            top_exp::map_shapes(s_im_im, ShapeEnum::Edge, the_me_removed);
                        } else {
                            all_rem = false;
                        }
                    }
                    if all_rem {
                        top_exp::map_shapes(s_im, ShapeEnum::Edge, the_me_removed);
                        return false;
                    }
                }
                true
            });
        }
    }

    /// `BRepOffset_BuildOffsetFaces::RemoveInvalidSplits`: the same for the invalid faces. An invalid piece goes also
    /// when all its invalid edges are on parts that are removed.
    pub fn remove_invalid_splits(
        &mut self,
        the_sp_rem: &MapOfShape,
        the_gf: &BopBuilder,
        the_me_removed: &mut IndexedMapOfShape,
    ) {
        for i in 1..=self.invalid_faces.extent() {
            let art = self.art_invalid_faces.is_bound(self.invalid_faces.find_key(i));
            let invalid_edges = &self.invalid_edges;
            self.invalid_faces.change_from_index(i).retain(|s_im| {
                if the_sp_rem.contains(s_im) {
                    top_exp::map_shapes(s_im, ShapeEnum::Edge, the_me_removed);
                    return false;
                }
                let ls_im_im = the_gf.modified(s_im);
                if ls_im_im.is_empty() {
                    return true;
                }
                let mut all_rem = true;
                let mut me_removed = IndexedMapOfShape::new();
                for s_im_im in ls_im_im {
                    if the_sp_rem.contains(s_im_im) {
                        top_exp::map_shapes(s_im_im, ShapeEnum::Edge, &mut me_removed);
                    } else {
                        all_rem = false;
                    }
                }
                if all_rem {
                    return false;
                }
                if art {
                    return true;
                }
                if Explorer::find(s_im, ShapeEnum::Edge).any(|e| invalid_edges.contains(&e) && !me_removed.contains(&e))
                {
                    return true;
                }
                top_exp::map_shapes(s_im, ShapeEnum::Edge, the_me_removed);
                false
            });
        }
    }

    /// `BRepOffset_BuildOffsetFaces::FilterEdgesImages`: keeps the images of edges that are in the shape. An edge whose
    /// images are all gone stays in the map, so that it is not used for building pieces.
    pub fn filter_edges_images(&mut self, the_s: &Shape) -> Result<()> {
        let mut me = IndexedMapOfShape::new();
        top_exp::map_shapes(the_s, ShapeEnum::Edge, &mut me);
        self.oe_origins.clear();
        for e in self.oe_images.keys().to_vec() {
            let le_im = self.oe_images.change_find(&e)?;
            le_im.retain(|e_im| me.contains(e_im));
            for e_im in le_im.iter() {
                append_to_list(self.oe_origins.bound_or_default(e_im), &e);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FilterInvalidFaces`: a face whose images are all valid and have no free edges is
    /// valid. C++ gets the member `inside_edges` for `theMERemoved` when edges were removed, else the empty map;
    /// `use_inside_edges` tells which.
    pub fn filter_invalid_faces(
        &mut self,
        the_dmef: &IndexedDataMapOfShapeListOfShape,
        use_inside_edges: bool,
    ) -> Result<()> {
        let empty_map = IndexedMapOfShape::new();
        let me_removed = if use_inside_edges { &self.inside_edges } else { &empty_map };
        let mut really_inv_faces = IndexedDataMapOfShapeListOfShape::new();
        // The faces round each edge of all pieces, invalid and valid.
        let mut dmef_all = IndexedDataMapOfShapeListOfShape::new();
        for (f, lf_inv) in self.invalid_faces.iter() {
            if self.art_invalid_faces.is_bound(f) {
                if lf_inv.is_empty() {
                    self.art_invalid_faces.unbind(f);
                } else {
                    really_inv_faces.add(f, lf_inv.clone());
                }
                continue;
            }
            if lf_inv.is_empty() {
                continue;
            }
            let lf_im =
                self.of_images.change_seek(f).ok_or(Error::NoSuchObject("BRepOffset_BuildOffsetFaces: images"))?;
            let mut invalid = lf_im.is_empty();
            if !invalid {
                // Is an invalid piece among the images?
                invalid = lf_inv.iter().any(|f_inv| lf_im.iter().any(|f_im| f_inv.is_same(f_im)));
            }
            if !invalid {
                // Are there free edges?
                invalid = lf_im.iter().chain(lf_inv).any(|f_im| {
                    Explorer::find(f_im, ShapeEnum::Edge)
                        .any(|e| !me_removed.contains(&e) && the_dmef.seek(&e).is_some_and(|l| l.len() == 1))
                });
            }
            if invalid {
                if dmef_all.is_empty() {
                    dmef_all = the_dmef.clone();
                    for f_inv in self.invalid_faces.values().iter().flatten() {
                        top_exp::map_shapes_and_ancestors(f_inv, ShapeEnum::Edge, ShapeEnum::Face, &mut dmef_all);
                    }
                }
                let mut local_splits = MapOfShape::new();
                for x in lf_im.iter().chain(lf_inv) {
                    local_splits.add(x);
                }
                // Do all invalid edges lie inside, away from other faces?
                invalid = false;
                'faces: for f_im in lf_inv {
                    for e in Explorer::find(f_im, ShapeEnum::Edge) {
                        if self.invalid_edges.contains(&e)
                            && !me_removed.contains(&e)
                            && find_list(&dmef_all, &e)?.iter().any(|x| !local_splits.contains(x))
                        {
                            invalid = true;
                            break 'faces;
                        }
                    }
                }
                if !invalid {
                    for f_inv in lf_inv {
                        append_to_list(lf_im, f_inv);
                    }
                }
            }
            if invalid {
                really_inv_faces.add(f, lf_inv.clone());
            }
        }
        self.invalid_faces = really_inv_faces;
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::CheckEdgesCreatedByVertex`: edges of invalid faces that nobody has judged and that
    /// come from vertices only are invalid.
    pub fn check_edges_created_by_vertex(&mut self) -> Result<()> {
        for (f, lf_im) in self.invalid_faces.iter() {
            if self.art_invalid_faces.is_bound(f) {
                continue;
            }
            for f_im in lf_im {
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    if self.invalid_edges.contains(&e) || self.valid_edges.contains(&e) {
                        continue;
                    }
                    let Some(le_or) = self.edges_origins.as_ref().and_then(|m| m.seek(&e)) else {
                        continue;
                    };
                    if le_or.iter().all(|s| s.shape_type() == ShapeEnum::Vertex) {
                        self.invalid_edges.add(&e);
                    }
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FilterInvalidEdges`: keeps the invalid edges that are in invalid faces.
    /// `the_me_use_in_rebuild` gets those that can be used all the same. C++ gets the member `inside_edges` for
    /// `theMEInside` when edges were removed, else `the_me_removed`, which is empty then.
    pub fn filter_invalid_edges(
        &mut self,
        the_dmfmie: &DataMapOfShapeIndexedMapOfShape,
        the_me_removed: &IndexedMapOfShape,
        the_me_use_in_rebuild: &mut MapOfShape,
    ) -> Result<()> {
        let me_inside = if the_me_removed.is_empty() { the_me_removed } else { &self.inside_edges };
        let ce_inv = Builder.make_compound();
        let mut me_inv = IndexedMapOfShape::new();
        for f_im in self.invalid_faces.values().iter().flatten() {
            top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut me_inv);
            for e in Explorer::find(f_im, ShapeEnum::Edge) {
                if self.invalid_edges.contains(&e) {
                    Builder.add(&ce_inv, &e)?;
                }
            }
        }
        // Blocks of edges that are all removed are left out.
        let mut me_inv_to_avoid = IndexedMapOfShape::new();
        for cbe in &make_connexity_blocks(&ce_inv, ShapeEnum::Vertex, ShapeEnum::Edge) {
            if Explorer::find(cbe, ShapeEnum::Edge).all(|e| the_me_removed.contains(&e)) {
                top_exp::map_shapes(cbe, ShapeEnum::Edge, &mut me_inv_to_avoid);
            }
        }
        let mut really_inv_edges = IndexedMapOfShape::new();
        for (f, lf_inv) in self.invalid_faces.iter() {
            if self.art_invalid_faces.is_bound(f) {
                for e in the_dmfmie.seek(f).into_iter().flat_map(|m| m.iter()) {
                    if me_inv.contains(e) && !me_inv_to_avoid.contains(e) {
                        really_inv_edges.add(e);
                    }
                }
            } else {
                for f_im in lf_inv {
                    for e in Explorer::find(f_im, ShapeEnum::Edge) {
                        if self.invalid_edges.contains(&e) && !me_inv_to_avoid.contains(&e) {
                            really_inv_edges.add(&e);
                        }
                    }
                }
            }
        }
        self.invalid_edges = really_inv_edges;
        // An invalid edge can be used when it lies inside and no invalid edge of the same origin lies outside.
        for e in self.invalid_edges.iter() {
            if !me_inside.contains(e) || !self.valid_edges.contains(e) {
                continue;
            }
            let Some(e_origins) = self.oe_origins.seek(e) else {
                continue;
            };
            let has_inv_outside = e_origins.iter().any(|e_or| {
                self.oe_images
                    .seek(e_or)
                    .into_iter()
                    .flatten()
                    .any(|e_im| self.invalid_edges.contains(e_im) && !me_inside.contains(e_im))
            });
            if !has_inv_outside {
                the_me_use_in_rebuild.add(e);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesToRebuild`: the invalid faces, and those that touch them.
    pub fn find_faces_to_rebuild(&mut self) -> Result<()> {
        if self.of_images.is_empty() {
            return Ok(());
        }
        let mut me_reb = MapOfShape::new();
        let mut mf_reb = MapOfShape::new();
        // The vertices of invalid edges of each invalid face.
        let mut dmflv: DataMapOfShape<MapOfShape> = DataMapOfShape::new();
        for (f, lf_im) in self.invalid_faces.iter() {
            let mut mv_avoid = MapOfShape::new();
            for f_im in lf_im {
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    me_reb.add(&e);
                    if self.invalid_edges.contains(&e) {
                        for v in Explorer::find(&e, ShapeEnum::Vertex) {
                            if mv_avoid.add(&v) {
                                me_reb.add(&v);
                            }
                        }
                    }
                }
            }
            if !mv_avoid.is_empty() {
                dmflv.bind(f, mv_avoid);
            }
            let interfs = if self.art_invalid_faces.is_bound(f) { &self.ss_interfs_art } else { &self.ss_interfs };
            for fe in interfs.seek(f).into_iter().flatten() {
                mf_reb.add(fe);
            }
        }
        for (f, lf_im) in self.of_images.iter() {
            let mv_avoid = dmflv.seek(f);
            let mut rebuild = mf_reb.contains(f);
            let mut le_valid: Vec<Shape> = Vec::new();
            let mut m_fence = MapOfShape::new();
            for f_im in lf_im {
                for e_im in Explorer::find(f_im, ShapeEnum::Edge) {
                    if !self.invalid_edges.contains(&e_im) && m_fence.add(&e_im) {
                        le_valid.push(e_im.clone());
                    }
                    if !rebuild {
                        rebuild = me_reb.contains(&e_im);
                    }
                    if !rebuild {
                        rebuild = Explorer::find(&e_im, ShapeEnum::Vertex)
                            .any(|v| !mv_avoid.is_some_and(|m| m.contains(&v)) && me_reb.contains(&v));
                    }
                }
            }
            if !rebuild {
                rebuild = !lf_im.is_empty() && self.invalid_faces.contains(f);
                if rebuild {
                    self.f_self_reb_avoid.add(f);
                }
            }
            if rebuild {
                self.faces_to_rebuild.add(f, le_valid);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectFaces`: intersects the faces round each block of invalid edges anew.
    pub fn intersect_faces(&mut self, the_verts_to_avoid: &mut MapOfShape) -> Result<()> {
        if self.faces_to_rebuild.is_empty() {
            return Ok(());
        }
        // The vertices of all invalid edges, and of those that are valid nowhere.
        let mut mv_inv = MapOfShape::new();
        let mut mv_inv_all = MapOfShape::new();
        for e_inv in self.invalid_edges.iter() {
            let is_valid = self.valid_edges.contains(e_inv);
            for v in Explorer::find(e_inv, ShapeEnum::Vertex) {
                mv_inv_all.add(&v);
                if !is_valid {
                    mv_inv.add(&v);
                }
            }
        }
        let look_vert_to_avoid = !mv_inv.is_empty();
        let mut dmsf = DataMapOfShapeListOfShape::new();
        let mut m_done = DataMapOfShapeListOfShape::new();
        let mut me_inf_e_trim = DataMapOfShapeListOfShape::new();
        let mut dmve_full = DataMapOfShapeListOfShape::new();
        // The new edges of each face to be rebuilt.
        let mut fle = IndexedDataMapOfShapeListOfShape::new();
        let mut dmef_inv = IndexedDataMapOfShapeListOfShape::new();
        self.prepare_faces_for_intersection(
            look_vert_to_avoid,
            &mut fle,
            &mut m_done,
            &mut dmsf,
            &mut me_inf_e_trim,
            &mut dmve_full,
            &mut dmef_inv,
        )?;
        // New edges are not cut at vertices of invalid edges that two invalid faces share, when all edges there are
        // invalid.
        let mut mvr_inv = the_verts_to_avoid.clone();
        self.find_vertices_to_avoid(&dmef_inv, &dmve_full, &mut mvr_inv)?;

        // Only faces at the same invalid face that touch its invalid edges are intersected. For a valid face marked as
        // invalid also those at edges next to the invalid ones count, which are looked for here.
        let mut dmf_im_f = DataMapOfShapeShape::new();
        let cf_art = Builder.make_compound();
        for f in self.art_invalid_faces.keys() {
            for f_inv in find_list(&self.invalid_faces, f)? {
                Builder.add(&cf_art, f_inv)?;
                dmf_im_f.bind(f_inv, f.clone());
            }
        }
        let mut me_alone = MapOfShape::new();
        let mut me_inv_on_art = MapOfShape::new();
        for cb in &make_connexity_blocks(&cf_art, ShapeEnum::Vertex, ShapeEnum::Face) {
            let mut mf_art = MapOfShape::new();
            for f in Explorer::find(cb, ShapeEnum::Face) {
                mf_art.add(dmf_im_f.find(&f)?);
            }
            let is_alone = mf_art.extent() == 1;
            let mut mve_inv = MapOfShape::new();
            let mut m_fence = MapOfShape::new();
            // Edges of the same origin as invalid ones.
            let mut me_avoid = MapOfShape::new();
            let mut dmve_val = IndexedDataMapOfShapeListOfShape::new();
            for e in Explorer::find(cb, ShapeEnum::Edge) {
                if self.invalid_edges.contains(&e) {
                    me_inv_on_art.add(&e);
                    for v in topods::Iterator::of(&e) {
                        mve_inv.add(&v);
                    }
                    if is_alone {
                        for e_or in self.oe_origins.seek(&e).into_iter().flatten() {
                            for e_im in self.oe_images.find(e_or)? {
                                me_avoid.add(e_im);
                            }
                        }
                    }
                    continue;
                }
                if m_fence.add(&e) {
                    top_exp::map_shapes_and_ancestors(&e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve_val);
                }
            }
            // Edges with a free end.
            for (v, lev) in dmve_val.iter() {
                if !mve_inv.contains(v) {
                    continue;
                }
                let [e] = lev.as_slice() else {
                    continue;
                };
                if me_avoid.contains(e) {
                    continue;
                }
                me_alone.add(e);
                // An edge that brings no face for the intersection is a piece of a longer one: its neighbours count.
                if dmsf.find(e)?.len() > 1 {
                    continue;
                }
                let mut has_faces = false;
                for ve in topods::Iterator::of(e) {
                    if dmsf.find(&ve)?.len() > 2 {
                        has_faces = true;
                        break;
                    }
                }
                if has_faces {
                    continue;
                }
                for e_or in self.oe_origins.seek(e).into_iter().flatten() {
                    for e_im in self.oe_images.find(e_or)? {
                        if m_fence.contains(e_im) {
                            me_alone.add(e_im);
                        }
                    }
                }
            }
        }
        // All that is invalid in all faces, so that common edges are not used again.
        let mut m_all_invs = MapOfShape::new();
        for f_im in self.invalid_faces.values().iter().flatten() {
            for e in Explorer::find(f_im, ShapeEnum::Edge) {
                if self.invalid_edges.contains(&e) || me_alone.contains(&e) {
                    m_all_invs.add(&e);
                    for v in topods::Iterator::of(&e) {
                        m_all_invs.add(&v);
                    }
                }
            }
        }

        // The ends of the unbounded edges.
        let mut mv_bounds = MapOfShape::new();
        let mut me_check_ext = MapOfShape::new();
        // From an unbounded edge to its trimmed parts.
        let mut dmee_trim = DataMapOfShapeListOfShape::new();
        // The pieces of the new edges.
        let mut e_images = DataMapOfShapeListOfShape::new();
        // From an invalid edge to the edges that are intersected for it.
        let mut dmoen_edges = IndexedDataMapOfShapeListOfShape::new();
        for k in 1..=self.invalid_faces.extent() {
            let f_inv = self.invalid_faces.find_key(k).clone();
            let lf_inv = self.invalid_faces.find_from_index(k).clone();
            let self_reb_avoid = self.f_self_reb_avoid.contains(&f_inv);
            let lcb = if lf_inv.len() > 1 {
                let cf_inv = Builder.make_compound();
                for f_im in &lf_inv {
                    Builder.add(&cf_inv, f_im)?;
                }
                make_connexity_blocks(&cf_inv, ShapeEnum::Edge, ShapeEnum::Face)
            } else {
                lf_inv.clone()
            };
            let artificial = self.art_invalid_faces.is_bound(&f_inv);
            let mf_inter = self.intersection_pairs.seek(&f_inv).cloned();
            for cb_inv in &lcb {
                let mut me_fence = MapOfShape::new();
                let cbe = Builder.make_compound();
                // Edges that were found inside, and their vertices.
                let mut inside_edges = MapOfShape::new();
                let mut inside_vertices = MapOfShape::new();
                for e in Explorer::find(cb_inv, ShapeEnum::Edge) {
                    if (self.invalid_edges.contains(&e) || (artificial && me_alone.contains(&e))) && me_fence.add(&e) {
                        Builder.add(&cbe, &e)?;
                        if !self.edges_to_avoid.contains(&e) && self.invalid_edges.contains(&e) {
                            inside_edges.add(&e);
                            for v in topods::Iterator::of(&e) {
                                inside_vertices.add(&v);
                            }
                        }
                    }
                }
                for cbe_loc in &make_connexity_blocks(&cbe, ShapeEnum::Vertex, ShapeEnum::Edge) {
                    // The edges and vertices of this block of invalid edges.
                    let mut me = IndexedMapOfShape::new();
                    top_exp::map_shapes(cbe_loc, ShapeEnum::Edge, &mut me);
                    // What the new edges are trimmed with.
                    let mut mecv = me.clone();
                    top_exp::map_shapes(cbe_loc, ShapeEnum::Vertex, &mut me);
                    let mut mf_int = IndexedMapOfShape::new();
                    let mut mf_int_ext = IndexedMapOfShape::new();
                    let mut lf_int: Vec<Shape> = Vec::new();
                    let mut mf_avoid = IndexedMapOfShape::new();
                    self.find_faces_for_intersection(
                        &f_inv,
                        &me,
                        &dmsf,
                        &mv_inv_all,
                        artificial,
                        &mut mf_avoid,
                        &mut mf_int,
                        &mut mf_int_ext,
                        &mut lf_int,
                    )?;
                    if mf_int.extent() < 3 {
                        continue;
                    }
                    let mut me_to_int = IndexedMapOfShape::new();
                    let nb = mf_int.extent();
                    for i in 1..=nb {
                        let fi = mf_int.find_key(i);
                        if self_reb_avoid && fi.is_same(&f_inv) {
                            continue;
                        }
                        let Some(lf_imi) = self.of_images.seek(fi).cloned() else {
                            continue;
                        };
                        if !fle.contains(fi) {
                            continue;
                        }
                        m_done.find(fi)?;
                        let inter_fi = mf_inter.as_ref().and_then(|m| m.seek(fi));
                        if mf_inter.is_some() && inter_fi.is_none() {
                            continue;
                        }
                        let mut mev_im = MapOfShape::new();
                        map_shapes(&lf_imi, ShapeEnum::Edge, &mut mev_im);
                        map_shapes(&lf_imi, ShapeEnum::Vertex, &mut mev_im);
                        let is_i_contains_e = has_intersection(&mev_im, &inside_edges);
                        let is_i_contains_v = has_intersection(&mev_im, &inside_vertices);
                        for j in i + 1..=nb {
                            let fj = mf_int.find_key(j);
                            if self_reb_avoid && fj.is_same(&f_inv) {
                                continue;
                            }
                            if inter_fi.is_some_and(|m| !m.contains(fj)) {
                                continue;
                            }
                            let Some(lf_imj) = self.of_images.seek(fj).cloned() else {
                                continue;
                            };
                            if !fle.contains(fj) {
                                continue;
                            }
                            mev_im.clear();
                            map_shapes(&lf_imj, ShapeEnum::Edge, &mut mev_im);
                            map_shapes(&lf_imj, ShapeEnum::Vertex, &mut mev_im);
                            let is_j_contains_e = has_intersection(&mev_im, &inside_edges);
                            let is_j_contains_v = has_intersection(&mev_im, &inside_vertices);
                            // When one face touches an inside edge the other has to touch it too, or they must share a
                            // vertex.
                            if (is_i_contains_e && !is_j_contains_v) || (is_j_contains_e && !is_i_contains_v) {
                                let mut lvc: Vec<Shape> = Vec::new();
                                find_common_parts(&lf_imi, &lf_imj, &mut lvc, ShapeEnum::Vertex);
                                if lvc.is_empty() {
                                    continue;
                                }
                            }
                            // Common edges are used, the faces are not intersected again.
                            let mut lec: Vec<Shape> = Vec::new();
                            find_common_parts(&lf_imi, &lf_imj, &mut lec, ShapeEnum::Edge);
                            if !lec.is_empty() {
                                let force_use = mf_int_ext.contains(fi) || mf_int_ext.contains(fj);
                                with_two_lists(&mut fle, fi, fj, |lf_ei, lf_ej| {
                                    self.process_common_edges(
                                        &lec,
                                        &me,
                                        &me_inf_e_trim,
                                        &m_all_invs,
                                        force_use,
                                        &mut mecv,
                                        &mut me_check_ext,
                                        &mut dmee_trim,
                                        lf_ei,
                                        lf_ej,
                                        &mut me_to_int,
                                    )
                                })?;
                                // Common vertices that are on no common edge trim the new edges.
                                let mut mv_on_ce = IndexedMapOfShape::new();
                                for e in &lec {
                                    top_exp::map_shapes(e, ShapeEnum::Vertex, &mut mv_on_ce);
                                }
                                let mut lev: Vec<Shape> = Vec::new();
                                find_common_parts(&lf_imi, &lf_imj, &mut lev, ShapeEnum::Vertex);
                                for v in &lev {
                                    if !mv_on_ce.contains(v) {
                                        mecv.add(v);
                                    }
                                }
                                continue;
                            }
                            if self.invalid_faces.contains(fi)
                                && self.invalid_faces.contains(fj)
                                && !self.art_invalid_faces.is_bound(fi)
                                && !self.art_invalid_faces.is_bound(fj)
                            {
                                continue;
                            }
                            if m_done.find(fi)?.iter().any(|f| f.is_same(fj)) {
                                // The edges of an earlier step get new origins.
                                with_two_lists(&mut fle, fi, fj, |lf_ei, lf_ej| {
                                    self.update_intersected_faces(
                                        &f_inv,
                                        fi,
                                        fj,
                                        &lf_inv,
                                        &lf_imi,
                                        &lf_imj,
                                        lf_ei,
                                        lf_ej,
                                        &mut me_to_int,
                                    )
                                })?;
                                continue;
                            }
                            if mf_avoid.contains(fi) || mf_avoid.contains(fj) {
                                continue;
                            }
                            m_done.change_find(fi)?.push(fj.clone());
                            m_done.change_find(fj)?.push(fi.clone());
                            with_two_lists(&mut fle, fi, fj, |lf_ei, lf_ej| {
                                self.intersect_pair_of_faces(
                                    &f_inv,
                                    fi,
                                    fj,
                                    &lf_inv,
                                    &lf_imi,
                                    &lf_imj,
                                    lf_ei,
                                    lf_ej,
                                    &mut mecv,
                                    &mut me_to_int,
                                )
                            })?;
                        }
                    }
                    self.intersect_and_trim_edges(
                        &mf_int,
                        &me_to_int,
                        &me,
                        &mecv,
                        &mv_inv,
                        &mvr_inv,
                        &me_check_ext,
                        artificial,
                        &mut mv_bounds,
                        &mut e_images,
                    )?;
                    for e_int in me_to_int.iter() {
                        for e in Explorer::find(cbe_loc, ShapeEnum::Edge) {
                            append_to_list(list_of(&mut dmoen_edges, &e), e_int);
                        }
                    }
                }
            }
        }
        self.update_valid_edges(
            &fle,
            &dmoen_edges,
            &mv_bounds,
            &me_inv_on_art,
            &mut me_check_ext,
            the_verts_to_avoid,
            &mut e_images,
            &mut dmee_trim,
        )
    }

    /// `BRepOffset_BuildOffsetFaces::PrepareFacesForIntersection`: fills the maps that `intersect_faces` works with.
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
        for f in self.faces_to_rebuild.keys() {
            the_fle.add(f, Vec::new());
            the_m_done.bind(f, Vec::new());
            for f_im in self.images_of(f)? {
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    // To the untrimmed face and edge.
                    append_to_list(the_dmsf.bound_or_default(&e), f);
                    append_to_list(the_me_inf_e_trim.bound_or_default(&self.inf_edge(&e)?), &e);
                    for v in Explorer::find(&e, ShapeEnum::Vertex) {
                        append_to_list(the_dmsf.bound_or_default(&v), f);
                        if the_look_vert_to_avoid {
                            append_to_list(the_dmve_full.bound_or_default(&v), &e);
                        }
                    }
                }
            }
            if the_look_vert_to_avoid {
                // The edges of invalid pieces.
                if self.art_invalid_faces.is_bound(f) {
                    continue;
                }
                for f_inv in self.invalid_faces.seek(f).into_iter().flatten() {
                    for e in Explorer::find(f_inv, ShapeEnum::Edge) {
                        append_to_list(list_of(the_dmef_inv, &e), f);
                    }
                }
            }
        }
        Ok(())
    }

    /// `myETrimEInf->Find`: the unbounded edge.
    fn inf_edge(&self, e: &Shape) -> Result<Shape> {
        let m = self.e_trim_e_inf.as_ref().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces: unbounded edges"))?;
        Ok(m.find(e)?.clone())
    }

    /// `BRepOffset_BuildOffsetFaces::FindVerticesToAvoid`: the ends of invalid edges that several invalid faces share,
    /// when all edges there are invalid or more than one is inverted.
    pub fn find_vertices_to_avoid(
        &mut self,
        the_dmef_inv: &IndexedDataMapOfShapeListOfShape,
        the_dmve_full: &DataMapOfShapeListOfShape,
        the_mvr_inv: &mut MapOfShape,
    ) -> Result<()> {
        let mut m_fence = MapOfShape::new();
        for (e, lf_inv) in the_dmef_inv.iter() {
            if lf_inv.len() == 1 {
                continue;
            }
            if !self.invalid_edges.contains(e) || self.valid_edges.contains(e) {
                continue;
            }
            if !m_fence.add(e) {
                continue;
            }
            // Vertices between two pieces of one edge do not count.
            let mut mve_edges = IndexedDataMapOfShapeListOfShape::new();
            match self.oe_origins.seek(e) {
                Some(le_or) => {
                    for e_or in le_or {
                        for e_im in self.oe_images.find(e_or)? {
                            m_fence.add(e_im);
                            top_exp::map_shapes_and_ancestors(e_im, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve_edges);
                        }
                    }
                }
                None => top_exp::map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve_edges),
            }
            for (v, l) in mve_edges.iter() {
                if l.len() != 1 {
                    continue;
                }
                if !m_fence.add(v) {
                    continue;
                }
                let Some(le) = the_dmve_full.seek(v) else {
                    the_mvr_inv.add(v);
                    continue;
                };
                let nb_e_inverted = le.iter().filter(|ev| self.inverted_edges.contains(ev)).count();
                if nb_e_inverted > 1 || le.iter().all(|ev| self.invalid_edges.contains(ev)) {
                    the_mvr_inv.add(v);
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FindFacesForIntersection`: the faces round a block of invalid edges.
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
        let mut m_shapes = IndexedMapOfShape::new();
        for s in the_me.iter() {
            let Some(lf) = the_dmsf.seek(s) else {
                continue;
            };
            // For a valid face marked as invalid the faces near the invalid edges are intersected.
            let avoid = the_art_case && s.shape_type() == ShapeEnum::Vertex && !the_mv_inv_all.contains(s);
            for f in lf {
                if the_mf_int.contains(f) {
                    continue;
                }
                if avoid && self.art_invalid_faces.is_bound(f) {
                    the_mf_avoid.add(f);
                }
                the_mf_int.add(f);
                let is_use = !f.is_same(the_f_inv);
                for f_im in self.images_of(f)? {
                    the_lf_im_int.push(f_im.clone());
                    if is_use {
                        top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut m_shapes);
                    }
                }
            }
        }
        // Faces that cross the invalid edges.
        let ss_interfs_map = if the_art_case { &self.ss_interfs_art } else { &self.ss_interfs };
        let Some(lf_inv) = ss_interfs_map.seek(the_f_inv) else {
            return Ok(());
        };
        let mut mf = MapOfShape::new();
        for f in lf_inv {
            mf.add(f);
        }
        // In each place there is to be one face only.
        let cf = Builder.make_compound();
        let mut mf_to_add = IndexedMapOfShape::new();
        let mut dmf_or = DataMapOfShapeShape::new();
        for s in the_me.iter() {
            for f in ss_interfs_map.seek(s).into_iter().flatten() {
                if the_mf_int.contains(f) || mf_to_add.contains(f) || !mf.contains(f) {
                    continue;
                }
                // Does it touch the faces that are there already?
                let lf_im = self.images_of(f)?;
                if !the_art_case
                    && !lf_im.iter().any(|f_im| Explorer::find(f_im, ShapeEnum::Edge).any(|e| m_shapes.contains(&e)))
                {
                    continue;
                }
                mf_to_add.add(f);
                for f_im in lf_im {
                    dmf_or.bind(f_im, f.clone());
                    Builder.add(&cf, f_im)?;
                }
            }
        }
        if mf_to_add.is_empty() {
            return Ok(());
        }
        let lcb = make_connexity_blocks(&cf, ShapeEnum::Edge, ShapeEnum::Face);
        if lcb.len() == 1 && mf_to_add.extent() > 1 {
            return Ok(());
        }
        for cb in &lcb {
            mf_to_add.clear();
            for f_im in Explorer::find(cb, ShapeEnum::Face) {
                mf_to_add.add(dmf_or.find(&f_im)?);
            }
            if let [f] = mf_to_add.keys() {
                the_mf_int.add(f);
                the_mf_int_ext.add(f);
                the_lf_im_int.extend_from_slice(self.images_of(f)?);
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::ProcessCommonEdges`: puts the unbounded edges of edges that two faces share already
    /// into the lists of both.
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
        // Valid edges that touch the invalid edges at hand.
        let mut lec: Vec<Shape> = Vec::new();
        for ec in the_lec {
            if self.invalid_edges.contains(ec) && !self.valid_edges.contains(ec) {
                continue;
            }
            if the_me.contains(ec) || topods::Iterator::of(ec).any(|v| the_me.contains(&v)) {
                lec.push(ec.clone());
            }
        }
        let use_only_inf = lec.is_empty();
        if use_only_inf {
            if the_force_use {
                lec = the_lec.to_vec();
            } else {
                // Only when no image of their origins touches anything invalid; one edge is enough then.
                for ec in the_lec {
                    for ecx in the_me_inf_e_trim.find(&self.inf_edge(ec)?)? {
                        if the_all_invs.contains(ecx) || self.invalid_edges.contains(ecx) {
                            return Ok(());
                        }
                        if topods::Iterator::of(ecx).any(|v| the_all_invs.contains(&v)) {
                            return Ok(());
                        }
                    }
                    if lec.is_empty() {
                        lec.push(ec.clone());
                    }
                }
            }
        }
        for ec in &lec {
            let e_int = self.inf_edge(ec)?;
            if !use_only_inf {
                // The vertices of all edges of the same origin trim it.
                for ecx in the_me_inf_e_trim.find(&e_int)? {
                    if self.oe_origins.seek(ecx).is_none_or(|l| l.len() == 1) {
                        top_exp::map_shapes(ecx, ShapeEnum::Vertex, the_mecv);
                    }
                }
                append_to_list(the_dmee_trim.bound_or_default(&e_int), ec);
            } else if !the_force_use {
                the_me_check_ext.add(&e_int);
            }
            append_to_list(the_lf_ei, &e_int);
            append_to_list(the_lf_ej, &e_int);
            the_me_to_int.add(&e_int);
        }
        Ok(())
    }

    /// The original edges for the edges of a pair of faces: those of the common edges with the invalid face.
    fn initial_origins(
        &self,
        the_f_inv: &Shape,
        the_fi: &Shape,
        the_fj: &Shape,
        the_lf_inv: &[Shape],
        the_lf_imi: &[Shape],
        the_lf_imj: &[Shape],
    ) -> Vec<Shape> {
        let mut le_to_find_origins: Vec<Shape> = Vec::new();
        if !the_fi.is_same(the_f_inv) {
            find_common_parts(the_lf_imi, the_lf_inv, &mut le_to_find_origins, ShapeEnum::Edge);
        }
        if !the_fj.is_same(the_f_inv) {
            find_common_parts(the_lf_imj, the_lf_inv, &mut le_to_find_origins, ShapeEnum::Edge);
        }
        let mut me_to_find_origins = IndexedMapOfShape::new();
        for ec in &le_to_find_origins {
            me_to_find_origins.add(ec);
        }
        let mut le_or_init: Vec<Shape> = Vec::new();
        if let Some(origins) = self.edges_origins.as_ref() {
            find_origins(the_lf_imi, the_lf_imj, &me_to_find_origins, origins, &mut le_or_init);
        }
        le_or_init
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateIntersectedFaces`: the edges that two faces have got in an earlier step count
    /// for this invalid face too, and get its origins.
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
        let mut mei = MapOfShape::new();
        for e in the_lf_ei {
            mei.add(e);
        }
        let le_or_init = self.initial_origins(the_f_inv, the_fi, the_fj, the_lf_inv, the_lf_imi, the_lf_imj);
        for e in the_lf_ej {
            if mei.contains(e) {
                the_me_to_int.add(e);
                if !le_or_init.is_empty() {
                    self.append_edge_origins(e, &le_or_init);
                }
            }
        }
        Ok(())
    }

    /// Adds to the origins of the edge in `myEdgesOrigins`.
    fn append_edge_origins(&mut self, e: &Shape, origins: &[Shape]) {
        let Some(m) = self.edges_origins.as_mut() else {
            return;
        };
        match m.change_seek(e) {
            Some(le_or) => origins.iter().for_each(|e_or| append_to_list(le_or, e_or)),
            None => {
                m.bind(e, origins.to_vec());
            }
        }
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
        let mut l_int1: Vec<Shape> = Vec::new();
        let mut l_int2: Vec<Shape> = Vec::new();
        inter_3d(
            &topods::face(the_fi)?,
            &topods::face(the_fj)?,
            &mut l_int1,
            &mut l_int2,
            State::Out,
            &Edge::default(),
            &Face::default(),
            &Face::default(),
        )?;
        if l_int1.is_empty() {
            return Ok(());
        }
        // Common vertices trim the new edges.
        let mut lcv: Vec<Shape> = Vec::new();
        find_common_parts(the_lf_imi, the_lf_imj, &mut lcv, ShapeEnum::Vertex);
        if lcv.len() > 1 {
            for cv in &lcv {
                the_mecv.add(cv);
            }
        }
        let le_or_init = self.initial_origins(the_f_inv, the_fi, the_fj, the_lf_inv, the_lf_imi, the_lf_imj);
        for e_int in &l_int1 {
            the_lf_ei.push(e_int.clone());
            the_lf_ej.push(e_int.clone());
            if !le_or_init.is_empty() {
                if let Some(m) = self.edges_origins.as_mut() {
                    m.bind(e_int, le_or_init.clone());
                }
            }
            the_me_to_int.add(e_int);
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectAndTrimEdges`: cuts the new edges at each other and at the vertices near
    /// the invalid edges. C++ gets a pointer to the member `ss_interfs_art`, or null when the face is not one of the
    /// valid ones marked as invalid; `use_ss_interfs_art` tells which. The argument `theDMEETrim` of C++ has no use.
    pub fn intersect_and_trim_edges(
        &mut self,
        the_mf_int: &IndexedMapOfShape,
        the_me_int: &IndexedMapOfShape,
        the_ms_inv: &IndexedMapOfShape,
        the_mve: &IndexedMapOfShape,
        the_verts_to_avoid: &MapOfShape,
        the_new_verts_to_avoid: &MapOfShape,
        the_me_check_ext: &MapOfShape,
        use_ss_interfs_art: bool,
        the_mv_bounds: &mut MapOfShape,
        the_e_images: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        if the_me_int.is_empty() {
            return Ok(());
        }
        let mut l_args: Vec<Shape> = Vec::new();
        let mut m_fence = MapOfShape::new();
        // Vertices of the pieces of the faces, from edges near the invalid ones.
        let mut dmve = IndexedDataMapOfShapeListOfShape::new();
        for f in the_mf_int.iter() {
            for e in find_list(&self.faces_to_rebuild, f)? {
                top_exp::map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve);
                for v1 in Explorer::find(e, ShapeEnum::Vertex) {
                    if !the_verts_to_avoid.contains(&v1) && the_mve.contains(&v1) && m_fence.add(&v1) {
                        l_args.push(v1);
                    }
                }
            }
        }
        for s in the_ms_inv.iter() {
            // An edge: the vertices where it crosses the faces.
            if use_ss_interfs_art {
                for x in self.ss_interfs_art.seek(s).into_iter().flatten() {
                    if x.shape_type() == ShapeEnum::Vertex {
                        l_args.push(x.clone());
                    }
                }
            }
            // A vertex: the ends of the edges there.
            for e in dmve.seek(s).into_iter().flatten() {
                for v1 in Explorer::find(e, ShapeEnum::Vertex) {
                    if !the_verts_to_avoid.contains(&v1) && m_fence.add(&v1) {
                        l_args.push(v1);
                    }
                }
            }
        }
        // The ends of the unbounded edges.
        let mut lv_bounds: Vec<Shape> = Vec::new();
        let mut le_int: Vec<&Shape> = Vec::new();
        // Common edges of faces that nothing invalid touches: they are cut on their own and cut nothing.
        let mut lce: Vec<Shape> = Vec::new();
        for e in the_me_int.iter() {
            if the_me_check_ext.contains(e) {
                lce.push(e.clone());
                continue;
            }
            le_int.push(e);
            l_args.push(e.clone());
            lv_bounds.extend(Explorer::find(e, ShapeEnum::Vertex));
        }
        let mut gf = BopBuilder::as_occt();
        gf.set_arguments(l_args);
        gf.perform();
        if gf.has_errors() {
            return Ok(());
        }
        for v in &lv_bounds {
            the_mv_bounds.add(gf.modified(v).first().unwrap_or(v));
        }
        let mut me_inv = MapOfShape::new();
        self.get_invalid_edges(the_new_verts_to_avoid, the_mv_bounds, &gf, &mut me_inv)?;
        // Pieces with vertices of invalid edges are left out.
        let ce_im = Builder.make_compound();
        for e in le_int {
            let le_im: Vec<Shape> = gf.modified(e).iter().filter(|e_im| !me_inv.contains(e_im)).cloned().collect();
            for e_im in &le_im {
                Builder.add(&ce_im, e_im)?;
            }
            if !le_im.is_empty() {
                the_e_images.bound_or_default(e).extend(le_im);
            }
        }
        if lce.is_empty() {
            return Ok(());
        }
        // The common edges, cut by the others.
        let mut gfce = BopBuilder::as_occt();
        gfce.set_arguments(lce.clone());
        gfce.add_argument(ce_im.into_shape());
        gfce.perform();
        if gfce.has_errors() {
            return Ok(());
        }
        let ds = gfce.ds().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces::IntersectAndTrimEdges"))?;
        for e in &lce {
            let le_im = gfce.modified(e);
            if le_im.is_empty() {
                continue;
            }
            // Not when it lies on one of the others.
            let coincides = ds.pave_blocks(ds.index(e)).iter().any(|pb| {
                ds.common_block(pb).is_some_and(|cb| {
                    cb.borrow()
                        .pave_blocks()
                        .iter()
                        .any(|pbc| !the_me_check_ext.contains(ds.shape(pbc.borrow().original_edge())))
                })
            });
            if coincides {
                continue;
            }
            the_e_images.bound_or_default(e).extend_from_slice(le_im);
            for v in topods::Iterator::of(e) {
                the_mv_bounds.add(gfce.modified(&v).first().unwrap_or(&v));
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::GetInvalidEdges`: the edges at new vertices that lie on the given ones.
    pub fn get_invalid_edges(
        &mut self,
        the_verts_to_avoid: &MapOfShape,
        the_mv_bounds: &MapOfShape,
        the_gf: &BopBuilder,
        the_me_inv: &mut MapOfShape,
    ) -> Result<()> {
        if the_verts_to_avoid.is_empty() {
            return Ok(());
        }
        let mut dmve = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_gf.shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve);
        let ds = the_gf.ds().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces::GetInvalidEdges"))?;
        for (s, lve) in dmve.iter() {
            let v = topods::vertex(s)?;
            if the_mv_bounds.contains(&v) {
                continue;
            }
            let nv = ds.index(&v);
            if nv >= 0 && !ds.is_new_shape(nv) {
                continue;
            }
            for v_inv in the_verts_to_avoid.iter() {
                if AlgoTools::compute_vv(&v, &topods::vertex(v_inv)?, precision::confusion()) == 0 {
                    for e in lve {
                        the_me_inv.add(e);
                    }
                    break;
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateValidEdges`: cuts the new edges at each other and at the edges of the pieces,
    /// leaves out what lies outside the faces, and puts the rest into the maps of the class.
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
        // The new edges, and the faces of each.
        let mut le: Vec<Shape> = Vec::new();
        let mut melf = DataMapOfShapeListOfShape::new();
        let mut me_tmp = MapOfShape::new();
        for (f, le_int) in the_fle.iter() {
            for e in le_int {
                if (the_me_check_ext.contains(e) || me_tmp.contains(e)) && !the_e_images.is_bound(e) {
                    the_me_check_ext.remove(e);
                    me_tmp.add(e);
                    continue;
                }
                if !melf.is_bound(e) {
                    le.push(e.clone());
                }
                melf.bound_or_default(e).push(f.clone());
            }
        }
        if le.is_empty() {
            return Ok(());
        }
        // Edges of the pieces that are to be replaced, and their vertices.
        let mut meb = MapOfShape::new();
        let mut mv_old = MapOfShape::new();
        let mut me_new = MapOfShape::new();
        // Back to the untrimmed edges.
        let mut dme_or = DataMapOfShapeListOfShape::new();
        self.trim_new_intersection_edges(
            &le,
            the_ee_trim,
            the_mv_bounds,
            the_me_check_ext,
            the_e_images,
            &mut meb,
            &mut mv_old,
            &mut me_new,
            &mut dme_or,
            &mut melf,
        )?;
        if the_e_images.is_empty() {
            return self.update_new_intersection_edges(&le, &melf, the_e_images, the_ee_trim);
        }
        // Each block of connected invalid edges is treated alone at first.
        let ce_all = Builder.make_compound();
        for e in the_oen_edges.keys() {
            Builder.add(&ce_all, e)?;
        }
        // From the pieces of the new edges of a block to these edges.
        let mut m_blocks_sp = IndexedDataMapOfShapeListOfShape::new();
        for block in &make_connexity_blocks(&ce_all, ShapeEnum::Vertex, ShapeEnum::Edge) {
            let mut block_le_new: Vec<Shape> = Vec::new();
            let mut me_fence = MapOfShape::new();
            for e in Explorer::find(block, ShapeEnum::Edge) {
                for e_int in find_list(the_oen_edges, &e)? {
                    if me_fence.add(e_int) {
                        block_le_new.push(e_int.clone());
                    }
                }
            }
            if block_le_new.is_empty() {
                continue;
            }
            let l_splits: Vec<Shape> =
                block_le_new.iter().filter_map(|e| the_e_images.seek(e)).flatten().cloned().collect();
            let ce = match l_splits.as_slice() {
                [] => continue,
                [e] => e.clone(),
                _ => self.intersect_edges(
                    &l_splits,
                    &block_le_new,
                    the_mv_bounds,
                    the_verts_to_avoid,
                    &mut me_new,
                    the_me_check_ext,
                    the_e_images,
                    &mut dme_or,
                    &mut melf,
                )?,
            };
            m_blocks_sp.add(&ce, block_le_new);
        }

        // First stage: the pieces of each block are compared with the edges of its faces only.
        let mut me_val = MapOfShape::new();
        let mut l_val_blocks: Vec<Shape> = Vec::new();
        for (ce, block_le_new) in m_blocks_sp.iter() {
            let mut l_faces: Vec<Shape> = Vec::new();
            for f in block_le_new.iter().filter_map(|e| melf.seek(e)).flatten() {
                append_to_list(&mut l_faces, f);
            }
            let filter_bounds = self.get_bounds(&l_faces, &meb)?;
            let mut me_inv_loc = MapOfShape::new();
            self.get_invalid_edges_by_bounds(
                ce,
                &filter_bounds,
                &mv_old,
                &me_new,
                &dme_or,
                &melf,
                the_e_images,
                the_me_check_ext,
                the_me_inv_on_art,
                the_verts_to_avoid,
                &mut me_inv_loc,
            )?;
            let ce_val = Builder.make_compound();
            let mut is_kept = false;
            for e_sp in Explorer::find(ce, ShapeEnum::Edge) {
                if !me_inv_loc.contains(&e_sp) && me_val.add(&e_sp) {
                    Builder.add(&ce_val, &e_sp)?;
                    is_kept = true;
                }
            }
            if is_kept {
                l_val_blocks.push(ce_val.into_shape());
            }
        }
        self.filter_splits(&le, &me_val, false, the_e_images)?;
        if l_val_blocks.is_empty() {
            return self.update_new_intersection_edges(&le, &melf, the_e_images, the_ee_trim);
        }

        // Second stage: all pieces together. New edges that are out already mark others as invalid.
        for ce in m_blocks_sp.keys() {
            for e_im in Explorer::find(ce, ShapeEnum::Edge) {
                if me_new.contains(&e_im) && !me_val.contains(&e_im) {
                    l_val_blocks.push(e_im);
                }
            }
        }
        let splits1 = match l_val_blocks.as_slice() {
            [one] => one.clone(),
            _ => self.intersect_edges(
                &l_val_blocks,
                &le,
                the_mv_bounds,
                the_verts_to_avoid,
                &mut me_new,
                the_me_check_ext,
                the_e_images,
                &mut dme_or,
                &mut melf,
            )?,
        };
        let l_faces = self.of_images.keys().to_vec();
        let filter_bounds = self.get_bounds(&l_faces, &meb)?;
        let mut me_inv = MapOfShape::new();
        self.get_invalid_edges_by_bounds(
            &splits1,
            &filter_bounds,
            &mv_old,
            &me_new,
            &dme_or,
            &melf,
            the_e_images,
            the_me_check_ext,
            the_me_inv_on_art,
            the_verts_to_avoid,
            &mut me_inv,
        )?;
        let splits = self.filter_splits(&le, &me_inv, true, the_e_images)?;

        // The edges of all faces with new edges, or with a vertex of them, are cut with the new edges.
        let mut mv_sp = IndexedMapOfShape::new();
        top_exp::map_shapes(&splits, ShapeEnum::Vertex, &mut mv_sp);
        let mut lf: Vec<Shape> = Vec::new();
        for (f, lf_im) in self.of_images.iter() {
            if the_fle.contains(f)
                || lf_im.iter().any(|f_im| Explorer::find(f_im, ShapeEnum::Vertex).any(|v| mv_sp.contains(&v)))
            {
                lf.push(f.clone());
            }
        }
        let mut la_valid: Vec<Shape> = Vec::new();
        let mut la_bounds: Vec<Shape> = Vec::new();
        let bounds = self.get_bounds_to_update(&lf, &meb, &mut la_bounds, &mut la_valid)?;
        let mut gf = BopBuilder::as_occt();
        gf.add_argument(bounds);
        gf.add_argument(splits.clone());
        gf.perform();

        update_images(&le, the_e_images, &gf, &mut self.modified_edges)?;
        self.update_new_intersection_edges(&le, &melf, the_e_images, the_ee_trim)?;
        update_images(&la_valid, &mut self.oe_images, &gf, &mut self.modified_edges)?;
        update_origins(&la_bounds, &mut self.oe_origins, &gf);
        if let Some(origins) = self.edges_origins.as_mut() {
            update_origins(&la_bounds, origins, &gf);
        }
        self.update_intersected_edges(&la_bounds, &gf);

        // The edges to avoid, as they are after the cut.
        let mut new_edges = IndexedMapOfShape::new();
        for sp_im in gf.images().seek_images(&splits).into_iter().flatten() {
            top_exp::map_shapes(sp_im, ShapeEnum::Edge, &mut new_edges);
        }
        let inside_edges = Builder.make_compound();
        for e in self.inside_edges.iter() {
            Builder.add(&inside_edges, e)?;
        }
        let mut me_avoid = IndexedMapOfShape::new();
        let ce_avoid = Builder.make_compound();
        let ds = gf.ds().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces::UpdateValidEdges"))?;
        for e in self.edges_to_avoid.iter() {
            let le_im = gf.modified(e);
            // An edge stays as it is when it was not touched, or lies on others along its whole length.
            let mut is_keep = le_im.is_empty();
            if let [e_im] = le_im {
                if e.is_same(e_im) {
                    if let [pb] = ds.pave_blocks(ds.index(e)) {
                        if let Some(cb) = ds.common_block(pb) {
                            is_keep = cb
                                .borrow()
                                .pave_blocks()
                                .iter()
                                .all(|x| ds.pave_blocks(x.borrow().original_edge()).len() <= 1);
                        }
                    }
                }
            }
            if is_keep {
                me_avoid.add(e);
                continue;
            }
            for e_im in le_im {
                if !new_edges.contains(e_im) {
                    Builder.add(&ce_avoid, e_im)?;
                }
            }
        }
        let mut is_cut = false;
        if ce_avoid.nb_children() > 0 {
            // Parts that lie on inside edges can be used for new pieces.
            let mut bop = Bop::as_occt();
            bop.add_argument(ce_avoid.as_shape().clone());
            bop.add_tool(inside_edges.into_shape());
            bop.set_operation(Operation::Cut);
            bop.perform();
            is_cut = !bop.has_errors();
            if is_cut {
                for e in topods::Iterator::of(&ce_avoid) {
                    if !bop.is_deleted(&e) {
                        me_avoid.add(&e);
                    }
                }
            }
        }
        if !is_cut {
            top_exp::map_shapes(&ce_avoid, ShapeEnum::Edge, &mut me_avoid);
        }
        self.edges_to_avoid = me_avoid;
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::TrimNewIntersectionEdges`: joins the pieces of each new edge and leaves out those
    /// that reach to an end of an unbounded edge.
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
        for e in the_le {
            let check_ext = the_me_check_ext.remove(e);
            let old = the_ee_trim.seek(e);
            for et in old.into_iter().flatten() {
                the_meb.add(et);
                for v in Explorer::find(et, ShapeEnum::Vertex) {
                    the_mv_old.add(&v);
                }
            }
            let Some(le_im) = the_e_images.seek(e) else {
                continue;
            };
            if le_im.is_empty() {
                the_e_images.unbind(e);
                continue;
            }
            let mut ce_im = Shape::default();
            let mut mev_bounds = MapOfShape::new();
            if let [one] = le_im.as_slice() {
                ce_im = one.clone();
            } else {
                // The parts are fused, with the ends of the unbounded edge.
                let mut mv = IndexedMapOfShape::new();
                let mut gfe = BopBuilder::as_occt();
                for e_im in le_im {
                    gfe.add_argument(e_im.clone());
                    top_exp::map_shapes(e_im, ShapeEnum::Vertex, &mut mv);
                }
                let (v1, v2) = top_exp::vertices(&topods::edge(e)?, false);
                gfe.add_argument(v1.as_shape().clone());
                gfe.add_argument(v2.as_shape().clone());
                mv.add(&v1);
                mv.add(&v2);
                gfe.perform();
                if !gfe.has_errors() {
                    for v in mv.iter() {
                        if the_mv_bounds.contains(v) || v.is_same(&v1) || v.is_same(&v2) {
                            mev_bounds.add(gfe.modified(v).first().unwrap_or(v));
                        }
                    }
                    ce_im = gfe.shape().clone();
                }
            }
            let mut le_im: Vec<Shape> = Vec::new();
            for e_im in Explorer::find(&ce_im, ShapeEnum::Edge) {
                if !topods::Iterator::of(&e_im).any(|v| mev_bounds.contains(&v) || the_mv_bounds.contains(&v)) {
                    the_dme_or.bound(&e_im, Vec::new()).push(e.clone());
                    le_im.push(e_im);
                }
            }
            if le_im.is_empty() {
                the_e_images.unbind(e);
                continue;
            }
            let lfe = the_melf.find(e)?.clone();
            for e_im in &le_im {
                let lfe_im = the_melf.bound_or_default(e_im);
                for f in &lfe {
                    append_to_list(lfe_im, f);
                }
                if check_ext {
                    the_me_check_ext.add(e_im);
                } else if old.is_none() {
                    the_me_new.add(e_im);
                }
            }
            the_e_images.bind(e, le_im);
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::IntersectEdges`: cuts edges at each other, so that no piece crosses another. The
    /// pieces of all edges, in a compound.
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
        let mut gfa = BopBuilder::as_occt();
        gfa.set_arguments(the_la.to_vec());
        gfa.perform();
        if gfa.has_errors() {
            let sp = Builder.make_compound();
            for e in the_la {
                Builder.add(&sp, e)?;
            }
            return Ok(sp.into_shape());
        }
        update_images(the_le, the_e_images, &gfa, &mut self.modified_edges)?;
        let le_input: Vec<Shape> = the_la.iter().flat_map(|s| Explorer::find(s, ShapeEnum::Edge)).collect();
        for e in &le_input {
            if !the_me_new.contains(e) {
                continue;
            }
            let le_im = gfa.modified(e);
            if le_im.is_empty() {
                continue;
            }
            the_me_new.remove(e);
            for e_im in le_im {
                the_me_new.add(e_im);
            }
        }
        for e in &le_input {
            let le_im = gfa.modified(e);
            if le_im.is_empty() {
                continue;
            }
            if the_me_check_ext.contains(e) {
                for e_im in le_im {
                    the_me_check_ext.add(e_im);
                }
                the_me_check_ext.remove(e);
            }
            let lfe = the_melf.find(e)?.clone();
            for e_im in le_im {
                let lfe_im = the_melf.bound_or_default(e_im);
                for f in &lfe {
                    append_to_list(lfe_im, f);
                }
            }
        }
        let mut splits = gfa.shape().clone();
        let mut me_inv = MapOfShape::new();
        self.get_invalid_edges(the_verts_to_avoid, the_mv_bounds, &gfa, &mut me_inv)?;
        if !me_inv.is_empty() {
            let sp = Builder.make_compound();
            for e in Explorer::find(&splits, ShapeEnum::Edge) {
                if !me_inv.contains(&e) {
                    Builder.add(&sp, &e)?;
                }
            }
            splits = sp.into_shape();
        }
        update_origins(&le_input, the_dme_or, &gfa);
        Ok(splits)
    }

    /// `BRepOffset_BuildOffsetFaces::GetBounds`: the edges of the pieces of the faces, in a compound.
    pub fn get_bounds(&self, the_l_faces: &[Shape], the_meb: &MapOfShape) -> Result<Shape> {
        let bounds = Builder.make_compound();
        let mut m_fence = MapOfShape::new();
        for f_im in the_l_faces.iter().filter_map(|f| self.of_images.seek(f)).flatten() {
            for e_im in Explorer::find(f_im, ShapeEnum::Edge) {
                if !the_meb.contains(&e_im) && m_fence.add(&e_im) {
                    Builder.add(&bounds, &e_im)?;
                }
            }
        }
        Ok(bounds.into_shape())
    }

    /// `BRepOffset_BuildOffsetFaces::GetBoundsToUpdate`: the edges of the faces in the AsDes, in a compound and in the
    /// list `the_la_bounds`; `the_la_valid` gets their origins.
    pub fn get_bounds_to_update(
        &mut self,
        the_lf: &[Shape],
        the_meb: &MapOfShape,
        the_la_bounds: &mut Vec<Shape>,
        the_la_valid: &mut Vec<Shape>,
    ) -> Result<Shape> {
        let bounds = Builder.make_compound();
        let mut ma_valid = MapOfShape::new();
        let mut m_fence = MapOfShape::new();
        for f in the_lf {
            let mut mde = IndexedMapOfShape::new();
            for ed in self.descendant(f)? {
                match self.oe_images.seek(&ed) {
                    Some(led_im) => led_im.iter().for_each(|x| {
                        mde.add(x);
                    }),
                    None => {
                        mde.add(&ed);
                    }
                }
            }
            for e_im in mde.iter() {
                if !the_meb.contains(e_im) && m_fence.add(e_im) {
                    Builder.add(&bounds, e_im)?;
                    the_la_bounds.push(e_im.clone());
                }
                for eo in self.oe_origins.seek(e_im).map_or(std::slice::from_ref(e_im), Vec::as_slice) {
                    if ma_valid.add(eo) {
                        the_la_valid.push(eo.clone());
                    }
                }
            }
        }
        Ok(bounds.into_shape())
    }

    /// `BRepOffset_BuildOffsetFaces::GetInvalidEdgesByBounds`: the pieces of new edges that lie outside the pieces of
    /// the faces. A vertex tells it for the edges that end there, a point in the middle for edges that lie on others in
    /// part.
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
        let mut dmve = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_splits, ShapeEnum::Vertex, ShapeEnum::Edge, &mut dmve);
        let mut sec = Section::as_occt();
        sec.add_argument(the_splits.clone());
        sec.add_argument(the_bounds.clone());
        sec.perform();
        // The vertices to look at.
        let mut mv_inv = IndexedMapOfShape::new();
        // Those that may also lie in the solids.
        let mut mv_check_add = MapOfShape::new();
        let ds = sec.builder().ds().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces::GetInvalidEdgesByBounds"))?;
        for ee in ds.interf_ee() {
            let e1 = ds.shape(ee.index1());
            let e2 = ds.shape(ee.index2());
            if !ee.has_index_new() {
                if the_me_check_ext.contains(e1) && ee.common_part().shape_type() == ShapeEnum::Edge {
                    the_me_inv.add(e1);
                }
                continue;
            }
            if self.invalid_edges.contains(e2) {
                the_me_inv.add(e1);
            }
            if the_me_inv_on_art.contains(e2) {
                // The invalid edge of a valid face, cut: its vertices are not looked at.
                let (v1, v2) = top_exp::vertices(&topods::edge(e2)?, false);
                if dmve.contains(&v1) && dmve.contains(&v2) {
                    continue;
                }
            }
            for e_or in the_dme_or.find(e1)? {
                for e_im in the_e_images.seek(e_or).into_iter().flatten() {
                    for v in topods::Iterator::of(e_im) {
                        if !the_mv_old.contains(&v) {
                            mv_inv.add(&v);
                            mv_check_add.add(&v);
                        }
                    }
                }
            }
        }
        // An edge that lies on others: not its ends count but the edge itself. The parts that lie on others are in the
        // section.
        let mut ms_sec = IndexedMapOfShape::new();
        top_exp::map_shapes_all(sec.shape(), &mut ms_sec, true, true);
        for e in Explorer::find(the_splits, ShapeEnum::Edge) {
            if sec.is_deleted(&e) {
                continue;
            }
            for e_im in sec.builder().images().seek_images(&e).into_iter().flatten() {
                if ms_sec.contains(e_im) {
                    continue;
                }
                // A part that lies on nothing and has a new end may be too much.
                let e_im = topods::edge(e_im)?;
                let (v1, v2) = top_exp::vertices(&e_im, false);
                if !the_mv_old.contains(&v1) || !the_mv_old.contains(&v2) {
                    add_middle_vertex(&e_im, &e, &mut dmve, &mut mv_inv)?;
                    break;
                }
            }
        }
        // Common edges of faces that nothing invalid touches may fill something too.
        for e in the_me_check_ext.iter() {
            add_middle_vertex(&topods::edge(e)?, e, &mut dmve, &mut mv_inv)?;
        }
        // Vertices with new edges only, or old ones only.
        for (v, lex) in dmve.iter() {
            if the_mv_old.contains(v) {
                continue;
            }
            let mut is_new = false;
            let mut is_old = false;
            for e in lex {
                if the_me_check_ext.contains(e) {
                    continue;
                }
                if the_me_new.contains(e) {
                    is_new = true;
                } else {
                    is_old = true;
                }
                if is_new && is_old {
                    break;
                }
            }
            if !is_new || !is_old {
                mv_inv.add(v);
                mv_check_add.remove(v);
            }
        }
        for s in mv_inv.iter() {
            let v = topods::vertex(s)?;
            if the_mv_old.contains(&v) {
                continue;
            }
            let Some(le_inv) = dmve.seek(&v) else {
                continue;
            };
            let mut mf = IndexedMapOfShape::new();
            for e in le_inv {
                for f in the_melf.find(e)? {
                    mf.add(f);
                }
            }
            // Is it in a piece of one of the faces?
            let mut invalid = true;
            for f in mf.iter() {
                let lf_im = find_list(&self.of_images, f)?;
                invalid = !lf_im.iter().any(|f_im| Explorer::find(f_im, ShapeEnum::Vertex).any(|vf| vf.is_same(&v)));
                if invalid {
                    let (status, u, w, _) = self.context.compute_vf(&v, &topods::face(f)?, precision::confusion())?;
                    if status == 0 {
                        let p2d = Pnt2d::new(u, w);
                        for f_im in lf_im {
                            invalid = !self.context.is_point_in_on_face(&topods::face(f_im)?, &p2d)?;
                            if !invalid {
                                break;
                            }
                        }
                    }
                }
                if !invalid {
                    break;
                }
            }
            if invalid && mv_check_add.contains(&v) {
                // Or in one of the solids?
                let p = bt::try_pnt(&v)?;
                let tol_v = bt::try_tolerance_vertex(&v)?;
                for sol in Explorer::find(&self.solids, ShapeEnum::Solid) {
                    let sc = self.context.solid_classifier(&topods::solid(&sol)?)?;
                    sc.perform(&p, tol_v)?;
                    invalid = sc.state() == State::Out;
                    if !invalid {
                        break;
                    }
                }
            }
            if invalid {
                the_verts_to_avoid.add(&v);
                for e in le_inv {
                    the_me_inv.add(e);
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FilterSplits`: takes out of the images the edges that are in the filter, or those
    /// that are not. The pieces that are left, in a compound.
    pub fn filter_splits(
        &mut self,
        the_le: &[Shape],
        the_me_filter: &MapOfShape,
        the_is_inv: bool,
        the_e_images: &mut DataMapOfShapeListOfShape,
    ) -> Result<Shape> {
        let splits = Builder.make_compound();
        let mut m_fence = MapOfShape::new();
        for e in the_le {
            let Some(le_im) = the_e_images.change_seek(e) else {
                continue;
            };
            le_im.retain(|e_im| the_me_filter.contains(e_im) != the_is_inv);
            for e_im in le_im.iter() {
                if m_fence.add(e_im) {
                    Builder.add(&splits, e_im)?;
                }
            }
            if le_im.is_empty() {
                the_e_images.unbind(e);
            }
        }
        Ok(splits.into_shape())
    }

    /// `BRepOffset_BuildOffsetFaces::UpdateNewIntersectionEdges`: puts the pieces of new edges into the maps of images
    /// and origins, and in the place of the old edges on the same unbounded edge.
    pub fn update_new_intersection_edges(
        &mut self,
        the_le: &[Shape],
        the_melf: &DataMapOfShapeListOfShape,
        the_e_images: &DataMapOfShapeListOfShape,
        the_ee_trim: &mut DataMapOfShapeListOfShape,
    ) -> Result<()> {
        for e in the_le {
            if !the_e_images.is_bound(e) {
                let Some(let_) = the_ee_trim.change_seek(e) else {
                    continue;
                };
                let_.retain(|et| self.invalid_edges.contains(et) || self.inverted_edges.contains(et));
                if let_.is_empty() {
                    continue;
                }
            }
            let le_new = the_e_images.seek(e).map_or(&[][..], Vec::as_slice);
            for et in le_new {
                if let Some(m) = self.e_trim_e_inf.as_mut() {
                    m.bind(et, e.clone());
                }
                self.modified_edges.add(et);
            }
            let Some(le_old) = the_ee_trim.seek(e) else {
                // The edge is new.
                let as_des = self.as_des.as_ref().ok_or(Error::NullObject("BRepOffset_BuildOffsetFaces: AsDes"))?;
                for f in the_melf.find(e)? {
                    as_des.add(f, e);
                }
                self.oe_images.bind(e, le_new.to_vec());
                self.modified_edges.add(e);
                for e_new in le_new {
                    append_to_list(self.oe_origins.bound_or_default(e_new), e);
                }
                if let Some(le_or_init) = self.edge_origins(e).cloned() {
                    for e_new in le_new {
                        self.append_edge_origins(e_new, &le_or_init);
                    }
                }
                continue;
            };
            // The new pieces take the place of the old ones.
            let mut init_origins: Vec<Shape> = Vec::new();
            for e_old in le_old {
                if let Some(e_origins) = self.oe_origins.seek(e_old).cloned() {
                    for e_or in &e_origins {
                        self.modified_edges.add(e_or);
                        let e_images = self.oe_images.change_find(e_or)?;
                        e_images.retain(|e_im| !e_im.is_same(e_old));
                        for e_new in le_new {
                            append_to_list(e_images, e_new);
                            append_to_list(self.oe_origins.bound_or_default(e_new), e_or);
                        }
                    }
                } else {
                    self.oe_images.bind(e_old, le_new.to_vec());
                    self.modified_edges.add(e_old);
                    for e_new in le_new {
                        append_to_list(self.oe_origins.bound_or_default(e_new), e_old);
                    }
                }
                for e_or_init in self.edges_origins.as_ref().and_then(|m| m.seek(e_old)).into_iter().flatten() {
                    append_to_list(&mut init_origins, e_or_init);
                }
            }
            if !init_origins.is_empty() {
                for e_new in le_new {
                    self.append_edge_origins(e_new, &init_origins);
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FillGaps`: closes holes in the pieces, which show by edges with one face, with new
    /// pieces of the same offset face.
    pub fn fill_gaps(&mut self) -> Result<()> {
        let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
        for f_im in self.of_images.values().iter().flatten() {
            top_exp::map_shapes_and_ancestors(f_im, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
        }
        for i in 1..=self.of_images.extent() {
            let edges = Builder.make_compound();
            // The free edges the other way round. This map tells orientations apart.
            let mut free_edges_map: HashSet<OrientedShapeKey> = HashSet::new();
            for f_im in self.of_images.find_from_index(i) {
                for e in Explorer::find(f_im, ShapeEnum::Edge) {
                    if e.orientation() != Orientation::Forward && e.orientation() != Orientation::Reversed {
                        continue;
                    }
                    if find_list(&ef_map, &e)?.len() == 1 {
                        free_edges_map.insert(OrientedShapeKey(e.reversed()));
                    }
                    Builder.add(&edges, &e)?;
                }
            }
            if free_edges_map.is_empty() {
                continue;
            }
            let f = topods::face(self.of_images.find_key(i))?;
            let mut lf_new: Vec<Shape> = Vec::new();
            build_splits_of_face(&f, &edges, &mut DataMapOfShapeShape::new(), &mut lf_new)?;
            for f_new in lf_new {
                if Explorer::find(&f_new, ShapeEnum::Edge).any(|e| free_edges_map.contains(&OrientedShapeKey(e))) {
                    self.of_images.change_from_index(i).push(f_new);
                }
            }
        }
        Ok(())
    }

    /// `BRepOffset_BuildOffsetFaces::FillHistory`: what became of the faces and edges goes into the image.
    pub fn fill_history(&mut self) -> Result<()> {
        let mut edges_map = IndexedMapOfShape::new();
        for (f, lf_images) in self.of_images.iter() {
            if lf_images.is_empty() {
                continue;
            }
            if self.image.has_image(f) {
                self.image.add_list(f, lf_images)?;
            } else {
                self.image.bind_list(f, lf_images)?;
            }
            for f_im in lf_images {
                top_exp::map_shapes(f_im, ShapeEnum::Edge, &mut edges_map);
            }
        }
        if self.of_images.is_empty() {
            return Ok(());
        }
        for (e, le_im) in self.oe_images.iter() {
            let mut has_image = self.image.has_image(e);
            for e_im in le_im {
                if edges_map.contains(e_im) {
                    if has_image {
                        self.image.add(e, e_im)?;
                    } else {
                        self.image.bind(e, e_im)?;
                        has_image = true;
                    }
                }
            }
        }
        Ok(())
    }
}

/// Puts a new vertex in the middle of the edge into the maps, so that it is looked at for `the_e`.
fn add_middle_vertex(
    the_edge: &Edge,
    the_e: &Shape,
    the_dmve: &mut IndexedDataMapOfShapeListOfShape,
    the_mv_inv: &mut IndexedMapOfShape,
) -> Result<()> {
    let (Some(c), f, l) = bt::curve_transformed(the_edge)? else {
        return Err(Error::NullObject("BRepOffset_BuildOffsetFaces::GetInvalidEdgesByBounds"));
    };
    let v = Builder.make_vertex(&c.value((f + l) * 0.5)?, precision::confusion());
    list_of(the_dmve, &v).push(the_e.clone());
    the_mv_inv.add(&v);
    Ok(())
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
/// removed pieces make a pair when they touch each other.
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
        take_modified(f, the_builder.origins(), &mut lf_or)?;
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
                take_modified(f, the_builder.images(), &mut ims)?;
                for im in &ims {
                    let to = if the_mf_removed.contains(im) { &cf_rem } else { &cf };
                    Builder.add(to, im)?;
                }
            }
        }
        let lcb = make_connexity_blocks(&cf, ShapeEnum::Edge, ShapeEnum::Face);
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
        for cb in &make_connexity_blocks(&cf_rem, ShapeEnum::Edge, ShapeEnum::Face) {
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
