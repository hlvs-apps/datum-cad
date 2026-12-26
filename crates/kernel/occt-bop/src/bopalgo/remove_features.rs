// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_RemoveFeatures.{hxx,cxx}`: takes features (holes, bosses, rounds, bevels)
//! away from solids. The faces beside a feature are extended and cut with each other and with their own borders; from
//! these and the other faces the solids are built anew. A feature that cannot be taken away stays, with a warning.

use std::sync::Arc;

use occt_bnd::BndBox;
use occt_bopds::{GlueEnum, ShapeSet};
use occt_brepbuilder2::brep_lib::extend_face;
use occt_brepbuilder2::modifier::Copy;
use occt_geom::{GeomSurface, HSurface};
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::{map_shapes, map_shapes_all, map_shapes_and_ancestors};
use occt_topo::{
    topods, Builder as BRepBuilder, Edge, Explorer, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape,
    IndexedMapOfShape, MapOfShape, Orientation, Shape, ShapeEnum,
};

use crate::bopalgo::builder::Builder;
use crate::bopalgo::builder_shape::BuilderShapeState;
use crate::bopalgo::builder_solid::BuilderSolid;
use crate::bopalgo::maker_volume::MakerVolume;
use crate::error::{BopAlertKind, BopReport, Error, Result};
use crate::history::History;
use crate::tools;

/// `BOPAlgo_RemoveFeatures`
pub struct RemoveFeatures {
    input_shape: Shape,
    faces_to_remove: Vec<Shape>,
    run_parallel: bool,
    report: BopReport,
    /// The result; its history is kept even when none is wanted.
    shape_state: BuilderShapeState,
    /// The connected blocks of the faces to remove.
    features: Vec<Shape>,
    /// All shapes of the input.
    inputs_map: IndexedMapOfShape,
    /// All shapes of the result before it is simplified.
    map_shape: IndexedMapOfShape,
}

impl Default for RemoveFeatures {
    fn default() -> Self {
        Self::new()
    }
}

impl RemoveFeatures {
    pub fn new() -> Self {
        Self {
            input_shape: Shape::default(),
            faces_to_remove: Vec::new(),
            run_parallel: occt_bopds::bopalgo::Options::get_parallel_mode(),
            report: BopReport::new(),
            shape_state: BuilderShapeState::new(),
            features: Vec::new(),
            inputs_map: IndexedMapOfShape::new(),
            map_shape: IndexedMapOfShape::new(),
        }
    }

    pub fn clear(&mut self) {
        self.report.clear();
        self.shape_state.clear();
        self.input_shape = Shape::default();
        self.faces_to_remove.clear();
        self.features.clear();
        self.inputs_map.clear();
        self.map_shape.clear();
    }

    /// The shape to work on: a solid, a compsolid or a compound of solids.
    pub fn set_shape(&mut self, shape: Shape) {
        self.input_shape = shape;
    }

    pub fn input_shape(&self) -> &Shape {
        &self.input_shape
    }

    /// Adds a face to remove, or a shape whose faces are to be removed.
    pub fn add_face_to_remove(&mut self, face: impl Into<Shape>) {
        self.faces_to_remove.push(face.into());
    }

    pub fn add_faces_to_remove<S: Into<Shape>>(&mut self, faces: impl IntoIterator<Item = S>) {
        self.faces_to_remove.extend(faces.into_iter().map(Into::into));
    }

    pub fn faces_to_remove(&self) -> &[Shape] {
        &self.faces_to_remove
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }

    pub fn run_parallel(&self) -> bool {
        self.run_parallel
    }

    pub fn set_to_fill_history(&mut self, flag: bool) {
        self.shape_state.fill_history = flag;
    }

    pub fn has_history(&self) -> bool {
        self.shape_state.fill_history
    }

    pub fn shape(&self) -> &Shape {
        &self.shape_state.shape
    }

    pub fn report(&self) -> &BopReport {
        &self.report
    }

    pub fn has_errors(&self) -> bool {
        self.report.has_errors()
    }

    pub fn has_warnings(&self) -> bool {
        self.report.has_warnings()
    }

    pub fn modified(&self, s: &Shape) -> &[Shape] {
        self.shape_state.modified(s)
    }

    pub fn generated(&self, s: &Shape) -> &[Shape] {
        self.shape_state.generated(s)
    }

    pub fn is_deleted(&self, s: &Shape) -> bool {
        self.shape_state.is_deleted(s)
    }

    pub fn has_modified(&self) -> bool {
        self.shape_state.has_modified()
    }

    pub fn has_generated(&self) -> bool {
        self.shape_state.has_generated()
    }

    pub fn has_deleted(&self) -> bool {
        self.shape_state.has_deleted()
    }

    pub fn history(&self) -> Option<&History> {
        self.shape_state.history.as_ref().filter(|_| self.shape_state.fill_history)
    }

    /// The history of what was done so far. It is kept in any case: the next feature needs to know what became of the
    /// solids and of the faces beside it.
    fn own_history(&mut self) -> &mut History {
        self.shape_state.history.get_or_insert_with(History::new)
    }

    pub fn perform(&mut self) {
        if self.perform_steps().is_err() {
            self.report.add_error(BopAlertKind::RemoveFeaturesFailed);
        }
    }

    fn perform_steps(&mut self) -> Result<()> {
        if self.has_history() {
            self.shape_state.history = Some(History::new());
        }
        let steps: [fn(&mut Self) -> Result<()>; 6] = [
            Self::check_data,
            Self::prepare_features,
            Self::remove_features,
            Self::update_history,
            Self::simplify_result,
            Self::post_treat,
        ];
        for step in steps {
            step(self)?;
            if self.has_errors() {
                break;
            }
        }
        Ok(())
    }

    fn check_data(&mut self) -> Result<()> {
        if self.input_shape.is_null() {
            return Err(Error::InvalidInput("BOPAlgo_RemoveFeatures: a null shape"));
        }
        self.shape_state.shape = self.input_shape.clone();
        match self.input_shape.shape_type() {
            ShapeEnum::Solid | ShapeEnum::CompSolid => return Ok(()),
            ShapeEnum::Compound => {}
            _ => {
                self.report.add_error(BopAlertKind::TooFewArguments);
                return Ok(());
            }
        }
        let mut shapes = Vec::new();
        tools::treat_compound(&self.input_shape, &mut shapes, Some(&mut Default::default()));
        if shapes.is_empty() {
            self.report.add_error_with_shape(BopAlertKind::EmptyShape, self.input_shape.clone());
            return Ok(());
        }
        let (solids, others): (Vec<Shape>, Vec<Shape>) =
            shapes.into_iter().partition(|s| matches!(s.shape_type(), ShapeEnum::Solid | ShapeEnum::CompSolid));
        if solids.is_empty() {
            self.report.add_error(BopAlertKind::TooFewArguments);
        } else if !others.is_empty() {
            for s in &others {
                self.report.add_warning_with_shape(BopAlertKind::UnsupportedType, s.clone());
            }
            self.shape_state.shape = compound(&solids)?;
            if self.has_history() {
                make_removed(&others, self.own_history(), &IndexedMapOfShape::new());
            }
        }
        Ok(())
    }

    /// Finds the features: the blocks of faces to remove that hang together by edges.
    fn prepare_features(&mut self) -> Result<()> {
        map_shapes_all(&self.input_shape, &mut self.inputs_map, true, true);
        let faces: Vec<Shape> = self
            .faces_to_remove
            .iter()
            .flat_map(|s| Explorer::find(s, ShapeEnum::Face))
            .filter(|f| self.inputs_map.contains(f))
            .collect();
        if faces.is_empty() {
            self.report.add_error(BopAlertKind::NoFacesToRemove);
            return Ok(());
        }
        self.features.extend(tools::make_connexity_blocks_compounds(&compound(&faces)?, ShapeEnum::Edge, ShapeEnum::Face));
        Ok(())
    }

    fn remove_features(&mut self) -> Result<()> {
        let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(&self.input_shape, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
        let mut fs_map = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(&self.input_shape, ShapeEnum::Face, ShapeEnum::Solid, &mut fs_map);

        let run_parallel = self.run_parallel;
        let mut gaps: Vec<FillGap> = self.features.iter().map(|f| FillGap::new(f, run_parallel)).collect();
        occt_parallel::map_mut(run_parallel, true, &mut gaps, &mut (), || (), |_, _, g| g.perform(&ef_map, &fs_map));

        // One by one, so that a feature that cannot be removed does not keep the others.
        self.own_history();
        let nb = gaps.len();
        for (i, gap) in gaps.iter().enumerate() {
            let solids_history_needed = self.has_history() || i + 1 < nb;
            self.remove_feature(gap, solids_history_needed)?;
        }
        Ok(())
    }

    fn remove_feature(&mut self, gap: &FillGap, solids_history_needed: bool) -> Result<()> {
        if gap.faces.is_empty() && gap.has_adjacent_faces {
            self.unable_to_remove(gap);
            return Ok(());
        }
        // Without faces beside it the feature is an inner part of the shape: nothing has to be intersected.
        let fuse_shapes = !gap.faces.is_empty();

        let mut orig = self.original_faces(gap);
        let orig_faces = compound(orig.to_be_kept.keys())?;

        let mut mv = MakerVolume::new();
        mv.builder.set_run_parallel(self.run_parallel);
        mv.set_avoid_internal_shapes(true);
        mv.set_intersect(fuse_shapes);
        mv.builder.set_non_destructive(true);
        mv.builder.add_argument(orig_faces.clone());
        for (f_or, lfa) in gap.faces.iter() {
            // The images of one face are not intersected with each other.
            let arg = match &lfa[..] {
                [fa] => fa.clone(),
                _ => compound(lfa)?,
            };
            mv.builder.add_argument(arg.clone());
            orig.to_be_kept.add(&arg);
            if self.has_history() {
                find_internals(f_or, &mut orig.internal_shapes);
            }
        }
        mv.perform();
        if mv.builder.has_errors() || !Explorer::find(mv.builder.shape(), ShapeEnum::Solid).more() {
            self.unable_to_remove(gap);
            return Ok(());
        }

        // Every face to be kept must have left something in the result, but for those that earlier features have split.
        let mut adj_faces_splits = MapOfShape::new();
        for f in gap.faces.keys() {
            let images = self.own_history().modified(f);
            if images.is_empty() {
                adj_faces_splits.add(f);
            }
            for f_im in images {
                adj_faces_splits.add(f_im);
            }
        }
        let valid = orig.to_be_kept.iter().all(|s| {
            adj_faces_splits.contains(s) || Explorer::find(s, ShapeEnum::Face).any(|f| !mv.builder.is_deleted(&f))
        });
        if !valid {
            self.unable_to_remove(gap);
            return Ok(());
        }

        let nb_solids = gap.solids.extent();
        let mut removed_shapes = Vec::new();
        let mut lsr = get_valid_solids(&mut mv.builder, &orig, &orig_faces, nb_solids, &mut removed_shapes)?;
        if lsr.len() != nb_solids {
            self.unable_to_remove(gap);
            return Ok(());
        }
        remove_internal_wires(&lsr, &mut orig.internal_shapes)?;

        let has_history = self.has_history();
        let history = self.own_history();
        history.merge(&gap.history);
        if let Some(h) = mv.builder.history() {
            history.merge(h);
        }
        if has_history {
            let mut in_result = IndexedMapOfShape::new();
            lsr.iter().for_each(|s| map_shapes_all(s, &mut in_result, true, true));
            let mut removed = History::new();
            orig.internal_shapes.extend(removed_shapes);
            make_removed(&orig.internal_shapes, &mut removed, &in_result);
            history.merge(&removed);
        }
        if solids_history_needed {
            let h = solids_history(&orig.solids_to_rebuild, &mut lsr, &gap.faces, &mut mv.builder);
            history.merge(&h);
        }

        lsr.extend(orig.untouched_solids);
        self.shape_state.shape = compound(&lsr)?;
        Ok(())
    }

    fn unable_to_remove(&mut self, gap: &FillGap) {
        self.report.add_warning_with_shape(BopAlertKind::UnableToRemoveTheFeature, gap.feature.clone());
    }

    /// `GetOriginalFaces`: only the solids that the feature or the faces beside it belong to are built anew.
    fn original_faces(&self, gap: &FillGap) -> OriginalFaces {
        let none = History::new();
        let history = self.shape_state.history.as_ref().unwrap_or(&none);
        let mut o = OriginalFaces::default();
        for sol in gap.solids.iter() {
            // What earlier features have left of it.
            o.solids_to_rebuild.add(history.modified(sol).first().unwrap_or(sol));
        }
        let mut feature_faces_splits = MapOfShape::new();
        for f in gap.feature_faces.iter() {
            let images = history.modified(f);
            if images.is_empty() {
                feature_faces_splits.add(f);
            }
            for f_im in images {
                feature_faces_splits.add(f_im);
            }
        }
        for sol in Explorer::find(&self.shape_state.shape, ShapeEnum::Solid) {
            if !o.solids_to_rebuild.contains(&sol) {
                o.untouched_solids.push(sol);
                continue;
            }
            for sh in topods::Iterator::of(&sol) {
                if sh.shape_type() != ShapeEnum::Shell {
                    o.internal_shapes.push(sh);
                    continue;
                }
                for f in topods::Iterator::of(&sh) {
                    if feature_faces_splits.contains(&f) || gap.faces.contains(&f) {
                        continue;
                    }
                    if f.orientation() == Orientation::Internal {
                        o.internal_shapes.push(sh.clone());
                        continue;
                    }
                    o.to_be_kept.add(&f);
                    if !o.to_check_ori.add(&f) {
                        o.to_check_ori.remove(&f);
                        o.shared_faces.push(f);
                    }
                }
            }
        }
        o
    }

    /// What is neither in the result nor has an image there was removed.
    fn update_history(&mut self) -> Result<()> {
        if !self.has_history() {
            return Ok(());
        }
        self.map_shape.clear();
        map_shapes_all(&self.shape_state.shape, &mut self.map_shape, true, true);
        let mut h = History::new();
        if let Some(own) = &self.shape_state.history {
            for s in self.inputs_map.iter() {
                if !History::is_supported_type(s) || own.is_removed(s) {
                    continue;
                }
                let images = own.modified(s);
                if images.is_empty() && !self.map_shape.contains(s) {
                    h.remove(s);
                }
                images.iter().filter(|i| !self.map_shape.contains(i)).for_each(|i| h.remove(i));
            }
        }
        self.own_history().merge(&h);
        Ok(())
    }

    /// Joins faces and edges that the cutting has split, but not those of the input.
    fn simplify_result(&mut self) -> Result<()> {
        if self.shape_state.shape.is_same(&self.input_shape) {
            return Ok(());
        }
        let mut unifier = UnifySameDomain::from_shape(self.shape_state.shape.clone(), true, true, false);
        unifier.allow_internal_edges(false);
        if self.map_shape.is_empty() {
            map_shapes_all(&self.shape_state.shape, &mut self.map_shape, true, true);
        }
        self.inputs_map.iter().filter(|s| self.map_shape.contains(s)).for_each(|s| unifier.keep_shape(s));
        unifier.build()?;
        self.shape_state.shape = unifier.shape().clone();
        if self.has_history() {
            self.own_history().merge(unifier.history());
        }
        Ok(())
    }

    /// The result gets the type of the input.
    fn post_treat(&mut self) -> Result<()> {
        let input_type = self.input_shape.shape_type();
        if self.shape_state.shape.shape_type() == input_type {
            return Ok(());
        }
        let mut solids = Explorer::find(&self.shape_state.shape, ShapeEnum::Solid);
        self.shape_state.shape = if input_type == ShapeEnum::Solid {
            Iterator::next(&mut solids).ok_or(Error::Failed("BOPAlgo_RemoveFeatures: no solid is left"))?
        } else {
            let res = tools::make_container(input_type);
            solids.try_for_each(|s| BRepBuilder.add(&res, &s))?;
            res
        };
        Ok(())
    }
}

/// What `GetOriginalFaces` finds in the solids.
#[derive(Default)]
struct OriginalFaces {
    /// The faces that must have a trace in the result.
    to_be_kept: IndexedMapOfShape,
    internal_shapes: Vec<Shape>,
    /// The faces with one solid only, whose orientation tells a valid solid.
    to_check_ori: MapOfShape,
    solids_to_rebuild: IndexedMapOfShape,
    /// Faces between two solids.
    shared_faces: Vec<Shape>,
    untouched_solids: Vec<Shape>,
}

/// Makes the faces that fill the gap which one feature leaves (`FillGap`).
struct FillGap {
    run_parallel: bool,
    feature: Shape,
    feature_faces: MapOfShape,
    has_adjacent_faces: bool,
    /// The solids that the feature and the faces beside it belong to.
    solids: IndexedMapOfShape,
    /// The faces beside the feature, and what takes their place.
    faces: IndexedDataMapOfShapeListOfShape,
    history: History,
}

impl FillGap {
    fn new(feature: &Shape, run_parallel: bool) -> FillGap {
        FillGap {
            run_parallel,
            feature: feature.clone(),
            feature_faces: MapOfShape::new(),
            has_adjacent_faces: false,
            solids: IndexedMapOfShape::new(),
            faces: IndexedDataMapOfShapeListOfShape::new(),
            history: History::new(),
        }
    }

    fn perform(&mut self, ef_map: &IndexedDataMapOfShapeListOfShape, fs_map: &IndexedDataMapOfShapeListOfShape) {
        if self.perform_steps(ef_map, fs_map).is_err() {
            // Faces beside the feature without images: the feature gets its warning.
            self.has_adjacent_faces = true;
            self.faces.clear();
        }
    }

    fn perform_steps(
        &mut self,
        ef_map: &IndexedDataMapOfShapeListOfShape,
        fs_map: &IndexedDataMapOfShapeListOfShape,
    ) -> Result<()> {
        let adjacent = self.find_adjacent_faces(ef_map, fs_map);
        self.has_adjacent_faces = !adjacent.is_empty();
        if self.has_adjacent_faces {
            let extended = self.extend_adjacent_faces(&adjacent)?;
            self.trim_extended_faces(&extended)?;
        }
        Ok(())
    }

    fn find_adjacent_faces(
        &mut self,
        ef_map: &IndexedDataMapOfShapeListOfShape,
        fs_map: &IndexedDataMapOfShapeListOfShape,
    ) -> IndexedMapOfShape {
        fn ancestors<'a>(map: &'a IndexedDataMapOfShapeListOfShape, s: &Shape) -> &'a [Shape] {
            map.seek(s).map_or(&[], Vec::as_slice)
        }
        let mut adjacent = IndexedMapOfShape::new();
        for f in topods::Iterator::of(&self.feature) {
            self.feature_faces.add(&f);
        }
        for f in topods::Iterator::of(&self.feature) {
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                ancestors(ef_map, &e).iter().filter(|af| !self.feature_faces.contains(af)).for_each(|af| {
                    adjacent.add(af);
                });
            }
            ancestors(fs_map, &f).iter().for_each(|s| {
                self.solids.add(s);
            });
        }
        // The solids that only touch the faces beside the feature.
        for fa in adjacent.iter() {
            for e in Explorer::find(fa, ShapeEnum::Edge) {
                for faa in ancestors(ef_map, &e) {
                    ancestors(fs_map, faa).iter().for_each(|s| {
                        self.solids.add(s);
                    });
                }
            }
        }
        adjacent
    }

    /// The faces grow on each side by the diagonal of the box of the feature. Not in OCCT: of the faces of one closed
    /// surface only the first keeps the surface, each other one gets a copy. They grow round it until they lie on each
    /// other, a period apart; an edge has one curve on a surface, so it would lie outside one of them.
    fn extend_adjacent_faces(&mut self, adjacent: &IndexedMapOfShape) -> Result<IndexedDataMapOfShape<Face>> {
        let mut feature_box = BndBox::new();
        occt_bnd::brep_bnd_lib::add(&self.feature, &mut feature_box, true)
            .map_err(|_| Error::Failed("BRepBndLib::Add"))?;
        let length = feature_box.square_extent().sqrt();
        let mut extended = IndexedDataMapOfShape::new();
        let mut closed: Vec<HSurface> = Vec::new();
        for f in adjacent.iter() {
            let mut f_ext = extend_face(&Face::try_from(f.clone())?, length, [true; 4])?;
            if let Some(s) = bt::surface(&f_ext).0.filter(|s| s.is_u_closed() || s.is_v_closed()) {
                if closed.iter().any(|c| Arc::ptr_eq(c, &s)) {
                    f_ext = Face::try_from(Copy::new(f_ext.as_shape(), true)?.shape()?.clone())?;
                } else {
                    closed.push(s);
                }
            }
            self.history.add_modified(f, &f_ext);
            extended.add(f, f_ext);
        }
        Ok(extended)
    }

    /// Cuts the extended faces with each other, and then each with the borders of its original face.
    fn trim_extended_faces(&mut self, extended: &IndexedDataMapOfShape<Face>) -> Result<()> {
        let mut gf_inter = Builder::new();
        extended.values().iter().for_each(|f| gf_inter.add_argument(f.as_shape().clone()));
        gf_inter.set_run_parallel(self.run_parallel);
        let int_result = if gf_inter.arguments().len() > 1 {
            gf_inter.perform();
            if gf_inter.has_errors() {
                return Ok(());
            }
            if let Some(h) = gf_inter.history() {
                self.history.merge(h);
            }
            gf_inter.shape().clone()
        } else {
            gf_inter.arguments().first().cloned().unwrap_or_default()
        };
        let mut ef_ext_map = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(&int_result, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_ext_map);
        let mut feature_edges = IndexedMapOfShape::new();
        map_shapes(&self.feature, ShapeEnum::Edge, &mut feature_edges);
        for (f_original, f_ext) in extended.iter() {
            self.trim_face(f_ext, &Face::try_from(f_original.clone())?, &feature_edges, &ef_ext_map, &gf_inter)?;
        }
        Ok(())
    }

    fn trim_face(
        &mut self,
        f_ext: &Face,
        f_original: &Face,
        feature_edges: &IndexedMapOfShape,
        ef_ext_map: &IndexedDataMapOfShapeListOfShape,
        gf_inter: &Builder,
    ) -> Result<()> {
        // The outer border of the extended face. Pieces of the face that reach it are not wanted.
        let mut ext_edges = MapOfShape::new();
        for e in edges(f_ext.as_shape())? {
            if bt::degenerated(&e) || bt::is_closed_on_face(&e, f_ext) {
                continue;
            }
            for e_im in take_modified(e.as_shape(), gf_inter) {
                let faces = ef_ext_map.seek(&e_im).ok_or(Error::Failed("BOPAlgo_RemoveFeatures: an edge without a face"))?;
                if faces.len() == 1 {
                    ext_edges.add(&e_im);
                }
            }
        }

        let mut gf_trim = Builder::new();
        gf_trim.set_arguments(take_modified(f_ext.as_shape(), gf_inter));
        let mut edges_to_check_ori = MapOfShape::new();
        for e in edges(f_original.as_shape())? {
            if feature_edges.contains(e.as_shape()) {
                continue;
            }
            gf_trim.add_argument(e.as_shape().clone());
            if !bt::degenerated(&e)
                && !bt::is_closed_on_face(&e, f_original)
                && !edges_to_check_ori.add(e.as_shape())
            {
                edges_to_check_ori.remove(e.as_shape());
            }
        }
        // The faces are not cut with each other again.
        gf_trim.set_glue(GlueEnum::Shift);
        gf_trim.set_run_parallel(self.run_parallel);
        gf_trim.set_non_destructive(true);
        gf_trim.perform();
        if gf_trim.has_errors() {
            return Ok(());
        }

        let splits = gf_trim.shape().clone();
        let mut trimmed: Vec<Shape> = Explorer::find(&splits, ShapeEnum::Face)
            .filter(|sp| !Explorer::find(sp, ShapeEnum::Edge).any(|e| ext_edges.contains(&e)))
            .collect();
        if trimmed.len() > 1 {
            let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
            for f in &trimmed {
                map_shapes_and_ancestors(f, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
            }
            let (mut to_avoid, valid) = find_extra_shapes(&ef_map, &edges_to_check_ori, &mut gf_trim)?;
            if trimmed.len() as i64 - to_avoid.extent() as i64 > 1 {
                // Of blocks that do not hang together only those with a valid face are taken.
                let left: Vec<Shape> = trimmed.iter().filter(|f| !to_avoid.contains(f)).cloned().collect();
                let blocks = tools::make_connexity_blocks_compounds(&compound(&left)?, ShapeEnum::Edge, ShapeEnum::Face);
                if blocks.len() > 1 {
                    for cb in blocks.iter().filter(|cb| !topods::Iterator::of(cb).any(|f| valid.contains(&f))) {
                        topods::Iterator::of(cb).for_each(|f| {
                            to_avoid.add(&f);
                        });
                    }
                }
            }
            trimmed.retain(|f| !to_avoid.contains(f));
        } else if trimmed.is_empty() {
            trimmed = Explorer::find(&splits, ShapeEnum::Face).collect();
        }
        if !trimmed.is_empty() {
            remove_internal_wires(&trimmed, &mut Vec::new())?;
            self.faces.add(f_original.as_shape(), trimmed.clone());
        }

        if let Some(h) = gf_trim.history() {
            self.history.merge(h);
        }
        let mut in_result = IndexedMapOfShape::new();
        trimmed.iter().for_each(|f| map_shapes_all(f, &mut in_result, true, true));
        let mut removed = History::new();
        make_removed(&[splits], &mut removed, &in_result);
        self.history.merge(&removed);
        Ok(())
    }
}

fn compound(shapes: &[Shape]) -> Result<Shape> {
    let c = BRepBuilder.make_compound().into_shape();
    shapes.iter().try_for_each(|s| BRepBuilder.add(&c, s))?;
    Ok(c)
}

fn edges(s: &Shape) -> Result<Vec<Edge>> {
    Explorer::find(s, ShapeEnum::Edge).map(|e| Ok(Edge::try_from(e)?)).collect()
}

/// `MakeRemoved`: all shapes of the list are removed in the history, but for those of `keep`.
fn make_removed(shapes: &[Shape], history: &mut History, keep: &IndexedMapOfShape) {
    let mut m = IndexedMapOfShape::new();
    shapes.iter().for_each(|s| map_shapes_all(s, &mut m, true, true));
    for s in m.iter().filter(|s| !keep.contains(s) && History::is_supported_type(s)) {
        history.remove(s);
    }
}

/// `FindInternals`: the internal shapes of a face or a solid, and the parts of it that have some.
fn find_internals(s: &Shape, internals: &mut Vec<Shape>) {
    let is_internal = |s: &Shape| s.orientation() == Orientation::Internal;
    internals.extend(topods::Iterator::of(s).filter(|ss| is_internal(ss) || topods::Iterator::of(ss).any(|x| is_internal(&x))));
}

fn remove_internal_wires(shapes: &[Shape], removed: &mut Vec<Shape>) -> Result<()> {
    for f in shapes.iter().flat_map(|s| Explorer::find(s, ShapeEnum::Face)) {
        let mut wires = Vec::new();
        find_internals(&f, &mut wires);
        if !wires.is_empty() {
            f.set_free(true);
            wires.iter().try_for_each(|w| BRepBuilder.remove(&f, w))?;
            f.set_free(false);
            removed.extend(wires);
        }
    }
    Ok(())
}

/// `GetValidSolids`: the solids of the result without those that fill holes of the original shape or that consist of
/// faces beside the feature only.
fn get_valid_solids(
    mv: &mut Builder,
    orig: &OriginalFaces,
    orig_faces: &Shape,
    nb_sol: usize,
    removed_shapes: &mut Vec<Shape>,
) -> Result<Vec<Shape>> {
    let mut lsr: Vec<Shape> = Explorer::find(mv.shape(), ShapeEnum::Solid).collect();
    if lsr.len() > nb_sol {
        let mut fs_map = IndexedDataMapOfShapeListOfShape::new();
        map_shapes_and_ancestors(mv.shape(), ShapeEnum::Face, ShapeEnum::Solid, &mut fs_map);
        let (to_avoid, _) = find_extra_shapes(&fs_map, &orig.to_check_ori, mv)?;
        lsr.retain(|s| !to_avoid.contains(s));
    }
    if lsr.len() > nb_sol {
        avoid_extra_shared_faces(&mut lsr, &orig.shared_faces, mv, removed_shapes);
    }
    if lsr.len() > nb_sol {
        let mut orig_faces_res = MapOfShape::new();
        for f in Explorer::find(orig_faces, ShapeEnum::Face) {
            take_modified(&f, mv).iter().for_each(|s| {
                orig_faces_res.add(s);
            });
        }
        lsr.retain(|s| {
            let of_original = Explorer::find(s, ShapeEnum::Face).any(|f| orig_faces_res.contains(&f));
            if !of_original {
                removed_shapes.push(s.clone());
            }
            of_original
        });
    }
    Ok(lsr)
}

/// `FindExtraShapes`: looks which shapes hold the images of the shapes to check in the wrong orientation, and so may fill
/// a hole of the original shape. Gives those to avoid and the valid ones.
fn find_extra_shapes(
    connections: &IndexedDataMapOfShapeListOfShape,
    to_check_ori: &MapOfShape,
    builder: &mut Builder,
) -> Result<(MapOfShape, MapOfShape)> {
    let (mut to_avoid, mut valid) = (MapOfShape::new(), MapOfShape::new());
    for s in to_check_ori.iter() {
        for s_im in take_modified(s, builder) {
            for to_validate in connections.seek(&s_im).map_or(&[][..], Vec::as_slice) {
                if valid.contains(to_validate) {
                    continue;
                }
                let in_shape = Explorer::find(to_validate, s_im.shape_type())
                    .find(|x| x.is_same(&s_im))
                    .ok_or(Error::Failed("BOPAlgo_RemoveFeatures: FindShape"))?;
                if tools::is_split_to_reverse(&in_shape, s, &mut builder.context).0 {
                    to_avoid.add(to_validate);
                } else {
                    valid.add(to_validate);
                }
            }
        }
    }
    valid.iter().for_each(|s| {
        to_avoid.remove(s);
    });
    Ok((to_avoid, valid))
}

/// `AvoidExtraSharedFaces`: faces between two solids that were not there before are left out, and the solids are built
/// without them.
fn avoid_extra_shared_faces(solids: &mut Vec<Shape>, shared: &[Shape], builder: &Builder, extra_faces: &mut Vec<Shape>) {
    let mut shared_splits = MapOfShape::new();
    for s in shared.iter().flat_map(|s| take_modified(s, builder)) {
        shared_splits.add(&s);
    }
    let mut fs_map = IndexedDataMapOfShapeListOfShape::new();
    for s in solids.iter() {
        map_shapes_and_ancestors(s, ShapeEnum::Face, ShapeEnum::Solid, &mut fs_map);
    }
    let (arguments, extra): (Vec<Shape>, Vec<Shape>) = solids
        .iter()
        .flat_map(|s| Explorer::find(s, ShapeEnum::Face))
        .partition(|f| fs_map.seek(f).is_none_or(|l| l.len() != 2) || shared_splits.contains(f));
    if extra.is_empty() {
        return;
    }
    let mut bs = BuilderSolid::new();
    bs.set_avoid_internal_shapes(true);
    bs.set_shapes(arguments);
    bs.perform();
    if !bs.has_errors() {
        *solids = bs.areas().to_vec();
        extra_faces.extend(extra);
    }
}

/// `FillSolidsHistory`: what became of the solids. A solid that has kept all its faces takes its place in the result again.
fn solids_history(
    sol_in: &IndexedMapOfShape,
    solids: &mut [Shape],
    adj_faces: &IndexedDataMapOfShapeListOfShape,
    builder: &mut Builder,
) -> History {
    let mut h = History::new();
    for s_in in sol_in.iter() {
        let Some(k) = find_solid(s_in, solids, adj_faces, builder) else {
            h.remove(s_in);
            continue;
        };
        let (mut st_in, mut st_out) = (ShapeSet::new(), ShapeSet::new());
        st_in.add(s_in, ShapeEnum::Face);
        st_out.add(&solids[k], ShapeEnum::Face);
        if st_in.is_equal(&st_out) {
            // The first of the same solids.
            let first = solids.iter().position(|s| s.is_same(&solids[k])).unwrap_or(k);
            solids[first] = s_in.clone();
        } else {
            h.add_modified(s_in, &solids[k]);
        }
    }
    h
}

/// `TakeModified`: the images of a shape, or the shape when it is as it was.
fn take_modified(s: &Shape, builder: &Builder) -> Vec<Shape> {
    let modified = builder.modified(s);
    if modified.is_empty() && !builder.is_deleted(s) {
        vec![s.clone()]
    } else {
        modified.to_vec()
    }
}

/// `FindSolid`: which of the solids is the image of `s_in`. It has an image of one of its faces, turned the same way.
fn find_solid(
    s_in: &Shape,
    solids: &[Shape],
    adj_faces: &IndexedDataMapOfShapeListOfShape,
    builder: &mut Builder,
) -> Option<usize> {
    for fs in Explorer::find(s_in, ShapeEnum::Face) {
        let mut images = MapOfShape::new();
        let of_face = adj_faces.seek(&fs).map_or(std::slice::from_ref(&fs), Vec::as_slice);
        for f in of_face.iter().flat_map(|f| take_modified(f, builder)) {
            images.add(&f);
        }
        for (k, sol) in solids.iter().enumerate() {
            for f in Explorer::find(sol, ShapeEnum::Face).filter(|f| images.contains(f)) {
                if !tools::is_split_to_reverse(&f, &fs, &mut builder.context).0 {
                    return Some(k);
                }
            }
        }
    }
    None
}
