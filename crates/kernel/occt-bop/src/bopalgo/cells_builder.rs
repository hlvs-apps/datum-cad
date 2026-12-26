// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_CellsBuilder.{hxx,cxx}`.

use std::collections::{HashMap, HashSet};

use occt_bopds::{GlueEnum, PaveFiller};
use occt_shapeupgrade::UnifySameDomain;
use occt_topo::nc_map::{IntMap, IntSet};
use occt_topo::top_exp::{map_shapes, map_shapes_and_ancestors};
use occt_topo::{
    Builder as BRepBuilder, Explorer, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape, Orientation, Shape,
    ShapeEnum,
};

use crate::bopalgo::bop::type_to_explore;
use crate::bopalgo::builder::Builder;
use crate::bopalgo::builder_solid::BuilderSolid;
use crate::error::{BopAlertKind, BopReport};
use crate::history::History;
use crate::shape_ext::{IndexedDataMap, ShapeExt, ShapeKey};
use crate::tools;

/// Selective cell-based Boolean builder (`BOPAlgo_CellsBuilder`).
pub struct CellsBuilder {
    pub(crate) builder: Builder,
    all_parts: Shape,
    index: IndexedDataMap<ShapeKey, Vec<Shape>>,
    materials: IntMap<Vec<Shape>>,
    shape_material: HashMap<ShapeKey, i32>,
    map_modified: HashMap<ShapeKey, Shape>,
}

impl Default for CellsBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl CellsBuilder {
    pub fn new() -> Self {
        Self {
            builder: Builder::new(),
            all_parts: Shape::default(),
            index: IndexedDataMap::new(),
            materials: IntMap::new(),
            shape_material: HashMap::new(),
            map_modified: HashMap::new(),
        }
    }

    pub fn clear(&mut self) {
        self.builder.clear();
        self.all_parts = Shape::default();
        self.index.clear();
        self.materials.clear();
        self.shape_material.clear();
        self.map_modified.clear();
    }

    pub fn add_argument(&mut self, s: Shape) {
        self.builder.add_argument(s);
    }

    pub fn set_arguments(&mut self, ls: Vec<Shape>) {
        self.builder.set_arguments(ls);
    }

    pub fn arguments(&self) -> &[Shape] {
        self.builder.arguments()
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.builder.set_run_parallel(flag);
    }

    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.builder.set_fuzzy_value(fuzz);
    }

    pub fn set_non_destructive(&mut self, flag: bool) {
        self.builder.set_non_destructive(flag);
    }

    pub fn set_glue(&mut self, glue: GlueEnum) {
        self.builder.set_glue(glue);
    }

    pub fn set_to_fill_history(&mut self, flag: bool) {
        self.builder.set_to_fill_history(flag);
    }

    pub fn get_all_parts(&self) -> &Shape {
        &self.all_parts
    }

    pub fn shape(&self) -> &Shape {
        self.builder.shape()
    }

    pub fn report(&self) -> &BopReport {
        self.builder.report()
    }

    pub fn has_errors(&self) -> bool {
        self.builder.has_errors()
    }

    pub fn has_warnings(&self) -> bool {
        self.builder.has_warnings()
    }

    pub fn modified(&self, s: &Shape) -> &[Shape] {
        self.builder.modified(s)
    }

    pub fn generated(&self, s: &Shape) -> &[Shape] {
        self.builder.generated(s)
    }

    pub fn is_deleted(&self, s: &Shape) -> bool {
        self.builder.is_deleted(s)
    }

    pub fn history(&mut self) -> Option<&History> {
        self.builder.history()
    }

    pub fn perform(&mut self) {
        self.builder.report.clear();
        let mut pf = PaveFiller::new();
        pf.set_arguments(self.builder.arguments.clone());
        pf.set_run_parallel(self.builder.run_parallel);
        pf.set_fuzzy_value(self.builder.fuzzy_value);
        pf.set_non_destructive(self.builder.non_destructive);
        pf.set_glue(self.builder.glue);
        pf.set_use_obb(self.builder.use_obb);
        pf.perform();
        self.perform_with_filler(pf);
    }

    pub fn perform_with_filler(&mut self, pf: PaveFiller) {
        let is_history = self.builder.has_history();
        self.builder.set_to_fill_history(false);
        self.builder.perform_with_filler(pf);
        if self.has_errors() {
            self.builder.set_to_fill_history(is_history);
            return;
        }
        self.index_parts();
        self.remove_all_from_result();
        self.builder.set_to_fill_history(is_history);
    }

    fn index_parts(&mut self) {
        let bb = BRepBuilder;
        let all_parts = bb.make_compound().into_shape();
        let mut fence: HashSet<ShapeKey> = HashSet::new();
        let mut dims = IntSet::new();

        for s in &self.builder.arguments {
            let mut sub_s = Vec::new();
            tools::treat_compound(s, &mut sub_s, None);
            for ss in &sub_s {
                let idim = tools::dimension(ss);
                dims.insert(idim);
                let mut exp = Explorer::find(ss, type_to_explore(idim));
                while exp.more() {
                    occt_parallel::tick();
                    let st = exp.current().clone();
                    exp.next();
                    let stk = ShapeKey(st.clone());
                    if let Some(im) = self.builder.images.get(&stk) {
                        for st_im in im {
                            self.index
                                .entry_or_default(ShapeKey(st_im.clone()))
                                .push(s.clone());
                            if fence.insert(ShapeKey(st_im.clone())) {
                                let _ = bb.add(&all_parts, st_im);
                            }
                        }
                    } else {
                        self.index.entry_or_default(stk.clone()).push(s.clone());
                        if fence.insert(stk) {
                            let _ = bb.add(&all_parts, &st);
                        }
                    }
                }
            }
        }

        self.all_parts = all_parts;
        if dims.len() == 1 {
            return;
        }

        let nb_s = self.index.len();
        for i in 0..nb_s {
            let (sp, ls_or) = {
                let (k, v) = self.index.get_index(i).unwrap();
                (k.0.clone(), v.clone())
            };
            let i_type = tools::dimension(&sp);
            for &k in &dims {
                if k >= i_type {
                    continue;
                }
                let mut exp = Explorer::find(&sp, type_to_explore(k));
                while exp.more() {
                    occt_parallel::tick();
                    let ss = ShapeKey(exp.current().clone());
                    exp.next();
                    if !self.index.contains_key(&ss) {
                        self.index.add(ss, ls_or.clone());
                        continue;
                    }
                    let entry = self.index.entry_or_default(ss);
                    for s_or in &ls_or {
                        if !entry.iter().any(|x| x.is_same(s_or)) {
                            entry.push(s_or.clone());
                        }
                    }
                }
            }
        }
    }

    pub fn add_to_result(
        &mut self,
        to_take: &[Shape],
        to_avoid: &[Shape],
        material: i32,
        update: bool,
    ) {
        let parts = self.find_parts(to_take, to_avoid);
        if parts.is_empty() {
            return;
        }
        let bb = BRepBuilder;
        let mut res_parts: HashSet<ShapeKey> = self
            .builder
            .shape_state
            .shape
            .children(true, true)
            .into_iter()
            .map(ShapeKey)
            .collect();
        let mut changed = false;
        for part in &parts {
            let pk = ShapeKey(part.clone());
            if res_parts.insert(pk.clone()) && !self.shape_material.contains_key(&pk) {
                let _ = bb.add(&self.builder.shape_state.shape, part);
                changed = true;
            }
        }
        if material != 0 {
            let mut lsp = Vec::new();
            for part in &parts {
                let pk = ShapeKey(part.clone());
                if let std::collections::hash_map::Entry::Vacant(e) =
                    self.shape_material.entry(pk)
                {
                    e.insert(material);
                    lsp.push(part.clone());
                }
            }
            if !lsp.is_empty() {
                self.materials.or_default(material).extend(lsp);
            }
        }
        if !update {
            if changed {
                self.builder
                    .prepare_history_with_modified(Some(&self.map_modified));
            }
        } else {
            self.remove_internal_boundaries();
        }
    }

    pub fn add_all_to_result(&mut self, material: i32, update: bool) {
        self.shape_material.clear();
        self.materials.clear();
        self.map_modified.clear();
        self.builder.shape_state.shape = self.all_parts.clone();
        if material != 0 {
            let mut list = Vec::new();
            for part in self.all_parts.children(true, true) {
                self.shape_material.insert(ShapeKey(part.clone()), material);
                list.push(part);
            }
            self.materials.insert(material, list);
        }
        if !update {
            self.builder
                .prepare_history_with_modified(Some(&self.map_modified));
        } else {
            self.remove_internal_boundaries();
        }
    }

    pub fn remove_from_result(&mut self, to_take: &[Shape], to_avoid: &[Shape]) {
        let parts = self.find_parts(to_take, to_avoid);
        if parts.is_empty() {
            return;
        }
        let mut to_remove: HashSet<ShapeKey> = HashSet::new();
        for part in &parts {
            let pk = ShapeKey(part.clone());
            to_remove.insert(pk.clone());
            if let Some(mat) = self.shape_material.remove(&pk) {
                if let Some(lsm) = self.materials.get_mut(&mat) {
                    if let Some(pos) = lsm.iter().position(|x| x.is_same(part)) {
                        lsm.remove(pos);
                    }
                }
            }
        }

        let bb = BRepBuilder;
        let result = bb.make_compound().into_shape();
        let mut changed = false;

        for s in self.builder.shape_state.shape.children(true, true) {
            let t = s.shape_type();
            if !matches!(t, ShapeEnum::Wire | ShapeEnum::Shell | ShapeEnum::CompSolid) {
                if to_remove.contains(&ShapeKey(s.clone())) {
                    changed = true;
                } else {
                    let _ = bb.add(&result, &s);
                }
            } else {
                let sc = bb.make_compound().into_shape();
                let mut not_empty = false;
                for ss in s.children(true, true) {
                    if to_remove.contains(&ShapeKey(ss.clone())) {
                        changed = true;
                    } else {
                        not_empty = true;
                        let _ = bb.add(&sc, &ss);
                    }
                }
                if not_empty {
                    make_typed_containers(&sc, &result);
                }
            }
        }

        if changed {
            self.builder.shape_state.shape = result;
            self.builder
                .prepare_history_with_modified(Some(&self.map_modified));
        }
    }

    pub fn remove_all_from_result(&mut self) {
        let bb = BRepBuilder;
        self.builder.shape_state.shape = bb.make_compound().into_shape();
        self.materials.clear();
        self.shape_material.clear();
        self.map_modified.clear();
        self.builder
            .prepare_history_with_modified(Some(&self.map_modified));
    }

    pub fn remove_internal_boundaries(&mut self) {
        if self.materials.is_empty() {
            return;
        }
        let bb = BRepBuilder;
        let result = bb.make_compound().into_shape();
        let mut changed = false;

        // Edges and faces are joined after the loop, those of all materials at once.
        let mut to_unify: [Vec<Shape>; 2] = Default::default();
        let mut to_keep: [MapOfShape; 2] = Default::default();
        let materials: Vec<i32> = self.materials.keys().copied().collect();
        for mat in materials {
            let mut ls = self.materials.get(&mat).cloned().unwrap_or_default();
            let Some(first) = ls.first() else { continue };
            let first_t = first.shape_type();
            if ls.len() == 1 && !matches!(first_t, ShapeEnum::Wire | ShapeEnum::Shell | ShapeEnum::CompSolid) {
                let _ = bb.add(&result, first);
                continue;
            }
            if let Some(other) = ls.iter().find(|s| s.shape_type() != first_t) {
                self.builder.report.add_warning_with_shapes(BopAlertKind::RemovalOfIBForMDimShapes, &[first, other]);
            } else if first_t == ShapeEnum::Edge || first_t == ShapeEnum::Face {
                let k = (first_t == ShapeEnum::Face) as usize;
                collect_material_boundaries(&ls, &mut to_keep[k]);
                to_unify[k].append(&mut ls);
                continue;
            } else {
                let (removed, ls_new) = self.remove_internals_solids(&ls);
                if removed {
                    changed = true;
                    for s in &ls_new {
                        self.shape_material.insert(ShapeKey(s.clone()), mat);
                    }
                    self.materials.insert(mat, ls_new.clone());
                }
                ls = ls_new;
            }
            for s in &ls {
                let _ = bb.add(&result, s);
            }
        }
        for (ls, keep) in to_unify.iter().zip(&to_keep) {
            let (removed, ls_new) = self.remove_internals_edges_or_faces(ls, keep);
            changed |= removed;
            for s in &ls_new {
                let _ = bb.add(&result, s);
            }
        }

        if changed {
            for s in self.builder.shape_state.shape.children(true, true) {
                if self.shape_material.contains_key(&ShapeKey(s.clone())) {
                    continue;
                }
                let t = s.shape_type();
                if !matches!(t, ShapeEnum::Wire | ShapeEnum::Shell | ShapeEnum::CompSolid) {
                    let _ = bb.add(&result, &s);
                } else {
                    let sc = bb.make_compound().into_shape();
                    let mut empty = true;
                    let mut sc_changed = false;
                    for ss in s.children(true, true) {
                        if !self.shape_material.contains_key(&ShapeKey(ss.clone())) {
                            let _ = bb.add(&sc, &ss);
                            empty = false;
                        } else {
                            sc_changed = true;
                        }
                    }
                    if !empty {
                        if sc_changed {
                            make_typed_containers(&sc, &result);
                        } else {
                            let _ = bb.add(&result, &s);
                        }
                    }
                }
            }
            self.builder.shape_state.shape = result;
            self.builder
                .prepare_history_with_modified(Some(&self.map_modified));
        }
    }

    /// `RemoveInternals` for edges or for faces: those that lie on the same curve or surface become one.
    fn remove_internals_edges_or_faces(&mut self, ls: &[Shape], keep: &MapOfShape) -> (bool, Vec<Shape>) {
        if ls.len() < 2 {
            return (false, ls.to_vec());
        }
        let of_type = ls[0].shape_type();
        let faces = of_type == ShapeEnum::Face;
        let container = tools::make_container(if faces { ShapeEnum::Shell } else { ShapeEnum::Wire });
        for s in ls {
            let _ = BRepBuilder.add(&container, s);
        }
        let mut unifier = UnifySameDomain::from_shape(container.clone(), !faces, faces, false);
        keep.iter().for_each(|s| unifier.keep_shape(s));
        let ls_new: Vec<Shape> =
            if unifier.build().is_ok() { Explorer::find(unifier.shape(), of_type).collect() } else { Vec::new() };
        if ls_new.is_empty() {
            let kind = if faces { BopAlertKind::RemovalOfIBForFacesFailed } else { BopAlertKind::RemovalOfIBForEdgesFailed };
            self.builder.report.add_warning_with_shape(kind, container);
            return (false, ls.to_vec());
        }
        let mut parts = IndexedMapOfShape::new();
        for t in [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face] {
            map_shapes(&container, t, &mut parts);
        }
        let mut removed = false;
        for ss in parts.iter() {
            let key = ShapeKey(ss.clone());
            let material = self.shape_material.get(&key).copied();
            for su in unifier.history().modified(ss) {
                self.map_modified.insert(key.clone(), su.clone());
                removed = true;
                if let Some(m) = material {
                    self.shape_material.entry(ShapeKey(su.clone())).or_insert(m);
                }
            }
        }
        (removed, ls_new)
    }

    /// `RemoveInternals` for solids: solids that share a face become one without it.
    fn remove_internals_solids(&mut self, ls: &[Shape]) -> (bool, Vec<Shape>) {
        if ls.len() < 2 {
            return (false, ls.to_vec());
        }
        let bb = BRepBuilder;
        let solids_c = bb.make_compound().into_shape();
        for s in ls {
            let _ = bb.add(&solids_c, s);
        }
        let lcbs =
            tools::make_connexity_blocks_compounds(&solids_c, ShapeEnum::Face, ShapeEnum::Solid);
        let mut ls_new = Vec::new();
        let mut removed = false;

        for cb in lcbs {
            let cb_solids = cb.children(true, true);
            let mut dm_fs: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
            let mut ls_int: Vec<Shape> = Vec::new();

            for sol in &cb_solids {
                for si in sol.children(true, true) {
                    if si.orientation() == Orientation::Internal {
                        ls_int.push(si);
                    } else {
                        for f in si.children(true, true) {
                            dm_fs
                                .entry_or_default(ShapeKey(f))
                                .push(sol.clone());
                        }
                    }
                }
            }

            let unique_faces: Vec<Shape> = (0..dm_fs.len())
                .filter_map(|i| {
                    let (fk, lsols) = dm_fs.get_index(i).unwrap();
                    if lsols.len() == 1 {
                        Some(fk.0.clone())
                    } else {
                        None
                    }
                })
                .collect();

            if unique_faces.len() == dm_fs.len() {
                ls_new.extend(cb_solids);
                continue;
            }

            let mut bs = BuilderSolid::new();
            bs.set_shapes(unique_faces.clone());
            bs.perform();
            if bs.has_errors() || bs.areas().len() != 1 {
                let uf_c = bb.make_compound().into_shape();
                for f in &unique_faces {
                    let _ = bb.add(&uf_c, f);
                }
                self.builder
                    .report
                    .add_warning_with_shape(BopAlertKind::RemovalOfIBForSolidsFailed, uf_c);
                ls_new.extend(cb_solids);
                continue;
            }

            self.builder.report.merge(bs.report());
            let s_new = bs.areas()[0].clone();
            s_new.set_free(true);
            for si in &ls_int {
                let _ = bb.add(&s_new, si);
            }
            s_new.set_free(false);
            ls_new.push(s_new.clone());
            removed = true;
            for sol in &cb_solids {
                self.map_modified.insert(ShapeKey(sol.clone()), s_new.clone());
            }
        }
        (removed, ls_new)
    }

    fn find_parts(&self, to_take: &[Shape], to_avoid: &[Shape]) -> Vec<Shape> {
        if to_take.is_empty() {
            return Vec::new();
        }
        let avoid_set: HashSet<ShapeKey> = to_avoid.iter().map(|s| ShapeKey(s.clone())).collect();
        let take_set: HashSet<ShapeKey> = to_take.iter().map(|s| ShapeKey(s.clone())).collect();
        let nb_s = take_set.len();

        let mut dim_min = 10;
        let mut s_min = None;
        for s in to_take {
            let d = tools::dimension(s);
            if d < dim_min {
                dim_min = d;
                s_min = Some(s);
            }
        }
        let Some(s_min) = s_min else {
            return Vec::new();
        };

        let mut out = Vec::new();
        let mut exp = Explorer::find(s_min, type_to_explore(dim_min));
        while exp.more() {
            occt_parallel::tick();
            let st = exp.current().clone();
            exp.next();
            let im = self
                .builder
                .images
                .get(&ShapeKey(st.clone()))
                .cloned()
                .unwrap_or_else(|| vec![st]);
            for part in im {
                let Some(ls) = self.index.get(&ShapeKey(part.clone())) else {
                    continue;
                };
                if ls.len() < nb_s {
                    continue;
                }
                if ls.iter().any(|s| avoid_set.contains(&ShapeKey(s.clone()))) {
                    continue;
                }
                let ms: HashSet<ShapeKey> = ls.iter().map(|s| ShapeKey(s.clone())).collect();
                if to_take.iter().all(|s| ms.contains(&ShapeKey(s.clone()))) {
                    out.push(part);
                }
            }
        }
        out
    }

    pub fn make_containers(&mut self) {
        let bb = BRepBuilder;
        let result = bb.make_compound().into_shape();
        let mut ls: [Vec<Shape>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        for s in self.builder.shape_state.shape.children(true, true) {
            let idim = tools::dimension(&s);
            if idim <= 0 {
                let _ = bb.add(&result, &s);
            } else {
                ls[(idim - 1) as usize].push(s);
            }
        }
        for group in &ls {
            if group.is_empty() {
                continue;
            }
            let c = bb.make_compound().into_shape();
            for s in group {
                let _ = bb.add(&c, s);
            }
            make_typed_containers(&c, &result);
        }
        self.builder.shape_state.shape = result;
    }
}

fn make_typed_containers(sc: &Shape, result: &Shape) {
    let part_type = type_to_explore(tools::dimension(sc));
    let (container_type, conn_type) = match part_type {
        ShapeEnum::Edge => (ShapeEnum::Wire, ShapeEnum::Vertex),
        ShapeEnum::Face => (ShapeEnum::Shell, ShapeEnum::Edge),
        ShapeEnum::Solid => (ShapeEnum::CompSolid, ShapeEnum::Face),
        _ => return,
    };
    let bb = BRepBuilder;
    let blocks = tools::make_connexity_blocks_compounds(sc, conn_type, part_type);
    for cb in blocks {
        let mut cont = tools::make_container(container_type);
        for s in Explorer::find(&cb, part_type) {
            let _ = bb.add(&cont, &s);
        }
        if container_type == ShapeEnum::Shell {
            tools::orient_faces_on_shell(&mut cont);
        }
        let _ = bb.add(result, &cont);
    }
}

/// The edges of faces, or the vertices of edges, that only one of the shapes has.
fn collect_material_boundaries(ls: &[Shape], keep: &mut MapOfShape) {
    let of_type = ls[0].shape_type();
    let sub_type = if of_type == ShapeEnum::Face { ShapeEnum::Edge } else { ShapeEnum::Vertex };
    let mut m = IndexedDataMapOfShapeListOfShape::new();
    for s in ls {
        map_shapes_and_ancestors(s, sub_type, of_type, &mut m);
    }
    for (s, _) in m.iter().filter(|(_, of)| of.len() == 1) {
        keep.add(s);
    }
}
