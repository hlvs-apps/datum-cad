// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_6.cxx` (OCCT 8.0.2), second part: what `MakeBlocks` does after the section edges are
//! there. They are intersected with each other (`PostTreatFF`), and the edges, faces and vertices that they touch are
//! brought up to date.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use std::collections::{HashMap, HashSet};

use occt_bnd::BndBox;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_extrema2::brep_bnd;
use occt_gp::precision;
use occt_inttools::EdgeFace;
use occt_topo::brep::tool as bt;
use occt_topo::nc_map::{IntMap, IntSet};
use occt_topo::{Builder, Edge, IndexedDataMapOfShape, IndexedMapOfShape, MapOfShape, Shape, ShapeEnum, Vertex};

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopalgo::pave_filler_6::remove_used_vertices;
use crate::bopalgo::tools::AlgoToolsBOP;
use crate::bopds::{CommonBlockHandle, CoupleOfPaveBlocks, IndexedPbSet, Pair, Pave, PaveBlockHandle, ShapeInfo};
use crate::boptools::box_tree::BoxTree;
use crate::boptools::AlgoTools;
use crate::error::{Error, Result};
use crate::shape_ext::ShapeExt;

/// The lists that `MakeBlocks` fills on its way.
#[derive(Default)]
pub(crate) struct Section {
    /// `aMSCPB`: the new vertices and section edges, and the edges that stand in for one, with where they belong.
    pub(crate) shapes: IndexedDataMapOfShape<CoupleOfPaveBlocks>,
    /// `aMVI`: the vertices of all of them.
    pub(crate) vertices: MapOfShape,
    /// `aPBFacesMap`: the faces that an existing edge has to be put into.
    pub(crate) pb_faces: HashMap<u64, Vec<i32>>,
}

impl Section {
    pub(crate) fn add_face_of(&mut self, pb: &PaveBlockHandle, nf: i32) {
        let faces = self.pb_faces.entry(pb.id()).or_default();
        if !faces.contains(&nf) {
            faces.push(nf);
        }
    }
}

/// `aDMExEdges`: what the existing edges have been split into, by their pave block.
pub(crate) type ExistingEdges = HashMap<u64, Vec<PaveBlockHandle>>;

/// Appends a vertex with its box (`BRepBndLib::Add` and the gap `Precision::Confusion()`).
pub(crate) fn append_vertex(pf: &mut PaveFiller, v: &Shape) -> Result<i32> {
    let mut bx = BndBox::new();
    brep_bnd::add(v, &mut bx)?;
    bx.set_gap(bx.get_gap() + precision::confusion());
    let mut si = ShapeInfo::new();
    si.set_shape_type(ShapeEnum::Vertex);
    si.set_shape(v.clone());
    si.set_box(bx);
    Ok(pf.ds_mut().append_shape_info(si))
}

/// Two vertices that are to become one are widened until they meet.
fn widen(verts: &[Vertex; 2]) -> Result<()> {
    let [a, b] = verts;
    let (tol1, tol2) = (bt::tolerance_vertex(a), bt::tolerance_vertex(b));
    let dist = bt::pnt(a).distance(&bt::pnt(b)) - (tol1 + tol2);
    if dist > 0.0 {
        Builder.update_vertex_tol(a, tol1 + dist / 2.0)?;
        Builder.update_vertex_tol(b, tol2 + dist / 2.0)?;
    }
    Ok(())
}

/// The vertices of each pair that lies in one argument go before all arguments, each as one of its own.
fn in_front(ls: &mut Vec<Shape>, pairs: &[[Vertex; 2]]) {
    let mut first: Vec<Shape> = Vec::new();
    for pair in pairs.iter().filter(|[a, b]| !a.as_shape().is_same(b.as_shape())) {
        if ls.iter().any(|x| pair.iter().all(|v| has_vertex(x, v))) {
            first.extend(pair.iter().map(|v| v.as_shape().clone()).filter(|v| !first.iter().any(|x| x.is_same(v))).collect::<Vec<_>>());
        }
    }
    if !first.is_empty() {
        ls.retain(|x| !first.iter().any(|v| v.is_same(x)));
        ls.splice(0..0, first);
    }
}

/// The ends of an edge that `pf` has not divided, if they cover all of it and are still two.
fn covered(pf: &PaveFiller, e: &Edge) -> Option<[Vertex; 2]> {
    let ds = pf.ds();
    let n = ds.index(e.as_shape());
    let [pb] = ds.has_pave_blocks(n).then(|| ds.pave_blocks(n))? else { return None };
    let pb = pb.borrow();
    if pb.has_shrunk_data() || pb.indices().0 == pb.indices().1 {
        return None;
    }
    let ends: Vec<Vertex> = e.as_shape().children(true, true).iter().filter_map(|v| v.as_vertex()).collect();
    <[Vertex; 2]>::try_from(ends).ok()
}

/// Whether `v` is a vertex of `s`, or of a shape inside it.
fn has_vertex(s: &Shape, v: &Vertex) -> bool {
    s.is_same(v.as_shape()) || s.children(true, true).iter().any(|x| has_vertex(x, v))
}

/// Appends a shape as it is; like OCCT, without a box.
fn append_shape(pf: &mut PaveFiller, s: &Shape) -> i32 {
    let mut si = ShapeInfo::new();
    si.set_shape_type(s.shape_type());
    si.set_shape(s.clone());
    pf.ds_mut().append_shape_info(si)
}

/// The number of a shape, which is appended if it has none.
fn index_or_append(pf: &mut PaveFiller, s: &Shape) -> i32 {
    match pf.ds().index(s) {
        i if i >= 0 => i,
        _ => append_shape(pf, s),
    }
}

/// `IndexedMap` of pave blocks taken apart: OCCT copies the map, clears it and fills it again.
fn taken(set: &mut IndexedPbSet) -> Vec<PaveBlockHandle> {
    let all = set.as_slice().to_vec();
    set.clear();
    all
}

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::ProcessExistingPaveBlocks` for a new section edge: the edges near it that belong to both
    /// faces, or lie so near the other face that they may meet the section edge, are intersected with it later.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn process_existing_pave_blocks(
        &mut self,
        i_int: usize,
        i_cur: usize,
        nf1: i32,
        nf2: i32,
        es: &Edge,
        mpb_on_in: &IndexedPbSet,
        pb_tree: &BoxTree,
        s: &mut Section,
        mpb: &mut HashSet<u64>,
    ) -> Result<()> {
        let mut box_es = BndBox::new();
        brep_bnd::add(es.as_shape(), &mut box_es)?;
        let tol_es = bt::tolerance_edge(es);
        for at in pb_tree.select(&box_es)? {
            let pbf = mpb_on_in.get(at as usize);
            if mpb.contains(&pbf.id()) {
                continue;
            }
            let (in1, in2) = (self.is_on_or_in(pbf, nf1), self.is_on_or_in(pbf, nf2));
            if in1 && in2 {
                mpb.insert(pbf.id());
                self.prepare_post_treat_ff(i_int, i_cur, pbf, s)?;
                continue;
            }
            let nf = if in1 { nf2 } else { nf1 };
            let (original, (t1, t2), ne) = {
                let b = pbf.borrow();
                (b.original_edge(), b.range(), b.edge())
            };
            let Some(list) = self.distances.get(&Pair::from_indices(original, nf)) else {
                continue;
            };
            let within = |a: f64, x: f64, b: f64| a <= x && x <= b;
            let dist = list
                .iter()
                .find(|d| {
                    within(t1, d.first, t2) || within(t1, d.last, t2) || within(d.first, t1, d.last) || within(d.first, t2, d.last)
                })
                .map(|d| d.distance);
            if let Some(dist) = dist.filter(|d| *d < f64::MAX) {
                if dist <= tol_es + bt::tolerance_edge(&self.edge(ne)?) {
                    mpb.insert(pbf.id());
                    self.prepare_post_treat_ff(i_int, i_cur, pbf, s)?;
                    s.add_face_of(pbf, nf);
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::ProcessExistingPaveBlocks` for the new vertices at the ends of the curves (`dmbv`): the
    /// edges on which one of them lies.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn process_existing_pave_blocks_on_bounds(
        &mut self,
        i_int: usize,
        nf1: i32,
        nf2: i32,
        mpb_on_in: &IndexedPbSet,
        pb_tree: &BoxTree,
        dmbv: &IntMap<Vec<i32>>,
        s: &mut Section,
        mpb: &mut HashSet<u64>,
    ) -> Result<()> {
        for (&ic, lbv) in dmbv {
            for &nv in lbv {
                let v = self.vertex(nv)?;
                if !s.vertices.contains(v.as_shape()) {
                    continue;
                }
                let bx = *self.ds().shape_info(nv).bnd_box();
                for at in pb_tree.select(&bx)? {
                    let pb = mpb_on_in.get(at as usize);
                    let (nv1, nv2) = pb.borrow().indices();
                    if nv1 == nv || nv2 == nv || mpb.contains(&pb.id()) {
                        continue;
                    }
                    let e = self.edge(pb.borrow().edge())?;
                    if self.context.compute_ve(&v, &e, self.options.fuzzy_value())?.0 != 0 {
                        continue;
                    }
                    mpb.insert(pb.id());
                    self.prepare_post_treat_ff(i_int, ic as usize, pb, s)?;
                    let (in1, in2) = (self.is_on_or_in(pb, nf1), self.is_on_or_in(pb, nf2));
                    if !in1 || !in2 {
                        s.add_face_of(pb, if in1 { nf2 } else { nf1 });
                    }
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::RemoveMicroSectionEdges`.
    pub(crate) fn remove_micro_section_edges(&mut self, s: &mut Section, micro_pb: &mut IndexedPbSet) -> Result<()> {
        let mut kept = IndexedDataMapOfShape::new();
        for (shape, cpb) in s.shapes.iter() {
            let mut micro = None;
            if let (Some(e), Some(pb)) = (shape.as_edge(), cpb.pave_block1()) {
                if !pb.borrow().has_edge() && AlgoTools::is_micro_edge(&e, false)? {
                    micro = Some(pb);
                }
            }
            match micro {
                None => {
                    kept.add(shape, cpb.clone());
                }
                Some(pb) => {
                    let ff = &mut self.ds_mut().change_interf_ff()[cpb.index_interf() as usize];
                    ff.change_curves()[cpb.index() as usize].change_pave_blocks().retain(|p| p != pb);
                    micro_pb.add(pb.clone());
                }
            }
        }
        if kept.extent() != s.shapes.extent() {
            s.shapes = kept;
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::PostTreatFF`: intersects the section edges with each other and with the edges they touch.
    /// Returns what the existing edges have become.
    pub(crate) fn post_treat_ff(
        &mut self,
        s: &Section,
        dm_new_sd: &mut IntMap<i32>,
        micro_pb: &IndexedPbSet,
        verts_on_rejected_pb: &IndexedMapOfShape,
    ) -> Result<ExistingEdges> {
        let mut dm_ex_edges = ExistingEdges::new();
        let nb_s = s.shapes.extent();
        if nb_s == 0 {
            return Ok(dm_ex_edges);
        }
        // The vertices between two faces that no curve of theirs goes through.
        let mut verts_unused = IndexedMapOfShape::new();
        let mut ind_map = IntSet::new();
        for i in 0..self.ds().interf_ff().len() {
            let ff = &self.ds().interf_ff()[i];
            let (mut mv, mut mv_ef, mut mi) = (IntSet::new(), IntSet::new(), IntSet::new());
            self.get_stick_vertices(ff.index1(), ff.index2(), &mut mv, &mut mv_ef, &mut mi);
            remove_used_vertices(ff.curves(), &mut mv);
            for &nv in &mv {
                let v = self.ds().shape(nv);
                if ind_map.insert(nv) {
                    verts_unused.add(v);
                } else {
                    verts_unused.remove_key(v);
                }
            }
        }

        // One shape alone needs no intersection.
        if nb_s == 1 && micro_pb.is_empty() && verts_on_rejected_pb.is_empty() && verts_unused.is_empty() {
            let (shape, cpb) = (s.shapes.find_key(1), s.shapes.find_from_index(1));
            match cpb.pave_block1() {
                None => {
                    let nv = append_shape(self, shape);
                    self.point_of(cpb).set_index(nv);
                }
                Some(pb1) if pb1.borrow().has_edge() => {
                    dm_ex_edges.insert(pb1.id(), vec![pb1.clone()]);
                }
                Some(pb1) => {
                    let ne = append_shape(self, shape);
                    pb1.borrow_mut().set_edge(ne);
                }
            }
            return Ok(dm_ex_edges);
        }

        // 1. The arguments. The edges that were there already go as one compound: they do not cross each other.
        let mut ls: Vec<Shape> = Vec::new();
        let existing_edges = Builder.make_compound();
        let mut added_sd = MapOfShape::new();
        for k in (1..=nb_s).rev() {
            let (shape, cpb) = (s.shapes.find_key(k), s.shapes.find_from_index(k));
            if cpb.pave_block1().is_some_and(|pb| pb.borrow().has_edge()) {
                Builder.add(existing_edges.as_shape(), shape)?;
            } else {
                ls.push(shape.clone());
            }
            // The vertices of one place as the one they have become.
            for v in shape.children(true, true) {
                if let Some(&sd) = dm_new_sd.get(&self.ds().index(&v)) {
                    let v_sd = self.ds().shape(sd);
                    if added_sd.add(v_sd) {
                        ls.push(v_sd.clone());
                    }
                }
            }
        }
        if existing_edges.as_shape().nb_children() > 0 {
            ls.push(existing_edges.as_shape().clone());
        }
        // The ends of edges that were too short are widened until they meet.
        let mut one_place: Vec<[Vertex; 2]> = Vec::new();
        for pb in micro_pb.iter() {
            let (n1, n2) = pb.borrow().indices();
            let ends = [n1, n2].map(|n| self.vertex(dm_new_sd.get(&n).copied().unwrap_or(n)));
            let [v1, v2] = ends;
            let verts = [v1?, v2?];
            for v in &verts {
                if added_sd.add(v.as_shape()) {
                    ls.push(v.as_shape().clone());
                }
            }
            widen(&verts)?;
            one_place.push(verts);
        }
        for v in verts_on_rejected_pb.iter().chain(verts_unused.iter()) {
            let v = dm_new_sd.get(&self.ds().index(v)).map_or(v, |sd| self.ds().shape(*sd));
            if added_sd.add(v) {
                ls.push(v.clone());
            }
        }

        // 2. Intersection. Not in OCCT: it does not hold two vertices of one argument against each other, and where the
        // ends of an edge have grown over it, it drops the edge and leaves its ends two. So a line in several pieces that
        // are too short came apart. (A self check only asks whether there is a line: it is not to become a point.)
        let joins = !self.is_as_occt && self.self_check.is_none();
        let mut pf;
        loop {
            occt_parallel::tick();
            if joins {
                in_front(&mut ls, &one_place);
            }
            pf = PaveFiller::new();
            pf.is_as_occt = self.is_as_occt;
            pf.set_is_primary(false);
            pf.set_non_destructive(self.non_destructive);
            pf.set_run_parallel(self.options.run_parallel());
            pf.set_arguments(ls.clone());
            pf.perform();
            if pf.has_errors() {
                self.options.add_error(AlertKind::PostTreatFF);
                return Ok(dm_ex_edges);
            }
            if !joins {
                break;
            }
            let known = one_place.len();
            for (shape, _) in s.shapes.iter() {
                let Some([v1, v2]) = shape.as_edge().and_then(|e| covered(&pf, &e)) else { continue };
                let is_same = |a: &Vertex, b: &Vertex| a.as_shape().is_same(b.as_shape());
                if !one_place.iter().any(|[a, b]| is_same(a, &v1) && is_same(b, &v2) || is_same(a, &v2) && is_same(b, &v1)) {
                    let ends = [v1, v2];
                    widen(&ends)?;
                    one_place.push(ends);
                }
            }
            if one_place.len() == known {
                break;
            }
        }

        // 3. The results. The list grows while it is gone through.
        let mut mcb_tol: HashMap<u64, f64> = HashMap::new();
        let mut mepb: IntMap<PaveBlockHandle> = IntMap::new();
        let mut at = 0;
        while at < ls.len() {
            occt_parallel::tick();
            let sx = ls[at].clone();
            at += 1;
            match sx.shape_type() {
                ShapeEnum::Compound => ls.extend(sx.children(true, true)),
                ShapeEnum::Vertex => {
                    let nsx = pf.ds().index(&sx);
                    let v = pf.ds().shape(pf.ds().get_same_domain_index(nsx)).clone();
                    let iv = index_or_append(self, &v);
                    if let Some(cpb) = s.shapes.seek(&sx) {
                        self.point_of(cpb).set_index(iv);
                    } else {
                        let nsx = self.ds().index(&sx);
                        if nsx != iv {
                            dm_new_sd.insert(nsx, iv);
                            self.ds_mut().add_shape_sd(nsx, iv);
                        }
                    }
                }
                ShapeEnum::Edge => {
                    self.take_split_edge(&sx, s, &mut pf, &mut ls, dm_new_sd, &mut dm_ex_edges, &mut mcb_tol, &mut mepb)?;
                }
                _ => {}
            }
        }

        // 4. Chains of vertices that have become one another.
        let keys: Vec<i32> = dm_new_sd.keys().copied().collect();
        for k in keys {
            if let Some(&sd) = dm_new_sd.get(&k).and_then(|v| dm_new_sd.get(v)) {
                dm_new_sd.insert(k, sd);
                self.ds_mut().add_shape_sd(k, sd);
            }
        }
        Ok(dm_ex_edges)
    }

    /// The point of an interference between faces that `cpb` belongs to.
    fn point_of(&mut self, cpb: &CoupleOfPaveBlocks) -> &mut crate::bopds::Point {
        &mut self.ds_mut().change_interf_ff()[cpb.index_interf() as usize].change_points()[cpb.index() as usize]
    }

    /// The part of `PostTreatFF` for one edge `sx`, which `pf` may have split.
    #[allow(clippy::too_many_arguments)]
    fn take_split_edge(
        &mut self,
        sx: &Shape,
        s: &Section,
        pf: &mut PaveFiller,
        ls: &mut Vec<Shape>,
        dm_new_sd: &mut IntMap<i32>,
        dm_ex_edges: &mut ExistingEdges,
        mcb_tol: &mut HashMap<u64, f64>,
        mepb: &mut IntMap<PaveBlockHandle>,
    ) -> Result<()> {
        let nsx = pf.ds().index(sx);
        let cpb = s.shapes.seek(sx).ok_or(Error::NoSuchObject("PostTreatFF: edge"))?;
        let (ix, ic) = (cpb.index_interf() as usize, cpb.index() as usize);
        let pb1 = cpb.pave_block1().ok_or(Error::NoSuchObject("PostTreatFF: pave block"))?.clone();
        let is_old = pb1.borrow().has_edge();
        if is_old {
            dm_ex_edges.insert(pb1.id(), Vec::new());
        }
        if !pf.ds().has_pave_blocks(nsx) {
            if is_old {
                dm_ex_edges.insert(pb1.id(), vec![pb1]);
            } else {
                let ne = append_shape(self, sx);
                pb1.borrow_mut().set_edge(ne);
            }
            return Ok(());
        }
        let lpbx = pf.ds().pave_blocks(nsx).to_vec();
        if lpbx.is_empty() || (lpbx.len() == 1 && !lpbx[0].borrow().has_shrunk_data()) {
            // Too short after all: only the vertices stay.
            self.pave_blocks_of(ix, ic).retain(|p| *p != pb1);
            ls.extend(sx.children(true, true));
            return Ok(());
        }
        if !is_old {
            self.pave_blocks_of(ix, ic).retain(|p| *p != pb1);
        }
        for pbx in &lpbx {
            let pbrx = pf.ds().real_pave_block(pbx);
            for j in 0..2 {
                let pave = if j == 0 { *pbx.borrow().pave1() } else { *pbx.borrow().pave2() };
                let nv = pave.index();
                let v = pf.ds().shape(nv).clone();
                let iv = index_or_append(self, &v);
                let p1 = if j == 0 { *pb1.borrow().pave1() } else { *pb1.borrow().pave2() };
                if p1.index() == iv {
                    continue;
                }
                // The end of the edge has become another vertex.
                let same_place = p1.parameter() == pave.parameter() || {
                    let n_new = pf.ds().index(self.ds().shape(p1.index()));
                    pf.ds().has_shape_sd(n_new) == Some(nv)
                };
                if same_place {
                    dm_new_sd.insert(p1.index(), iv);
                    self.ds_mut().add_shape_sd(p1.index(), iv);
                }
            }
            let e = pf.ds().shape(pbrx.borrow().edge()).clone();
            let ie = index_or_append(self, &e);
            if let Some(cb) = pf.ds().common_block(&pbrx) {
                let tol = match mcb_tol.get(&cb.id()) {
                    Some(tol) => *tol,
                    None => {
                        let ds = pf.ds.as_ref().ok_or(Error::NotDone("BOPAlgo_PaveFiller"))?;
                        let tol = AlgoToolsBOP::compute_tolerance_of_cb(&cb, ds, &mut pf.context)?;
                        mcb_tol.insert(cb.id(), tol);
                        tol
                    }
                };
                let nc = &mut self.ds_mut().change_interf_ff()[ix].change_curves()[ic];
                if nc.tolerance() < tol {
                    nc.set_tolerance(tol);
                }
            }
            if !mepb.contains_key(&ie) {
                let own = |pave: &Pave| Pave::from(self.ds().index(pf.ds().shape(pave.index())), pave.parameter());
                let pbc = PaveBlockHandle::new();
                {
                    let (mut to, from) = (pbc.borrow_mut(), pbrx.borrow());
                    to.set_pave1(own(from.pave1()));
                    to.set_pave2(own(from.pave2()));
                    to.set_edge(ie);
                }
                mepb.insert(ie, pbc);
            }
            let pbc = mepb.get(&ie).ok_or(Error::NoSuchObject("PostTreatFF: pave block of an edge"))?.clone();
            if is_old {
                pbc.borrow_mut().set_original_edge(pb1.borrow().original_edge());
                dm_ex_edges.entry(pb1.id()).or_default().push(pbc);
            } else {
                self.pave_blocks_of(ix, ic).push(pbc);
            }
        }
        Ok(())
    }

    fn pave_blocks_of(&mut self, i_int: usize, i_cur: usize) -> &mut Vec<PaveBlockHandle> {
        self.ds_mut().change_interf_ff()[i_int].change_curves()[i_cur].change_pave_blocks()
    }

    /// `BOPAlgo_PaveFiller::UpdateFaceInfo`.
    pub(crate) fn update_face_info(&mut self, dme: &mut ExistingEdges, dmv: &IntMap<i32>, s: &Section) -> Result<()> {
        // 1. The section edges and points of each pair of faces.
        let mut mf = IntSet::new();
        let mut edge_lpb: IntMap<Vec<PaveBlockHandle>> = IntMap::new();
        for i in 0..self.ds().interf_ff().len() {
            let ff = &self.ds().interf_ff()[i];
            let (nf1, nf2, nb_c) = (ff.index1(), ff.index2(), ff.curves().len());
            let points: Vec<i32> = ff.points().iter().map(|p| p.index()).filter(|nv| *nv >= 0).collect();
            self.ds_mut().change_face_info(nf1);
            self.ds_mut().change_face_info(nf2);
            for j in 0..nb_c {
                let mut kept = Vec::new();
                for pb in std::mem::take(self.pave_blocks_of(i, j)) {
                    if let Some(mut lpb) = dme.remove(&pb.id()) {
                        // An edge that was there already is no section edge.
                        self.update_existing_pave_blocks(&pb, &mut lpb, s)?;
                        for p in &lpb {
                            edge_lpb.or_default(p.borrow().edge()).push(p.clone());
                        }
                        dme.insert(pb.id(), lpb);
                        continue;
                    }
                    for nf in [nf1, nf2] {
                        self.ds_mut().change_face_info(nf).change_pave_blocks_sc().add(pb.clone());
                    }
                    edge_lpb.or_default(pb.borrow().edge()).push(pb.clone());
                    kept.push(pb);
                }
                *self.pave_blocks_of(i, j) = kept;
            }
            for nf in [nf1, nf2] {
                self.ds_mut().change_face_info(nf).change_vertices_sc().extend(points.iter().copied());
                mf.insert(nf);
            }
        }

        // 2. An edge with several pave blocks makes a common block of them.
        let mut new_cb = false;
        for lpb in edge_lpb.values().filter(|l| l.len() > 1) {
            new_cb = true;
            let mut cb: Option<CommonBlockHandle> = None;
            let mut faces = IntSet::new();
            let mut all = IndexedPbSet::new();
            for pb in lpb {
                all.add(pb.clone());
                if let Some(pb_cb) = self.ds().common_block(pb) {
                    pb_cb.borrow().pave_blocks().iter().for_each(|p| {
                        all.add(p.clone());
                    });
                    faces.extend(pb_cb.borrow().faces().iter().copied());
                    cb.get_or_insert(pb_cb);
                }
            }
            match cb {
                None => {
                    let cb = CommonBlockHandle::new();
                    cb.borrow_mut().set_pave_blocks(lpb);
                    lpb.iter().for_each(|pb| self.ds_mut().set_common_block(pb, cb.clone()));
                }
                Some(cb) => {
                    all.iter().for_each(|pb| self.ds_mut().set_common_block(pb, cb.clone()));
                    cb.borrow_mut().set_pave_blocks(all.as_slice());
                    cb.borrow_mut().set_faces(faces.iter().copied().collect());
                }
            }
        }

        // 3. What lies on, in and across the faces.
        let (verts, edges) = (!dmv.is_empty(), !dme.is_empty() || new_cb);
        if !verts && !edges {
            return Ok(());
        }
        for &nf in &mf {
            if verts {
                for (nv1, nv2) in dmv {
                    let fi = self.ds_mut().change_face_info(nf);
                    if fi.change_vertices_on().remove(nv1) {
                        fi.change_vertices_on().insert(*nv2);
                    }
                    if fi.change_vertices_in().remove(nv1) {
                        fi.change_vertices_in().insert(*nv2);
                    }
                }
            }
            if edges {
                let fi = self.ds_mut().change_face_info(nf);
                let sets =
                    [taken(fi.change_pave_blocks_on()), taken(fi.change_pave_blocks_in()), taken(fi.change_pave_blocks_sc())];
                let mut fence = HashSet::new();
                for (k, set) in sets.into_iter().enumerate() {
                    let ds = self.ds();
                    let real: Vec<PaveBlockHandle> = set
                        .iter()
                        .flat_map(|pb| match dme.get(&pb.id()) {
                            Some(lpb) if !lpb.is_empty() => lpb.as_slice(),
                            _ => std::slice::from_ref(pb),
                        })
                        .map(|pb| ds.real_pave_block(pb))
                        .filter(|pb| fence.insert(pb.id()))
                        .collect();
                    let fi = self.ds_mut().change_face_info(nf);
                    let to = match k {
                        0 => fi.change_pave_blocks_on(),
                        1 => fi.change_pave_blocks_in(),
                        _ => fi.change_pave_blocks_sc(),
                    };
                    real.into_iter().for_each(|pb| {
                        to.add(pb);
                    });
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::UpdateExistingPaveBlocks`: puts `lpb` in the place of the pave block `pbf`.
    fn update_existing_pave_blocks(&mut self, pbf: &PaveBlockHandle, lpb: &mut Vec<PaveBlockHandle>, s: &Section) -> Result<()> {
        if lpb.is_empty() {
            return Ok(());
        }
        // 1. The old pave block goes, and those that share its edge.
        let cb1 = self.ds().common_block(pbf);
        let lpb1 = cb1.as_ref().map_or_else(|| vec![pbf.clone()], |cb| cb.borrow().pave_blocks().to_vec());
        for pb1 in &lpb1 {
            let ne = pb1.borrow().original_edge();
            let list = self.ds_mut().change_pave_blocks(ne)?;
            if let Some(at) = list.iter().position(|p| p == pb1) {
                list.remove(at);
            }
        }
        // 2. The new ones.
        if let Some(cb1) = &cb1 {
            let faces = cb1.borrow().faces().to_vec();
            let mut lpb_new = Vec::with_capacity(lpb.len());
            for pb_value in lpb.iter() {
                let (paves, pb_edge, original) = {
                    let b = pb_value.borrow();
                    ([*b.pave1(), *b.pave2()], b.edge(), b.original_edge())
                };
                let cb = CommonBlockHandle::new();
                for pb2 in &lpb1 {
                    let (ne, old) = {
                        let b = pb2.borrow();
                        (b.original_edge(), [*b.pave1(), *b.pave2()])
                    };
                    let pave = if original == ne {
                        paves
                    } else if paves[0].index() == paves[1].index() && old[0].index() == old[1].index() {
                        [0, 1].map(|i| Pave::from(paves[i].index(), old[i].parameter()))
                    } else {
                        let mut pave = [Pave::new(); 2];
                        for (to, from) in pave.iter_mut().zip(&paves) {
                            *to = Pave::from(from.index(), self.parameter_on(from.index(), &old, ne)?);
                        }
                        if pave[1].parameter() < pave[0].parameter() {
                            pave.swap(0, 1);
                        }
                        pave
                    };
                    let pb2n = PaveBlockHandle::new();
                    {
                        let mut b = pb2n.borrow_mut();
                        b.set_pave1(pave[0]);
                        b.set_pave2(pave[1]);
                        b.set_edge(pb_edge);
                        b.set_original_edge(ne);
                    }
                    cb.borrow_mut().add_pave_block(pb2n.clone());
                    self.ds_mut().set_common_block(&pb2n, cb.clone());
                    self.ds_mut().change_pave_blocks(ne)?.push(pb2n);
                }
                cb.borrow_mut().set_faces(faces.clone());
                lpb_new.extend(cb.borrow().pave_blocks().first().cloned());
            }
            *lpb = lpb_new;
        } else {
            let ne = pbf.borrow().original_edge();
            self.ds_mut().change_pave_blocks(ne)?.extend(lpb.iter().cloned());
        }
        // 3. The faces that the edge was found to lie in.
        for &nf in s.pb_faces.get(&pbf.id()).map_or(&[][..], Vec::as_slice) {
            self.ds_mut().change_face_info(nf);
            let f = self.face(nf)?;
            for pb in lpb.iter() {
                if self.is_on_or_in(pb, nf) {
                    continue;
                }
                let (ne, (t1, t2)) = (pb.borrow().edge(), pb.borrow().range());
                let mut ef = EdgeFace::new();
                ef.set_as_occt(self.is_as_occt);
                ef.set_edge(self.edge(ne)?);
                ef.set_face(f.clone());
                ef.set_fuzzy_value(self.options.fuzzy_value());
                ef.set_range_bounds(t1, t2);
                ef.perform(&mut self.context)?;
                if !matches!(ef.common_parts(), [part] if part.shape_type() == ShapeEnum::Edge) {
                    continue;
                }
                let cb = self.ds().common_block(pb).unwrap_or_else(|| {
                    let cb = CommonBlockHandle::new();
                    cb.borrow_mut().add_pave_block(pb.clone());
                    cb
                });
                self.ds_mut().set_common_block(pb, cb.clone());
                cb.borrow_mut().add_face(nf);
                self.ds_mut().change_face_info(nf).change_pave_blocks_in().add(pb.clone());
            }
        }
        Ok(())
    }

    /// Where a vertex lies on the edge `ne`, whose old ends are `old`.
    fn parameter_on(&mut self, nv: i32, old: &[Pave; 2], ne: i32) -> Result<f64> {
        if let Some(pave) = old.iter().find(|p| p.index() == nv) {
            return Ok(pave.parameter());
        }
        let v = self.vertex(nv)?;
        let (flag, t, _) = self.context.compute_ve(&v, &self.edge(ne)?, self.options.fuzzy_value())?;
        if flag == 0 {
            return Ok(t);
        }
        // Not on the edge: the nearer end.
        let p = bt::pnt(&v);
        let mut d = [0.0; 2];
        for (d, pave) in d.iter_mut().zip(old) {
            *d = p.square_distance(&bt::pnt(&self.vertex(pave.index())?));
        }
        Ok(old[usize::from(!(d[0] < d[1]))].parameter())
    }

    /// `BOPAlgo_PaveFiller::UpdatePaveBlocks`: makes the split edges anew whose vertices have become others.
    pub(crate) fn update_pave_blocks(&mut self, dm_new_sd: &IntMap<i32>) -> Result<()> {
        if dm_new_sd.is_empty() {
            return Ok(());
        }
        let ds = self.ds();
        let curves = ds.interf_ff().iter().flat_map(|ff| ff.curves()).flat_map(|nc| nc.pave_blocks());
        let all: Vec<PaveBlockHandle> = curves.chain(ds.pave_blocks_pool().iter().flatten()).cloned().collect();
        let mut fence = HashSet::new();
        let mut micro_edges = IntSet::new();
        for pb in all {
            let cb = self.ds().common_block(&pb);
            let pb = cb.as_ref().map_or(pb, |cb| cb.borrow().pave_block1().clone());
            if !fence.insert(pb.id()) {
                continue;
            }
            let ((nv1, nv2), (t1, t2)) = (pb.borrow().indices(), pb.borrow().range());
            let new = [nv1, nv2].map(|nv| dm_new_sd.get(&nv).copied());
            if new == [None, None] {
                continue;
            }
            if let Some(nv) = new[0] {
                pb.borrow_mut().set_pave1(Pave::from(nv, t1));
            }
            if let Some(nv) = new[1] {
                pb.borrow_mut().set_pave2(Pave::from(nv, t2));
            }
            let nv = [new[0].unwrap_or(nv1), new[1].unwrap_or(nv2)];
            let ne = match pb.borrow().edge() {
                ne if ne >= 0 => ne,
                _ => pb.borrow().original_edge(),
            };
            if nv1 != nv2 && nv[0] == nv[1] && !self.ds().shape_info(ne).has_flag() {
                // Closed now: too short unless a part of it lies outside of the vertex.
                self.fill_shrunk_data(&pb)?;
                if !pb.borrow().has_shrunk_data() {
                    micro_edges.insert(ne);
                    continue;
                }
            }
            let n_sp = self.split_edge(ne, nv[0], t1, nv[1], t2)?;
            match cb {
                Some(cb) => cb.borrow_mut().set_edge(n_sp),
                None => pb.borrow_mut().set_edge(n_sp),
            }
        }
        if !micro_edges.is_empty() {
            self.remove_pave_blocks(&micro_edges);
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::RemovePaveBlocks`.
    pub(crate) fn remove_pave_blocks(&mut self, edges: &IntSet) {
        let stays = |pb: &PaveBlockHandle| !edges.contains(&pb.borrow().edge());
        let ds = self.ds_mut();
        ds.change_pave_blocks_pool().iter_mut().for_each(|l| l.retain(stays));
        for ff in ds.change_interf_ff() {
            ff.change_curves().iter_mut().for_each(|nc| nc.change_pave_blocks().retain(stays));
        }
        for i in 0..ds.nb_source_shapes() as i32 {
            let si = ds.shape_info(i);
            if si.shape_type() != ShapeEnum::Face || !si.has_reference() {
                continue;
            }
            let fi = ds.change_face_info(i);
            for set in 0..3 {
                let set = match set {
                    0 => fi.change_pave_blocks_in(),
                    1 => fi.change_pave_blocks_on(),
                    _ => fi.change_pave_blocks_sc(),
                };
                if !set.iter().all(stays) {
                    taken(set).into_iter().filter(stays).for_each(|pb| {
                        set.add(pb);
                    });
                }
            }
        }
    }

    /// `BOPAlgo_PaveFiller::CorrectToleranceOfSE`: gives section edges that touch along a line their real tolerance back,
    /// and their vertices one that fits.
    pub(crate) fn correct_tolerance_of_se(&mut self) -> Result<()> {
        // 1. The pave blocks at each vertex, and the vertices of the edges that have been made thinner.
        let mut order: Vec<i32> = Vec::new();
        let mut vert_pbs: HashMap<i32, Vec<PaveBlockHandle>> = HashMap::new();
        let mut to_reduce = IntSet::new();
        let mut fence = HashSet::new();
        for i in 0..self.ds().interf_ff().len() {
            for k in 0..self.ds().interf_ff()[i].curves().len() {
                self.pave_blocks_of(i, k).retain(|pb| pb.borrow().has_edge());
                let nc = &self.ds().interf_ff()[i].curves()[k];
                for pb in nc.pave_blocks() {
                    if !fence.insert(pb.id()) {
                        continue;
                    }
                    let mut is_reduced = false;
                    if pb.borrow().original_edge() < 0 && nc.tolerance() < nc.tangential_tolerance() {
                        let e = self.edge(pb.borrow().edge())?;
                        if nc.tolerance() < bt::tolerance_edge(&e) {
                            Builder.set_edge_tolerance(&e, nc.tolerance());
                            is_reduced = true;
                        }
                    }
                    let (nv1, nv2) = pb.borrow().indices();
                    for nv in [nv1, nv2].map(|nv| self.ds().get_same_domain_index(nv)) {
                        let list = vert_pbs.entry(nv).or_insert_with(|| {
                            order.push(nv);
                            Vec::new()
                        });
                        list.push(pb.clone());
                        if is_reduced {
                            to_reduce.insert(nv);
                        }
                    }
                }
            }
        }
        if to_reduce.is_empty() {
            return Ok(());
        }
        // 2. The split edges at these vertices; no vertex may be thinner than its edges.
        let mut max_tol_of: IntMap<f64> = IntMap::new();
        for pb in self.ds().pave_blocks_pool().iter().flatten() {
            if !pb.borrow().has_edge() {
                continue;
            }
            let tol_e = bt::tolerance_edge(&self.edge(pb.borrow().edge())?);
            let (nv1, nv2) = pb.borrow().indices();
            for nv in [nv1, nv2] {
                if to_reduce.contains(&nv) {
                    let tol = max_tol_of.get_or_insert_with(nv, || tol_e);
                    if tol_e > *tol {
                        *tol = tol_e;
                    }
                    if let Some(list) = vert_pbs.get_mut(&nv) {
                        list.push(pb.clone());
                    }
                }
            }
        }
        // 3. The vertices.
        for nv in order.into_iter().filter(|nv| to_reduce.contains(nv)) {
            let v = self.vertex(nv)?;
            let tol_v = bt::tolerance_vertex(&v);
            let mut max_tol = max_tol_of.get(&nv).copied().unwrap_or(0.0);
            if tol_v - max_tol < 0.001 * tol_v {
                continue;
            }
            let p = bt::pnt(&v);
            let mut fence = HashSet::new();
            for pb in vert_pbs.get(&nv).into_iter().flatten().filter(|pb| fence.insert(pb.id())) {
                let e = self.edge(pb.borrow().edge())?;
                let c = BRepAdaptorCurve::new(&e)?;
                for pave in [*pb.borrow().pave1(), *pb.borrow().pave2()] {
                    if self.ds().get_same_domain_index(pave.index()) == nv {
                        let dist = p.distance(&c.d0(pave.parameter())?) + bt::tolerance_edge(&e);
                        if dist > max_tol {
                            max_tol = dist;
                        }
                    }
                }
            }
            if max_tol < tol_v {
                Builder.set_vertex_tolerance(&v, max_tol);
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::PutSEInOtherFaces`: looks for section edges that lie in further faces.
    pub(crate) fn put_se_in_other_faces(&mut self) -> Result<()> {
        let mut all = IndexedPbSet::new();
        for pb in self.ds().interf_ff().iter().flat_map(|ff| ff.curves()).flat_map(|nc| nc.pave_blocks()) {
            all.add(pb.clone());
        }
        self.force_interf_ef_pbs(all.as_slice(), false)
    }

    /// `BOPAlgo_PaveFiller::RemoveMicroEdges`.
    pub(crate) fn remove_micro_edges(&mut self) -> Result<()> {
        let mut fence = HashSet::new();
        let mut micro_edges = IntSet::new();
        for i in 0..self.ds().pave_blocks_pool().len() {
            let lpb = self.ds().pave_blocks_pool()[i].clone();
            if lpb.len() < 2 || self.ds().shape_info(lpb[0].borrow().original_edge()).has_flag() {
                continue;
            }
            for pb in &lpb {
                let pbr = self.ds().real_pave_block(pb);
                let (nv1, nv2) = pbr.borrow().indices();
                if fence.insert(pbr.id()) && nv1 == nv2 {
                    self.fill_shrunk_data(&pbr)?;
                    if !pbr.borrow().has_shrunk_data() {
                        micro_edges.insert(pbr.borrow().edge());
                    }
                }
            }
        }
        self.remove_pave_blocks(&micro_edges);
        Ok(())
    }
}
