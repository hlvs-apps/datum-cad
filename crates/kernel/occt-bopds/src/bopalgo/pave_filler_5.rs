// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_5.cxx` (OCCT 8.0.2): Edge/Face intersections.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_topo::nc_map::IntSet;
use crate::shape_ext::ShapeExt;
use std::collections::{HashMap, HashSet};

use occt_bnd::BndBox;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{precision, Pnt2d};
use occt_inttools::tools::Tools as IntTools;
use occt_inttools::{CommonPrt, Context, EdgeFace, Range};
use occt_topo::brep::tool as bt;
use occt_topo::Builder;
use occt_topo::{Edge, Face, Location, ShapeEnum, Vertex};

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::{EdgeRangeDistance, GlueEnum, PaveFiller};
use crate::bopalgo::pave_filler_3::get_pb_box;
use crate::bopalgo::tools::{AlgoToolsBOP, OrderedPbMap};
use crate::bopds::{CoupleOfPaveBlocks, InterfEF, InterfVF, Pair, PaveBlockHandle};
use crate::boptools::algo_tools_2d::AlgoTools2D;
use crate::boptools::box_tree::BoxTree;
use crate::boptools::parallel::{is_simple_edge, is_simple_face};
use crate::boptools::AlgoTools;
use crate::error::{Error, Result};

/// `BOPAlgo_EdgeFace::Perform`: the common parts and the least distance. Shapes far from the origin are intersected
/// near it.
#[allow(clippy::too_many_arguments)]
fn edge_face(
    ctx: &mut Context,
    e: &Edge,
    f: &Face,
    boxes: &[BndBox; 2],
    range: Range,
    fuzz: f64,
    quick: bool,
    as_occt: bool,
) -> Result<(Vec<CommonPrt>, f64)> {
    let mut ef = EdgeFace::new();
    ef.set_as_occt(as_occt);
    let trsf = AlgoToolsBOP::trsf_to_point(&boxes[0], &boxes[1]);
    match &trsf {
        Some(t) => {
            let l = Location::new(t);
            ef.set_edge(e.moved(&l));
            ef.set_face(f.moved(&l));
        }
        None => {
            ef.set_edge(e.clone());
            ef.set_face(f.clone());
        }
    }
    ef.set_range(range);
    ef.set_fuzzy_value(fuzz);
    ef.use_quick_coincidence_check(quick);
    ef.perform(ctx)?;
    if !ef.is_done() {
        return Err(Error::NotDone("IntTools_EdgeFace"));
    }
    let mut parts: Vec<CommonPrt> = ef.common_parts().iter().map(|c| c.clone_full()).collect();
    if trsf.is_some() {
        parts.iter_mut().for_each(|c| c.set_edge1(e.clone()));
    }
    Ok((parts, ef.minimal_distance()))
}

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::PerformEF`.
    pub(crate) fn perform_ef(&mut self) -> Result<()> {
        self.fill_shrunk_data_types(ShapeEnum::Edge, ShapeEnum::Face)?;

        let pairs = {
            let (Some(ds), Some(iter)) = (&self.ds, &mut self.iterator) else {
                return Ok(());
            };
            iter.collect_pairs(ds, ShapeEnum::Edge, ShapeEnum::Face)
        };
        if pairs.is_empty() {
            return Ok(());
        }

        if self.glue == GlueEnum::Full {
            for (ne, nf) in pairs {
                if !self.ds().shape_info(ne).has_flag() {
                    self.ds_mut().change_face_info(nf);
                }
            }
            return Ok(());
        }

        struct EfTask {
            ne: i32,
            nf: i32,
            e: Edge,
            f: Face,
            new_sr: Range,
            pb_range: Range,
            quick: bool,
            boxes: [BndBox; 2],
        }

        let mut tasks: Vec<EfTask> = Vec::new();
        let mut blocks: Vec<PaveBlockHandle> = Vec::new();
        let mut pb_box_cache: HashMap<u64, BndBox> = HashMap::new();

        for (ne, nf) in pairs {
            if self.ds().shape_info(ne).has_flag() {
                continue;
            }
            let (e, f) = (self.edge(ne)?, self.face(nf)?);
            let bbf = *self.ds().shape_info(nf).bnd_box();
            let (mpbf_ids, mv_in, mv_on): (HashSet<u64>, IntSet, IntSet) = {
                let fi = self.ds_mut().change_face_info(nf);
                (
                    fi.pave_blocks_on().iter().map(|p| p.id()).collect(),
                    fi.vertices_in().clone(),
                    fi.vertices_on().clone(),
                )
            };

            let lpb = self.ds_mut().change_pave_blocks(ne)?.to_vec();
            for pb in lpb {
                let pbr = self.ds().real_pave_block(&pb);
                if mpbf_ids.contains(&pbr.id()) {
                    continue;
                }
                let Some((t1, t2, ts1, ts2, bbe)) = get_pb_box(&e, &pb, &mut pb_box_cache)? else {
                    continue;
                };
                if bbf.is_out(&bbe) {
                    continue;
                }
                let (nv1, nv2) = pbr.borrow().indices();
                let bv1 = mv_in.contains(&nv1) || mv_on.contains(&nv1);
                let bv2 = mv_in.contains(&nv2) || mv_on.contains(&nv2);
                let quick = bv1 && bv2;

                let new_sr = AlgoTools::correct_range_ef(&e, &f, &Range::new(ts1, ts2))?;
                let pb_range = AlgoTools::correct_range_ef(&e, &f, &Range::new(t1, t2))?;

                self.fpb_done.or_default(nf).insert(pb.id());
                blocks.push(pb);
                tasks.push(EfTask {
                    ne,
                    nf,
                    e: e.clone(),
                    f: f.clone(),
                    new_sr,
                    pb_range,
                    quick,
                    boxes: [*self.ds().shape_info(ne).bnd_box(), bbf],
                });
            }
        }

        let (fuzz, as_occt) = (self.options.fuzzy_value(), self.is_as_occt);
        let mut m_iefc: IntSet = IntSet::new();
        let mut mvcpb: Vec<(Vertex, CoupleOfPaveBlocks)> = Vec::new();
        let mut mpbli: OrderedPbMap<Vec<i32>> = OrderedPbMap::new();

        // As in OCCT, intersect every pair first (they do not depend on each other), then treat the results in order.
        // Each thread has its own context, as in BOPTools_Parallel; this one keeps what it already holds.
        let long = !tasks.iter().all(|t| is_simple_edge(&t.e) && is_simple_face(&t.f));
        let results = occt_parallel::map_mut(
            self.options.run_parallel(),
            long,
            &mut tasks,
            &mut self.context,
            Context::new,
            |ctx, _, t| edge_face(ctx, &t.e, &t.f, &t.boxes, t.pb_range, fuzz, t.quick, as_occt),
        );
        for ((task, pb), result) in tasks.into_iter().zip(blocks).zip(results) {
            let (cprts, min_d) = match result {
                Ok(found) => found,
                Err(e) => {
                    self.fail_at_pair(task.ne, task.nf, &e);
                    continue;
                }
            };
            let tol_e = bt::tolerance_edge(&task.e);
            let tol_f = bt::tolerance_face(&task.f);

            if cprts.is_empty() {
                if min_d < f64::MAX && min_d > tol_e + tol_f {
                    let (t1, t2) = pb.borrow().range();
                    self.distances
                        .entry(Pair::from_indices(task.ne, task.nf))
                        .or_default()
                        .push(EdgeRangeDistance {
                            first: t1,
                            last: t2,
                            distance: min_d,
                        });
                }
                continue;
            }

            let (t1, t2) = pb.borrow().range();
            let (nv0, nv1) = pb.borrow().indices();
            let is_splittable = pb.borrow().is_splittable();
            let (mut ts1, mut ts2) = (task.new_sr.first(), task.new_sr.last());

            if cprts[0].shape_type() == ShapeEnum::Vertex {
                self.reduce_intersection_range(nv0, nv1, task.ne, task.nf, &mut ts1, &mut ts2);
            }
            let r1 = Range::new(t1, ts1);
            let r2 = Range::new(ts2, t2);

            let line_plane = BRepAdaptorCurve::new(&task.e)?.get_type() == CurveType::Line
                && self.context.surface_adaptor(&task.f)?.get_type() == SurfaceType::Plane;

            self.ds_mut().change_face_info(task.nf);

            for cp in &cprts {
                match cp.shape_type() {
                    ShapeEnum::Vertex => {
                        let a_t = IntTools::vertex_parameter(cp);
                        let vnew = AlgoTools::make_new_vertex_ef(&task.e, a_t, &task.f)?;
                        let r = cp.range1();
                        let tol_decide = 5.0e-8;
                        let mut on_pave = [
                            IntTools::is_in_range(&r1, r, tol_decide),
                            IntTools::is_in_range(&r2, r, tol_decide),
                        ];

                        if (on_pave[0] && on_pave[1]) || (line_plane && (on_pave[0] || on_pave[1])) {
                            let bv0 = self.check_face_paves(nv0, task.nf);
                            let bv1 = self.check_face_paves(nv1, task.nf);
                            if bv0 && bv1 {
                                let mut cp_e = cp.clone();
                                cp_e.set_type(ShapeEnum::Edge);
                                let mut ef_i = InterfEF::default();
                                ef_i.set_indices(task.ne, task.nf);
                                ef_i.set_common_part(cp_e);
                                self.ds_mut().change_interf_ef().push(ef_i);
                                self.ds_mut().add_interf(task.ne, task.nf);
                                m_iefc.insert(task.nf);
                                AlgoToolsBOP::fill_map_pb_int(&pb, task.nf, &mut mpbli);
                                continue;
                            }
                        }

                        if !is_splittable {
                            continue;
                        }

                        let nvs = [nv0, nv1];
                        for j in 0..2 {
                            if on_pave[j] && !self.check_face_paves(nvs[j], task.nf) {
                                on_pave[j] = self.force_interf_vf(nvs[j], task.nf)?;
                            }
                        }

                        if on_pave[0] || on_pave[1] {
                            let pnew = bt::pnt(&vnew);
                            let nearest = self.context.project_point_on_face(&pnew, &task.f)?;
                            if nearest.is_none_or(|(_, _, d, _)| d >= precision::intersection()) {
                                continue;
                            }
                            for j in 0..2 {
                                if on_pave[j] {
                                    let v = self.vertex(nvs[j])?;
                                    let dist_pp = bt::pnt(&v).distance(&pnew);
                                    let tol_v = bt::tolerance_vertex(&v);
                                    let mut max_d = 1.0e4 * tol_v;
                                    if tol_v < 0.01 {
                                        max_d = max_d.min(0.1);
                                    }
                                    if dist_pp < max_d {
                                        self.update_vertex(nvs[j], dist_pp)?;
                                        self.verts_to_avoid_extension.insert(nvs[j]);
                                    }
                                }
                            }
                            continue;
                        }

                        if self.check_face_paves_vertex(&vnew, task.nf) {
                            continue;
                        }

                        let mut tol_vnew = bt::tolerance_vertex(&vnew).max(tol_e.max(tol_f));
                        Builder.update_vertex_tol(&vnew, tol_vnew)?;
                        if line_plane {
                            tol_vnew = tol_vnew.max((r.last() - r.first()) / 2.0);
                        }
                        let pnew = bt::pnt(&vnew);
                        if !self.context.is_point_in_face_3d(&pnew, &task.f, tol_vnew)? {
                            continue;
                        }

                        m_iefc.insert(task.nf);
                        let mut ef_i = InterfEF::default();
                        ef_i.set_indices(task.ne, task.nf);
                        ef_i.set_common_part(cp.clone());
                        let ix = self.ds().interf_ef().len() as i32;
                        self.ds_mut().change_interf_ef().push(ef_i);
                        self.ds_mut().add_interf(task.ne, task.nf);

                        let mut cpb =
                            CoupleOfPaveBlocks::from_pave_blocks(pb.clone(), pb.clone());
                        cpb.set_index_interf(ix);
                        cpb.set_tolerance(tol_vnew);
                        mvcpb.push((vnew, cpb));
                    }
                    ShapeEnum::Edge => {
                        m_iefc.insert(task.nf);
                        let mut ef_i = InterfEF::default();
                        ef_i.set_indices(task.ne, task.nf);
                        let bv0 = self.check_face_paves(nv0, task.nf);
                        let bv1 = self.check_face_paves(nv1, task.nf);
                        if !bv0 || !bv1 {
                            self.ds_mut().change_interf_ef().push(ef_i);
                            self.ds_mut().add_interf(task.ne, task.nf);
                            continue;
                        }
                        ef_i.set_common_part(cp.clone());
                        self.ds_mut().change_interf_ef().push(ef_i);
                        self.ds_mut().add_interf(task.ne, task.nf);
                        AlgoToolsBOP::fill_map_pb_int(&pb, task.nf, &mut mpbli);
                    }
                    _ => {}
                }
            }
        }

        // Post treatment
        self.perform_common_blocks_on_faces(&mpbli)?;
        self.update_vertices_of_cb()?;
        self.perform_new_vertices(&mut mvcpb, false)?;
        self.ds_mut().update_face_info_in_set(&m_iefc);
        Ok(())
    }

    /// `BOPAlgo_Tools::PerformCommonBlocks` for blocks that lie on faces.
    pub(crate) fn perform_common_blocks_on_faces(&mut self, mpbli: &OrderedPbMap<Vec<i32>>) -> Result<()> {
        match &mut self.ds {
            Some(ds) => AlgoToolsBOP::perform_common_blocks_faces(mpbli, ds, &mut self.context),
            None => Ok(()),
        }
    }

    fn check_face_paves_vertex(&self, v_new: &Vertex, nf: i32) -> bool {
        let ds = self.ds();
        ds.face_info(nf).is_some_and(|fi| {
            fi.vertices_on().iter().filter_map(|nv| ds.shape(*nv).as_vertex()).any(|v| {
                AlgoTools::compute_vv(v_new, &v, precision::confusion()) == 0
            })
        })
    }

    /// `BOPAlgo_PaveFiller::CheckFacePaves`: whether the vertex lies on the bounds of the face or in it, as of now.
    fn check_face_paves(&self, nv: i32, nf: i32) -> bool {
        self.ds().face_info(nf).is_some_and(|fi| fi.vertices_on().contains(&nv) || fi.vertices_in().contains(&nv))
    }

    /// `BOPAlgo_PaveFiller::ForceInterfVF`.
    pub(crate) fn force_interf_vf(&mut self, nv: i32, nf: i32) -> Result<bool> {
        let (v, f) = (self.vertex(nv)?, self.face(nf)?);
        let (flag, u, v_p, tol_v_new) = self.context.compute_vf(&v, &f, self.options.fuzzy_value())?;
        if flag == 0 || flag == -2 {
            let mut vf = InterfVF::default();
            vf.set_indices(nv, nf);
            vf.set_uv(u, v_p);
            self.ds_mut().add_interf(nv, nf);
            let nvx = self.update_vertex(nv, tol_v_new)?;
            if self.ds().is_new_shape(nvx) {
                vf.set_index_new(nvx);
            }
            self.ds_mut().change_interf_vf().push(vf);
            self.ds_mut()
                .change_face_info(nf)
                .change_vertices_in()
                .insert(nvx);

            let rv = self.ds().rank(nv);
            if rv >= 0 && rv == self.ds().rank(nf) {
                self.warn_of_pair(AlertKind::SelfInterferingShape, self.ds().get_same_domain_index(nv), nf);
            }
            return Ok(true);
        }
        Ok(false)
    }

    /// `BOPAlgo_PaveFiller::ReduceIntersectionRange`.
    pub(crate) fn reduce_intersection_range(
        &self,
        v1: i32,
        v2: i32,
        e: i32,
        f: i32,
        ts1: &mut f64,
        ts2: &mut f64,
    ) {
        let ds = self.ds();
        if !ds.is_new_shape(v1) && !ds.is_new_shape(v2) {
            return;
        }
        if !ds.has_interf_shape_sub_shapes(e, f, true) {
            return;
        }
        let ees = ds.interf_ee();
        if ees.is_empty() {
            return;
        }
        let mfe: IntSet = ds
            .shape_info(f)
            .sub_shapes()
            .iter()
            .copied()
            .filter(|&idx| ds.shape_info(idx).shape_type() == ShapeEnum::Edge)
            .collect();
        for ee in ees {
            let Some(nv) = ee.get_index_new() else {
                continue;
            };
            if nv != v1 && nv != v2 {
                continue;
            }
            let (ne1, ne2) = ee.indices();
            if (e != ne1 && e != ne2) || (!mfe.contains(&ne1) && !mfe.contains(&ne2)) {
                continue;
            }
            let cp = ee.common_part();
            let cr = if e == ne1 {
                *cp.range1()
            } else if let Some(r) = cp.ranges2().first() {
                *r
            } else {
                continue;
            };
            let (tr1, tr2) = cr.range();
            if nv == v1 {
                if *ts1 < tr2 {
                    *ts1 = tr2;
                }
            } else if *ts2 > tr1 {
                *ts2 = tr1;
            }
        }
    }

    /// `BOPAlgo_PaveFiller::ForceInterfEF`.
    pub(crate) fn force_interf_ef(&mut self) -> Result<()> {
        if !self.is_primary {
            return Ok(());
        }
        let mut mpbs: Vec<PaveBlockHandle> = Vec::new();
        let mut seen: HashSet<u64> = HashSet::new();
        {
            let ds = self.ds();
            let nb_s = ds.nb_source_shapes() as i32;
            for ne in 0..nb_s {
                let si = ds.shape_info(ne);
                if si.shape_type() != ShapeEnum::Edge || !si.has_reference() || si.has_flag() {
                    continue;
                }
                for pb in ds.pave_blocks(ne) {
                    let pbr = ds.real_pave_block(pb);
                    if seen.insert(pbr.id()) {
                        mpbs.push(pbr);
                    }
                }
            }
        }
        self.force_interf_ef_pbs(&mpbs, true)
    }

    pub(crate) fn force_interf_ef_pbs(&mut self, mpbs: &[PaveBlockHandle], add_interf: bool) -> Result<()> {
        if mpbs.is_empty() {
            return Ok(());
        }
        let mut bb_tree = BoxTree::with_capacity(mpbs.len());
        let mut pb_list: Vec<PaveBlockHandle> = Vec::with_capacity(mpbs.len());

        for pb in mpbs {
            let valid = pb.borrow().has_shrunk_data() && self.ds().is_valid_shrunk_data(pb)?;
            if !valid {
                self.fill_shrunk_data(pb)?;
                if !pb.borrow().has_shrunk_data() {
                    continue;
                }
            }
            let (_, _, pb_box, _) = pb.borrow().shrunk_data();
            let idx = pb_list.len() as i32;
            pb_list.push(pb.clone());
            bb_tree.add_bnd(idx, &pb_box)?;
        }
        bb_tree.build();

        let si_check_mode = self.arguments.len() == 1;
        let (fuzz, as_occt) = (self.options.fuzzy_value(), self.is_as_occt);

        struct ForceEfTask {
            ne: i32,
            nf: i32,
            e: Edge,
            f: Face,
            fuzz_use: f64,
            range: Range,
            boxes: [BndBox; 2],
        }
        let mut tasks: Vec<ForceEfTask> = Vec::new();
        let mut blocks: Vec<PaveBlockHandle> = Vec::new();
        let nb_s = self.ds().nb_source_shapes() as i32;

        for nf in 0..nb_s {
            let (shape_type, has_ref, box_f, f_opt) = {
                let si = self.ds().shape_info(nf);
                (
                    si.shape_type(),
                    si.has_reference(),
                    *si.bnd_box(),
                    si.shape().and_then(|s| s.as_face()),
                )
            };
            if shape_type != ShapeEnum::Face || !has_ref {
                continue;
            }
            let Some(f) = f_opt else {
                continue;
            };
            let selected = bb_tree.select(&box_f)?;
            if selected.is_empty() {
                continue;
            }

            let (mvf, mpb_f_ids): (IntSet, HashSet<u64>) = {
                let fi = self.ds().face_info(nf).unwrap();
                let mut mvf = IntSet::new();
                for vs in [fi.vertices_on(), fi.vertices_in(), fi.vertices_sc()] {
                    mvf.extend(vs.iter().copied());
                }
                let mut mpb_ids = HashSet::new();
                for pbs in [fi.pave_blocks_on(), fi.pave_blocks_in(), fi.pave_blocks_sc()] {
                    for pb in pbs.iter() {
                        mpb_ids.insert(pb.id());
                        let (v1, v2) = pb.borrow().indices();
                        mvf.insert(v1);
                        mvf.insert(v2);
                    }
                }
                (mvf, mpb_ids)
            };

            let stype = self.context.surface_adaptor(&f)?.get_type();

            for &sel in &selected {
                let pb = &pb_list[sel as usize];
                if mpb_f_ids.contains(&pb.id()) {
                    continue;
                }
                let (nv1, nv2) = pb.borrow().indices();
                if !mvf.contains(&nv1) || !mvf.contains(&nv2) {
                    continue;
                }
                let ne = if pb.borrow().has_edge() {
                    pb.borrow().edge()
                } else {
                    let orig = pb.borrow().original_edge();
                    if orig < 0 || self.ds().rank(nf) == self.ds().rank(orig) {
                        continue;
                    }
                    orig
                };
                let e = self.edge(ne)?;
                let bac = BRepAdaptorCurve::new(&e)?;
                let (ts0, ts1, _, _) = pb.borrow().shrunk_data();
                let tm = AlgoTools2D::intermediate_point(ts0, ts1);
                let d1_res = bac.d1(tm)?;
                let (p_on_e, ve_tgt) = (d1_res.p, d1_res.d1);
                if ve_tgt.square_magnitude() < precision::REAL_SMALL {
                    continue;
                }
                let (v1, v2) = (self.vertex(nv1)?, self.vertex(nv2)?);
                let tol_check = if si_check_mode {
                    fuzz
                } else {
                    2.0 * bt::tolerance_vertex(&v1).max(bt::tolerance_vertex(&v2))
                };

                let Some((u, v_p, dist_mid, p_on_s)) = self.context.project_point_on_face(&p_on_e, &f)? else {
                    continue;
                };
                if dist_mid > tol_check + fuzz {
                    continue;
                }
                if !self.context.is_point_in_face_2d(&f, &Pnt2d::new(u, v_p))? {
                    continue;
                }

                let mut use_add = true;
                if stype != SurfaceType::Plane || bac.get_type() != CurveType::Line {
                    let vf_norm = occt_gp::Vec3::from_points(&p_on_s, &p_on_e);
                    if vf_norm.square_magnitude() > precision::REAL_SMALL {
                        let cos_a = vf_norm
                            .divided(vf_norm.magnitude())
                            .dot(&ve_tgt.divided(ve_tgt.magnitude()));
                        if cos_a.abs() > 0.4226 {
                            use_add = false;
                        }
                    }
                }

                let mut tol_add = 0.0;
                if use_add {
                    for t_end in [ts0, ts1] {
                        if let Some((_, _, d, _)) = self.context.project_point_on_face(&bac.d0(t_end)?, &f)? {
                            if d < tol_check && d > tol_add {
                                tol_add = d;
                            }
                        }
                    }
                    if tol_add > 0.0 {
                        tol_add -= bt::tolerance_edge(&e) + bt::tolerance_face(&f);
                        if tol_add < 0.0 {
                            tol_add = 0.0;
                        }
                    }
                }

                let do_intersect = if tol_add > 0.0 {
                    true
                } else {
                    !self
                        .fpb_done
                        .get(&nf)
                        .map(|s| s.contains(&pb.id()))
                        .unwrap_or(false)
                };
                if do_intersect {
                    let (rp1, rp2) = pb.borrow().range();
                    blocks.push(pb.clone());
                    tasks.push(ForceEfTask {
                        ne,
                        nf,
                        e,
                        f: f.clone(),
                        fuzz_use: fuzz + tol_add,
                        range: Range::new(rp1, rp2),
                        boxes: [*self.ds().shape_info(ne).bnd_box(), box_f],
                    });
                }
            }
        }

        if tasks.is_empty() {
            return Ok(());
        }

        let made = occt_parallel::map_mut(
            self.options.run_parallel(),
            !tasks.iter().all(|t| is_simple_edge(&t.e) && is_simple_face(&t.f)),
            &mut tasks,
            &mut self.context,
            Context::new,
            |ctx, _, t| edge_face(ctx, &t.e, &t.f, &t.boxes, t.range, t.fuzz_use, true, as_occt),
        );
        let mut mpbli: OrderedPbMap<Vec<i32>> = OrderedPbMap::new();
        for ((task, pb), made) in tasks.into_iter().zip(blocks).zip(made) {
            let Ok((cparts, _)) = made else {
                self.add_intersection_failed_warning(task.e.as_shape(), task.f.as_shape());
                continue;
            };
            if cparts.len() != 1 || cparts[0].shape_type() != ShapeEnum::Edge {
                continue;
            }
            if add_interf {
                let mut ef_i = InterfEF::default();
                ef_i.set_indices(task.ne, task.nf);
                ef_i.set_common_part(cparts[0].clone());
                self.ds_mut().change_interf_ef().push(ef_i);
                self.ds_mut().add_interf(task.ne, task.nf);
            }
            self.ds_mut()
                .change_face_info(task.nf)
                .change_pave_blocks_in()
                .add(pb.clone());
            if add_interf {
                AlgoToolsBOP::fill_map_pb_int(&pb, task.nf, &mut mpbli);
            }
        }

        self.perform_common_blocks_on_faces(&mpbli)
    }
}
