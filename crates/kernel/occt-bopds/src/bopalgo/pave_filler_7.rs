// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_7.cxx` (OCCT 8.0.2): `MakeSplitEdges`, `SplitEdge`,
//! `MakePCurves`, and `Prepare`.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_topo::nc_map::IntSet;
use crate::shape_ext::ShapeExt;
use std::collections::HashSet;

use occt_bnd::BndBox;
use occt_extrema2::brep_bnd;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomCurve, GeomSurface, Surface};
use occt_gp::precision;
use occt_inttools::Context;
use occt_topo::brep::tool as bt;
use occt_topo::Builder;
use occt_topo::{Edge, Explorer, Face, Orientation, ShapeEnum};

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopalgo::tools::AlgoToolsBOP;
use crate::bopds::{CommonBlockHandle, Pair, PaveBlockHandle, ShapeInfo};
use occt_brepbuilder2::brep_lib::missing_pcurve_on_plane;

use crate::boptools::parallel::{is_simple_edge, is_simple_face};
use crate::boptools::{AlgoTools, AlgoTools2D};
use crate::error::{Error, Result};

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::Prepare`.
    pub(crate) fn prepare(&mut self) {
        if self.non_destructive {
            return;
        }
        let types = [ShapeEnum::Vertex, ShapeEnum::Edge, ShapeEnum::Face];
        let mut mf_ids: Vec<i32> = Vec::new();
        let mut seen: IntSet = IntSet::new();
        for t in types {
            let pairs = {
                let (Some(ds), Some(iter)) = (&self.ds, &mut self.iterator) else {
                    return;
                };
                iter.collect_pairs(ds, t, ShapeEnum::Face)
            };
            for (_, nf) in pairs {
                if seen.insert(nf) {
                    if let Some(f) = self.ds().shape(nf).as_face() {
                        if is_based_on_plane(&f) {
                            mf_ids.push(nf);
                        }
                    }
                }
            }
        }
        if mf_ids.is_empty() {
            return;
        }

        // All curves first, then the edges: a curve on a plane that is computed on the way is not stored.
        let mut made: Vec<(Edge, Face, HCurve2d)> = Vec::new();
        for nf in mf_ids {
            let Some(f) = self.ds().shape(nf).as_face() else {
                continue;
            };
            let mut exp = Explorer::new(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape);
            while exp.more() {
                if let Some(e) = exp.current().as_edge() {
                    if let Some(c) = missing_pcurve_on_plane(&e, &f) {
                        made.push((e, f.clone(), c));
                    }
                }
                exp.next();
            }
        }
        for (e, f, c) in made {
            let _ = Builder.update_edge_pcurve_face(&e, Some(c), &f, bt::tolerance_edge(&e));
        }
    }

    /// `BOPAlgo_PaveFiller::MakeSplitEdges`.
    pub(crate) fn make_split_edges(&mut self) -> Result<()> {
        if self.ds().pave_blocks_pool().is_empty() {
            return Ok(());
        }
        self.update_common_blocks_with_sd_vertices();

        struct SplitTask {
            pb: PaveBlockHandle,
            cb: Option<CommonBlockHandle>,
            e: Edge,
            v1: occt_topo::Vertex,
            t1: f64,
            v2: occt_topo::Vertex,
            t2: f64,
        }
        let mut tasks: Vec<SplitTask> = Vec::new();
        let mut mcb: HashSet<u64> = HashSet::new();

        let nb_pbp = self.ds().pave_blocks_pool().len();
        for i in 0..nb_pbp {
            let lpb_len = self.ds().pave_blocks_pool()[i].len();
            let lpb: Vec<PaveBlockHandle> = self.ds().pave_blocks_pool()[i].clone();
            for mut pb in lpb {
                let mut ne = pb.borrow().original_edge();
                if self.ds().shape_info(ne).has_flag() {
                    continue;
                }
                let cb_opt = self.ds().common_block(&pb);
                if let Some(ref cb) = cb_opt {
                    if !mcb.insert(cb.id()) {
                        continue;
                    }
                }
                let (mut nv1, mut nv2) = pb.borrow().indices();
                let bv1 = self.ds().is_new_shape(nv1);
                let bv2 = self.ds().is_new_shape(nv2);
                if !bv1 && !bv2 && (!self.non_destructive || cb_opt.is_none()) {
                    if let Some(ref cb) = cb_opt {
                        let pbs_cb = cb.borrow().pave_blocks().to_vec();
                        let found_single = pbs_cb.iter().find(|p| {
                            let orig = p.borrow().original_edge();
                            self.ds().pave_blocks(orig).len() == 1
                        });
                        if let Some(single_pb) = found_single {
                            let ne_single = single_pb.borrow().original_edge();
                            cb.borrow_mut().set_real_pave_block(single_pb);
                            cb.borrow_mut().set_edge(ne_single);
                            let tol = self.ds.as_ref().map_or(0.0, |ds| {
                                AlgoToolsBOP::compute_tolerance_of_cb(cb, ds, &mut self.context)
                            });
                            self.update_edge_tolerance(ne_single, tol);
                            continue;
                        }
                    } else if lpb_len == 1 {
                        pb.borrow_mut().set_edge(ne);
                        continue;
                    }
                }

                if let Some(ref cb) = cb_opt {
                    pb = cb.borrow().pave_block1().clone();
                    ne = pb.borrow().original_edge();
                    let (v1, v2) = pb.borrow().indices();
                    nv1 = v1;
                    nv2 = v2;
                }
                let (t1, t2) = pb.borrow().range();
                let (Some(mut e), Some(mut v1), Some(mut v2)) = (
                    self.ds().shape(ne).as_edge(),
                    self.ds().shape(nv1).as_vertex(),
                    self.ds().shape(nv2).as_vertex(),
                ) else {
                    continue;
                };
                e.set_orientation(Orientation::Forward);
                v1.set_orientation(Orientation::Forward);
                v2.set_orientation(Orientation::Reversed);
                tasks.push(SplitTask {
                    pb,
                    cb: cb_opt,
                    e,
                    v1,
                    t1,
                    v2,
                    t2,
                });
            }
        }

        // All edges are made before the data structure changes. An edge from infinity to infinity has no box: then the
        // whole intersection fails.
        let mut made = Vec::with_capacity(tasks.len());
        for task in &tasks {
            let tol = match (&task.cb, self.ds.as_ref()) {
                (Some(cb), Some(ds)) => AlgoToolsBOP::compute_tolerance_of_cb(cb, ds, &mut self.context),
                _ => 0.0,
            };
            let sp = AlgoTools::make_split_edge(&task.e, Some(&task.v1), task.t1, Some(&task.v2), task.t2)?;
            let mut bx = BndBox::new();
            brep_bnd::add(sp.as_shape(), &mut bx)?;
            let gap = bx.get_gap();
            bx.set_gap(gap + precision::confusion());
            made.push((tol, sp, bx));
        }
        for (task, (tol, sp, bx)) in tasks.into_iter().zip(made) {
            let (v1_idx, v2_idx) = task.pb.borrow().indices();
            let mut si = ShapeInfo::new();
            si.set_shape_type(ShapeEnum::Edge);
            si.set_shape(sp.into_shape());
            si.set_box(bx);
            *si.change_sub_shapes() = vec![v1_idx, v2_idx];
            let n_sp = self.ds_mut().append_shape_info(si);

            if let Some(cb) = task.cb {
                self.update_edge_tolerance(n_sp, tol);
                cb.borrow_mut().set_edge(n_sp);
            } else {
                task.pb.borrow_mut().set_edge(n_sp);
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::SplitEdge`.
    pub(crate) fn split_edge(&mut self, ne: i32, nv1: i32, t1: f64, nv2: i32, t2: f64) -> Result<i32> {
        let (mut e, mut v1, mut v2) = (self.edge(ne)?, self.vertex(nv1)?, self.vertex(nv2)?);
        e.set_orientation(Orientation::Forward);
        v1.set_orientation(Orientation::Forward);
        v2.set_orientation(Orientation::Reversed);
        let sp = AlgoTools::make_split_edge(&e, Some(&v1), t1, Some(&v2), t2)?;
        let mut bx = BndBox::new();
        brep_bnd::add(sp.as_shape(), &mut bx)?;
        let gap = bx.get_gap();
        bx.set_gap(gap + precision::confusion());
        let mut si = ShapeInfo::new();
        si.set_shape_type(ShapeEnum::Edge);
        si.set_shape(sp.into_shape());
        si.set_box(bx);
        Ok(self.ds_mut().append_shape_info(si))
    }

    /// `BOPAlgo_PaveFiller::MakePCurves`.
    pub(crate) fn make_pcurves(&mut self) {
        if self.avoid_build_pcurve
            || (!self.section_attribute.pcurve_on_s1 && !self.section_attribute.pcurve_on_s2)
        {
            return;
        }

        let mut tasks: Vec<MpcTask> = Vec::new();

        {
            let ds = self.ds();
            for fi in ds.face_info_pool() {
                let nf1 = fi.index();
                let Some(mut f1f) = ds.shape(nf1).as_face() else {
                    continue;
                };
                f1f.set_orientation(Orientation::Forward);

                for pb in fi.pave_blocks_in().iter() {
                    let ne = pb.borrow().edge();
                    if ne < 0 {
                        continue;
                    }
                    if let Some(e) = ds.shape(ne).as_edge() {
                        tasks.push(MpcTask {
                            e,
                            f: f1f.clone(),
                            ez: None,
                            update_verts: false,
                        });
                    }
                }

                for pb in fi.pave_blocks_on().iter() {
                    let ne = pb.borrow().edge();
                    if ne < 0 {
                        continue;
                    }
                    let Some(e) = ds.shape(ne).as_edge() else {
                        continue;
                    };
                    if AlgoTools2D::has_curve_on_surface(&e, &f1f) {
                        continue;
                    }
                    let mut ez_opt = None;
                    if let Some(cb) = ds.common_block(pb) {
                        let lpb = cb.borrow().pave_blocks().to_vec();
                        if lpb.len() >= 2 {
                            for pbx in lpb {
                                if pbx == *pb {
                                    continue;
                                }
                                let nex = pbx.borrow().original_edge();
                                let Some(ex) = ds.shape(nex).as_edge() else {
                                    continue;
                                };
                                if !AlgoTools2D::has_curve_on_surface(&ex, &f1f) {
                                    continue;
                                }
                                let mut ez = ex;
                                ez.set_orientation(Orientation::Forward);
                                let (v1x, v2x) = pbx.borrow().indices();
                                let (t1x, t2x) = pbx.borrow().range();
                                if let (Some(mut av1), Some(mut av2)) = (
                                    ds.shape(v1x).as_vertex(),
                                    ds.shape(v2x).as_vertex(),
                                ) {
                                    av1.set_orientation(Orientation::Forward);
                                    av2.set_orientation(Orientation::Reversed);
                                    ez_opt = Some((ez, av1, t1x, av2, t2x));
                                    break;
                                }
                            }
                        }
                    }
                    tasks.push(MpcTask {
                        e,
                        f: f1f.clone(),
                        ez: ez_opt,
                        update_verts: false,
                    });
                }
            }

            let bpc = [
                self.section_attribute.pcurve_on_s1,
                self.section_attribute.pcurve_on_s2,
            ];
            if bpc[0] || bpc[1] {
                let mut ef_pairs: HashSet<Pair> = HashSet::new();
                for ff in ds.interf_ff() {
                    let curves = ff.curves();
                    if curves.is_empty() {
                        continue;
                    }
                    let (nf0, nf1) = ff.indices();
                    let nfs = [nf0, nf1];
                    let (Some(mut f0), Some(mut f1)) = (
                        ds.shape(nf0).as_face(),
                        ds.shape(nf1).as_face(),
                    ) else {
                        continue;
                    };
                    f0.set_orientation(Orientation::Forward);
                    f1.set_orientation(Orientation::Forward);
                    let ffs = [f0, f1];
                    for nc in curves {
                        for pb in nc.pave_blocks() {
                            let ne = pb.borrow().edge();
                            if ne < 0 {
                                continue;
                            }
                            let Some(e) = ds.shape(ne).as_edge() else {
                                continue;
                            };
                            for m in 0..2 {
                                if bpc[m] && ef_pairs.insert(Pair::from_indices(ne, nfs[m])) {
                                    tasks.push(MpcTask {
                                        e: e.clone(),
                                        f: ffs[m].clone(),
                                        ez: None,
                                        update_verts: true,
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }

        // Each curve is worked out on a copy of its edge, so the order of the tasks does not matter. Below, everything
        // is attached in that order.
        let simple = |t: &MpcTask| is_simple_edge(&t.e) && is_simple_face(&t.f);
        let long = !tasks.iter().all(simple);
        let mut made = occt_parallel::map_mut(
            self.options.run_parallel(),
            long,
            &mut tasks,
            &mut self.context,
            Context::new,
            |ctx, _, task| task.perform(ctx),
        );
        for (task, made) in tasks.iter().zip(&mut made) {
            if let (true, Ok((copy, _))) = (task.update_verts, &*made) {
                if let Err(e) = update_vertices_on_face(copy, &task.f) {
                    *made = Err(e);
                }
            }
        }
        for (task, made) in tasks.into_iter().zip(made) {
            match made {
                Err(_) => self
                    .options
                    .report_mut()
                    .add_warning_with_shapes(AlertKind::BuildingPCurveFailed, &[task.e.as_shape(), task.f.as_shape()]),
                Ok((_, None)) => {}
                Ok((_, Some((c2d, tol)))) => {
                    let _ = Builder.update_edge_pcurve_face(&task.e, Some(c2d), &task.f, tol);
                }
            }
        }
    }
}

/// `BOPAlgo_MPC`: an edge that needs a curve on a face, and another edge that may have it already.
struct MpcTask {
    e: Edge,
    f: Face,
    ez: Option<(Edge, occt_topo::Vertex, f64, occt_topo::Vertex, f64)>,
    update_verts: bool,
}

impl MpcTask {
    /// `BOPAlgo_MPC::Perform`: the edge or a copy of it that has the curve, and the curve if it is new.
    fn perform(&self, ctx: &mut Context) -> Result<(Edge, Option<(HCurve2d, f64)>)> {
        let (c2d, f, l, _) = bt::curve_on_surface(&self.e, &self.f);
        let Some(c2d) = c2d else {
            let copy = AlgoTools::copy_edge(&self.e)?;
            let mut attached = false;
            if let Some((ez, v1, t1, v2, t2)) = &self.ez {
                let sp = AlgoTools::make_split_edge(ez, Some(v1), *t1, Some(v2), *t2)?;
                attached = AlgoTools2D::attach_existing_pcurve(&sp, &copy, &self.f, ctx)? == 0;
            }
            if !attached {
                AlgoTools2D::build_pcurve_for_edge_on_face(&copy, &self.f, ctx)?;
            }
            let c2d = bt::curve_on_surface(&copy, &self.f).0.ok_or(Error::NoSuchObject("BOPAlgo_MPC: no curve"))?;
            let tol = bt::tolerance_edge(&copy);
            return Ok((copy, Some((c2d, tol))));
        };
        // On a periodic surface the curve is moved into the range of the face.
        let bas = ctx.surface_adaptor(&self.f)?;
        if bas.is_u_periodic() || bas.is_v_periodic() {
            let adjusted = AlgoTools2D::adjust_pcurve_on_surf(&bas.clone(), f, l, &c2d)?;
            if !std::sync::Arc::ptr_eq(&adjusted, &c2d) {
                return Ok((self.e.clone(), Some((adjusted, bt::tolerance_edge(&self.e)))));
            }
        }
        Ok((self.e.clone(), None))
    }
}

/// `UpdateVertices`: the tolerance of a vertex covers how far the edge's curve on the face is away from the edge there.
fn update_vertices_on_face(e: &Edge, f: &Face) -> Result<()> {
    let mut ef = e.clone();
    ef.set_orientation(Orientation::Forward);
    let (v0, v1) = occt_topo::top_exp::vertices(&ef, false);
    let null = Error::NoSuchObject("BOPAlgo_PaveFiller, UpdateVertices");
    let s = bt::surface_transformed(f)?.ok_or(null.clone())?;
    let (c3d, _, _) = bt::curve_transformed(&ef)?;
    let (c2d, t0, t1, _) = bt::curve_on_surface(&ef, f);
    let (Some(c3d), Some(c2d)) = (c3d, c2d) else { return Err(null) };
    for (v, t) in [(v0, t0), (v1, t1)] {
        let tol = bt::tolerance_vertex(&v);
        let p2d = c2d.value(t)?;
        let d2 = c3d.value(t)?.square_distance(&s.value(p2d.x(), p2d.y())?);
        if d2 > tol * tol {
            Builder.update_vertex_tol(&v, d2.sqrt() + AlgoTools::d_tolerance())?;
        }
    }
    Ok(())
}

fn is_based_on_plane(f: &Face) -> bool {
    let (Some(s), _) = bt::surface(f) else {
        return false;
    };
    match s.as_ref() {
        Surface::Plane(_) => true,
        Surface::RectangularTrimmed(rts) => matches!(rts.basis_surface().as_ref(), Surface::Plane(_)),
        _ => false,
    }
}
