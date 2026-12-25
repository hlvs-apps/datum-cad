// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_8.cxx` (OCCT 8.0.2): Degenerated edges (`ProcessDE`).
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::GeomCurve2d;
use occt_gp::precision;
use occt_int2d::GInter;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, Orientation, ShapeEnum, Vertex};

use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopds::{Pave, PaveBlockHandle, ShapeInfo};
use crate::error::{Error, Result};

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::ProcessDE`.
    pub(crate) fn process_de(&mut self) -> Result<()> {
        let nb_s = self.ds().nb_source_shapes() as i32;
        for edge_idx in 0..nb_s {
            let si = self.ds().shape_info(edge_idx);
            let (has_flag, nf) = si.has_flag_out();
            if si.shape_type() != ShapeEnum::Edge || !has_flag {
                continue;
            }
            let first = *si.sub_shapes().first().ok_or(Error::NoSuchObject("BOPAlgo_PaveFiller::ProcessDE: no vertex"))?;
            let nf_type = self.ds().shape_info(nf).shape_type();
            let nv = self.ds().get_same_domain_index(first);

            if nf_type == ShapeEnum::Face {
                let lpb_out = self.find_pave_blocks(nv, nf);
                if !lpb_out.is_empty() {
                    let Some(pbd) = self.ds_mut().change_pave_blocks(edge_idx)?.first().cloned() else {
                        continue;
                    };
                    self.fill_paves_de(nv, edge_idx, nf, &lpb_out, &pbd)?;
                    self.ds_mut().update_pave_block(&pbd);
                }
                self.make_split_edge_de(edge_idx, nf)?;
            } else if nf_type == ShapeEnum::Edge {
                let e = Edge::from_shape_unchecked(self.ds().shape(edge_idx).empty_copied());
                let bb = occt_topo::Builder;
                bb.add(e.as_shape(), self.vertex(nv)?.as_shape())?;
                bb.degenerated(&e, true)?;
                bb.update_edge_tol(&e, precision::confusion())?;
                let mut si = ShapeInfo::new();
                si.set_shape_type(ShapeEnum::Edge);
                si.set_shape(e.into_shape());
                let n_en = self.ds_mut().append_shape_info(si);
                if let Some(pbd) = self.ds_mut().change_pave_blocks(edge_idx)?.first() {
                    pbd.borrow_mut().set_edge(n_en);
                }
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::FindPaveBlocks`.
    pub(crate) fn find_pave_blocks(&mut self, pave_index: i32, face_index: i32) -> Vec<PaveBlockHandle> {
        let mut found = Vec::new();
        let fi = self.ds_mut().change_face_info(face_index);
        for set in [fi.pave_blocks_in(), fi.pave_blocks_on(), fi.pave_blocks_sc()] {
            for pb in set.iter() {
                let (v1, v2) = pb.borrow().indices();
                if pave_index == v1 || pave_index == v2 {
                    found.push(pb.clone());
                }
            }
        }
        found
    }

    /// `BOPAlgo_PaveFiller::MakeSplitEdge(nDE, nDF)`.
    pub(crate) fn make_split_edge_de(&mut self, n_de: i32, n_df: i32) -> Result<()> {
        let mut de = self.edge(n_de)?;
        de.set_orientation(Orientation::Forward);
        let df = self.face(n_df)?;

        let pbs: Vec<PaveBlockHandle> = self.ds_mut().change_pave_blocks(n_de)?.to_vec();
        let nb_pb = pbs.len();
        for pb in pbs {
            let (nv1, t1) = pb.borrow().pave1().contents();
            let (nv2, t2) = pb.borrow().pave2().contents();
            if self.ds().is_new_shape(nv1) || nb_pb > 1 {
                let (mut v1, mut v2) = (self.vertex(nv1)?, self.vertex(nv2)?);
                v1.set_orientation(Orientation::Forward);
                v2.set_orientation(Orientation::Reversed);
                let sp = make_split_edge_1(&de, &df, &v1, t1, &v2, t2)?;
                let mut si = ShapeInfo::new();
                si.set_shape_type(ShapeEnum::Edge);
                si.set_shape(sp.into_shape());
                let n_sp = self.ds_mut().append_shape_info(si);
                pb.borrow_mut().set_edge(n_sp);
            } else {
                // Clear before resetting reference: `change_pave_blocks` allocates a new
                // pool entry if `reference < 0` (unlike C++'s cached `aLPB` reference).
                self.ds_mut().change_pave_blocks(n_de)?.clear();
                self.ds_mut().change_shape_info(n_de).set_reference(-1);
                break;
            }
        }
        Ok(())
    }

    /// `BOPAlgo_PaveFiller::FillPaves`.
    fn fill_paves_de(
        &mut self,
        n_vd: i32,
        n_ed: i32,
        n_fd: i32,
        lpb_out: &[PaveBlockHandle],
        pbd: &PaveBlockHandle,
    ) -> Result<()> {
        let (dv, de, df) = (self.vertex(n_vd)?, self.edge(n_ed)?, self.face(n_fd)?);
        let tol_v = bt::tolerance_vertex(&dv);
        let bas = self.context.surface_adaptor(&df)?;
        let u_res = bas.u_resolution(tol_v);
        let v_res = bas.v_resolution(tol_v);
        let tol_int = precision::p_confusion().max(u_res.max(v_res));

        let (Some(c2d_de), td1, td2, _) = bt::curve_on_surface(&de, &df) else {
            return Ok(());
        };
        let (p1, p2) = (c2d_de.value(td1)?, c2d_de.value(td2)?);
        let u_dir = (p1.y() - p2.y()).abs() < precision::p_confusion();
        let tol_cmp = precision::p_confusion().max(if u_dir { u_res } else { v_res });

        let gac1 = occt_geom::Geom2dAdaptorCurve::with_bounds(&c2d_de, td1, td2)?;

        for pb in lpb_out {
            let ne = pb.borrow().edge();
            if ne < 0 {
                continue;
            }
            let e = self.edge(ne)?;
            let (Some(c2d), t1, t2, _) = bt::curve_on_surface(&e, &df) else {
                continue;
            };
            let gac2 = if matches!(c2d.as_ref(), occt_geom::geom2d::Curve2d::Line(_)) {
                occt_geom::Geom2dAdaptorCurve::new(&c2d)?
            } else {
                occt_geom::Geom2dAdaptorCurve::with_bounds(&c2d, t1, t2)?
            };
            let mut gi = GInter::new();
            gi.perform(&gac1, &gac2, tol_int, tol_int)?;
            let nb_points = if gi.is_done() { gi.nb_points()? } else { 0 };
            for i in 1..=nb_points {
                add_split_point(pbd, Pave::from(n_vd, gi.point(i)?.param_on_first()), tol_cmp);
            }
            if nb_points == 0 {
                // The end of the edge, brought onto the degenerated edge.
                let t = if n_vd == pb.borrow().pave1().index() {
                    pb.borrow().pave1().parameter()
                } else {
                    pb.borrow().pave2().parameter()
                };
                let nearest = ProjectPointOnCurve2d::init(&c2d.value(t)?, &c2d_de, td1, td2)?;
                if nearest.nb_points() > 0 {
                    add_split_point(pbd, Pave::from(n_vd, nearest.lower_distance_parameter()?), tol_cmp);
                }
            }
        }
        Ok(())
    }
}

fn make_split_edge_1(e_in: &Edge, f: &Face, v1: &Vertex, p1: f64, v2: &Vertex, p2: f64) -> Result<Edge> {
    let e = Edge::from_shape_unchecked(e_in.as_shape().empty_copied());
    let bb = occt_topo::Builder;
    bb.add(e.as_shape(), v1.as_shape())?;
    bb.add(e.as_shape(), v2.as_shape())?;
    bb.range_face(&e, f, p1, p2)?;
    bb.degenerated(&e, true)?;
    bb.update_edge_tol(&e, 1.0e-7)?;
    Ok(e)
}

fn add_split_point(pbd: &PaveBlockHandle, pave: Pave, tol: f64) -> bool {
    let (td1, td2) = pbd.borrow().range();
    let t = pave.parameter();
    if t - td1 < tol || td2 - t < tol {
        return false;
    }
    if pbd.borrow().contains_parameter(t, tol).is_some() {
        return false;
    }
    pbd.borrow_mut().append_ext_pave1(pave);
    true
}
