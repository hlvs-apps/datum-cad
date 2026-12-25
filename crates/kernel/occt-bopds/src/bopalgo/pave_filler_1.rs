// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_1.cxx` (OCCT 8.0.2): Vertex/Vertex intersections.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_topo::nc_map::IntMap;
use crate::shape_ext::ShapeExt;

use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::{ShapeEnum, Vertex};

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopalgo::tools::AlgoToolsBOP;
use crate::bopds::{InterfVV, ShapeInfo};
use crate::boptools::AlgoTools;

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::PerformVV`.
    pub(crate) fn perform_vv(&mut self) {
        let pairs = {
            let (Some(ds), Some(iter)) = (&self.ds, &mut self.iterator) else {
                return;
            };
            iter.collect_pairs(ds, ShapeEnum::Vertex, ShapeEnum::Vertex)
        };
        if pairs.is_empty() {
            return;
        }

        let fuzz = self.options.fuzzy_value();
        let mut order: Vec<i32> = Vec::new();
        let mut mili: IntMap<Vec<i32>> = IntMap::new();

        {
            let ds = self.ds();
            for (n1, n2) in pairs {
                if ds.has_interf(n1, n2) {
                    AlgoToolsBOP::fill_map_int(n1, n2, &mut order, &mut mili);
                    continue;
                }
                let n1_sd = ds.get_same_domain_index(n1);
                let n2_sd = ds.get_same_domain_index(n2);
                let (Some(v1), Some(v2)) =
                    (ds.shape(n1_sd).as_vertex(), ds.shape(n2_sd).as_vertex())
                else {
                    continue;
                };
                if AlgoTools::compute_vv(&v1, &v2, fuzz) == 0 {
                    AlgoToolsBOP::fill_map_int(n1, n2, &mut order, &mut mili);
                }
            }
        }

        let blocks = AlgoToolsBOP::make_blocks_int(&order, &mili);
        for li in &blocks {
            self.make_sd_vertices(li, true);
        }

        let sd_keys: Vec<i32> = self.ds().shapes_sd_ref().keys().copied().collect();
        for n1 in sd_keys {
            self.ds_mut().init_pave_blocks_for_vertex(n1);
        }
    }

    /// `BOPAlgo_PaveFiller::MakeSDVertices`.
    pub(crate) fn make_sd_vertices(&mut self, vert_indices: &[i32], add_interfs: bool) -> i32 {
        let mut sd_idx: i32 = -1;
        let mut lv: Vec<Vertex> = Vec::new();
        let mut vsd_opt: Option<Vertex> = None;

        {
            let ds = self.ds();
            for &nx in vert_indices {
                if let Some(nsd1) = ds.has_shape_sd(nx) {
                    if let Some(v_sd1) = ds.shape(nsd1).as_vertex() {
                        if sd_idx == -1 {
                            vsd_opt = Some(v_sd1.clone());
                            sd_idx = nsd1;
                        } else {
                            lv.push(v_sd1.clone());
                        }
                    }
                }
                if let Some(v) = ds.shape(nx).as_vertex() {
                    lv.push(v.clone());
                }
            }
        }

        let Some(vn_made) = AlgoTools::make_vertex(&lv) else {
            return -1;
        };

        let (nv, vn) = if sd_idx != -1 {
            let vsd = vsd_opt.unwrap();
            // The point and the tolerance are set, not widened.
            if let Some(mut tv) = vsd.as_shape().tshape().and_then(|t| t.vertex_data_mut()) {
                tv.pnt = bt::pnt(&vn_made);
                tv.tolerance = bt::tolerance_vertex(&vn_made);
            }
            (sd_idx, vsd)
        } else {
            let mut si = ShapeInfo::new();
            si.set_shape_type(ShapeEnum::Vertex);
            si.set_shape(vn_made.clone().into_shape());
            let idx = self.ds_mut().append_shape_info(si);
            (idx, vn_made)
        };

        {
            let ds = self.ds_mut();
            // A vertex that is moved keeps the box it had and adds its new place.
            let bx = ds.change_shape_info(nv).change_box();
            bx.add_pnt(&bt::pnt(&vn));
            bx.set_gap(bt::tolerance_vertex(&vn) + precision::confusion());
        }

        for i in 0..vert_indices.len() {
            let n1 = vert_indices[i];
            self.ds_mut().add_shape_sd(n1, nv);
            let r1 = self.ds().rank(n1);
            for &n2 in &vert_indices[i + 1..] {
                if r1 >= 0 && r1 == self.ds().rank(n2) {
                    self.warn_of_pair(AlertKind::SelfInterferingShape, n1, n2);
                }
                if add_interfs && self.ds_mut().add_interf(n1, n2) {
                    let mut vv = InterfVV::default();
                    vv.set_indices(n1, n2);
                    vv.set_index_new(nv);
                    self.ds_mut().change_interf_vv().push(vv);
                }
            }
        }

        nv
    }
}
