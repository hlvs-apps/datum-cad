// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPAlgo_PaveFiller_11.cxx` (OCCT 8.0.2): `CheckSelfInterference`.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use occt_topo::nc_map::{IntMap, IntSet};
use std::collections::HashSet;

use occt_topo::{Shape, ShapeEnum};

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::PaveFiller;

impl PaveFiller {
    /// `BOPAlgo_PaveFiller::CheckSelfInterference`.
    pub(crate) fn check_self_interference(&mut self) {
        if self.arguments.len() == 1 {
            return;
        }
        // The shapes that meet though they belong to one argument, warning by warning.
        let mut acquired: Vec<Vec<Shape>> = Vec::new();
        {
            let ds = self.ds();
            let nb_r = ds.nb_ranges();
            for i in 0..nb_r {
                let r = *ds.range(i);
                // By vertex or edge the shapes that hold it, both in the order in which they come.
                let mut order: Vec<i32> = Vec::new();
                let mut mcsi: IntMap<Vec<i32>> = IntMap::new();
                let mut add = |n: i32, j: i32| {
                    if !mcsi.contains_key(&n) {
                        order.push(n);
                    }
                    let holders = mcsi.or_default(n);
                    if !holders.contains(&j) {
                        holders.push(j);
                    }
                };
                let mut cb_fence: HashSet<u64> = HashSet::new();

                for j in r.first()..=r.last() {
                    let si = ds.shape_info(j);
                    if !si.has_reference() {
                        continue;
                    }
                    match si.shape_type() {
                        ShapeEnum::Edge => {
                            if si.has_flag() {
                                continue;
                            }
                            let mut sub_s: IntSet = IntSet::new();
                            for &nv in si.sub_shapes() {
                                sub_s.insert(ds.get_same_domain_index(nv));
                            }
                            let lpb = ds.pave_blocks(j);
                            let analyze_v = lpb.len() > 1;
                            for pb in lpb {
                                if analyze_v {
                                    let (v0, v1) = pb.borrow().indices();
                                    for nv in [v0, v1] {
                                        if !r.contains(nv) && !sub_s.contains(&nv) {
                                            add(nv, j);
                                        }
                                    }
                                }
                                if let Some(cb) = ds.common_block(pb) {
                                    if cb_fence.insert(cb.id()) {
                                        let edges: Vec<Shape> = cb
                                            .borrow()
                                            .pave_blocks()
                                            .iter()
                                            .map(|p| p.borrow().original_edge())
                                            .filter(|&ne| r.contains(ne))
                                            .map(|ne| ds.shape(ne).clone())
                                            .collect();
                                        if edges.len() > 1 {
                                            acquired.push(edges);
                                        }
                                    }
                                }
                            }
                        }
                        ShapeEnum::Face => {
                            if let Some(fi) = ds.face_info(j) {
                                for vset in [fi.vertices_in(), fi.vertices_sc()] {
                                    for &nv in vset {
                                        add(nv, j);
                                    }
                                }
                                for pbs in [fi.pave_blocks_in(), fi.pave_blocks_sc()] {
                                    for pb in pbs.iter() {
                                        let ne = pb.borrow().edge();
                                        if ne >= 0 {
                                            add(ne, j);
                                        }
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }

                for n in &order {
                    let holders = mcsi.get(n).map_or(&[][..], |h| &h[..]);
                    if holders.len() > 1 {
                        acquired.push(holders.iter().map(|&n| ds.shape(n).clone()).collect());
                    }
                }
            }
        }

        for shapes in &acquired {
            let shapes: Vec<&Shape> = shapes.iter().collect();
            self.options.report_mut().add_warning_with_shapes(AlertKind::AcquiredSelfIntersection, &shapes);
        }
    }
}
