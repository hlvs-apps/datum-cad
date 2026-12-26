// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_makeedges.cxx`: the function of the file that `HBuilder` reaches.

use occt_topo::brep::tool as bt;
use occt_topo::{topods, Explorer, Orientation, Shape, ShapeEnum};

use crate::build::{Builder, EdgeBuilder};
use crate::error::Result;
use crate::tool::split_e;

/// A new edge of an `EdgeBuilder` and the vertices that were put on it.
pub(crate) struct NewEdge {
    pub(crate) edge: Shape,
    /// The vertices, with the orientation they had in the builder.
    pub(crate) added: Vec<(Shape, Orientation)>,
}

impl Builder {
    /// The part that `MakeEdges` and `GEDBUMakeEdges` have in common: a copy of the edge `ef` with the vertices of the
    /// current edge of the builder. `None` for less than two vertices. A vertex that shares its domain with others is
    /// replaced by their reference. One with an orientation, or at a parameter, that the edge has already is left out.
    pub(crate) fn new_edge(&self, ef: &Shape, edbu: &mut EdgeBuilder) -> Result<Option<NewEdge>> {
        let hds = self.hds()?;
        let mut nloop = 0;
        edbu.init_vertex();
        while edbu.more_vertex() {
            occt_parallel::tick();
            nloop += 1;
            edbu.next_vertex();
        }
        if nloop <= 1 {
            return Ok(None);
        }
        let mut new = NewEdge { edge: Shape::default(), added: Vec::new() };
        self.build_tool.copy_edge(ef, &mut new.edge)?;

        edbu.init_vertex();
        while edbu.more_vertex() {
            occt_parallel::tick();
            let mut v = edbu.vertex()?;
            let par_v = edbu.parameter()?;
            edbu.next_vertex();
            let v_ori = v.orientation();
            if hds.has_same_domain(&v, true) {
                v = hds.shape(hds.same_domain_reference(&v), true).oriented(v_ori);
            }
            if v_ori == Orientation::External {
                continue;
            }
            let mut equafound = false;
            for ve in Explorer::find(&new.edge, ShapeEnum::Vertex) {
                equafound = v.is_equal(&ve)
                    || match ve.orientation() {
                        ori_ve @ (Orientation::Forward | Orientation::Reversed) => v_ori == ori_ve,
                        _ => par_v == bt::parameter(&topods::vertex(&ve)?, &topods::edge(&new.edge)?)?,
                    };
                if equafound {
                    break;
                }
            }
            if !equafound {
                self.build_tool.add_edge_vertex(&mut new.edge, &v)?;
                self.build_tool.parameter(&new.edge, &v, par_v)?;
                new.added.push((v, v_ori));
            }
        }
        Ok(Some(new))
    }

    /// `GEDBUMakeEdges(EF, EDBU, LOE)`: appends the edges of the builder that have one FORWARD and one REVERSED
    /// vertex, split at their INTERNAL vertices.
    pub fn gedbu_make_edges(&self, ef: &Shape, edbu: &mut EdgeBuilder, loe: &mut Vec<Shape>) -> Result<()> {
        edbu.init_edge();
        while edbu.more_edge() {
            occt_parallel::tick();
            if let Some(new) = self.new_edge(ef, edbu)? {
                let count = |o: Orientation| new.added.iter().filter(|(_, ori)| *ori == o).count();
                if count(Orientation::Forward) == 1 && count(Orientation::Reversed) == 1 {
                    let tosplit = count(Orientation::Internal) > 0;
                    if !tosplit || !split_e(&topods::edge(&new.edge)?, loe)? {
                        loe.push(new.edge);
                    }
                }
            }
            edbu.next_edge();
        }
        Ok(())
    }
}
