// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BuildFaces.cxx`.

use std::rc::Rc;

use occt_topo::brep::tool as bt;
use occt_topo::{topods, Shape, State};

use crate::build::{Builder, FaceBuilder, ShapeSetClass, WireEdgeSet};
use crate::ds::HDataStructure;
use crate::error::Result;

impl Builder {
    /// `BuildFaces(iS, HDS)`: the faces that the edges of its curves bound on a surface.
    pub fn build_faces_of_surface(&mut self, i_s: i32, hds: &Rc<HDataStructure>) -> Result<()> {
        let a_tbs = hds.surface(i_s);
        let a_tbs_tol = a_tbs.tolerance();
        let mut a_face = Shape::default();
        self.build_tool.make_face(&mut a_face, &a_tbs)?;
        let mut wes = WireEdgeSet::new(&a_face)?;
        let mut s_curves = hds.surface_curves(i_s);
        while s_curves.more() {
            occt_parallel::tick();
            let i_c = s_curves.current()?;
            let cds = hds.curve(i_c);
            for new_edge in self.new_edges(i_c) {
                let mut an_edge = new_edge.clone();
                let e = topods::edge(&an_edge)?;
                if bt::tolerance_edge(&e) < a_tbs_tol {
                    occt_topo::Builder.update_edge_tol(&e, a_tbs_tol)?;
                }
                an_edge.set_orientation(s_curves.orientation(State::In)?);
                if let Some(mut pc) = s_curves.pcurve()? {
                    self.build_tool.pcurve_of_curve(&mut a_face, &mut an_edge, &cds, &mut pc)?;
                    // The C++ moves the curve of the interference itself.
                    s_curves.set_pcurve(pc);
                }
                wes.add_start_element(&an_edge)?;
            }
            s_curves.next();
        }
        let mut fabu = FaceBuilder::from_wire_edge_set(&mut wes, &a_face, false)?;
        let mut face_list = std::mem::take(self.change_new_faces(i_s)?);
        self.make_faces(&a_face, &mut fabu, &mut face_list)?;
        *self.change_new_faces(i_s)? = face_list;
        Ok(())
    }

    /// `BuildFaces(HDS)`.
    pub fn build_faces(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        let n = hds.nb_surfaces();
        self.new_faces = vec![Vec::new(); usize::try_from(n).unwrap_or(0)];
        for i_s in 1..=n {
            self.build_faces_of_surface(i_s, hds)?;
        }
        Ok(())
    }
}
