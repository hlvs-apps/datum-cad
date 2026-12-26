// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Merge.cxx`.

use occt_check::{Analyzer, Status};
use occt_topo::topods::Iterator;
use occt_topo::{
    top_exp, topods, IndexedDataMapOfShapeListOfShape, Shape, ShapeEnum, State,
};

use crate::build::{reverse, top_type, Builder, EdgeBuilder, FaceBuilder, ShellFaceSet, SolidBuilder};
use crate::ds::ListOfShapeOn1State;
use crate::error::Result;
use crate::tool::ShapeExplorer;

impl Builder {
    /// `Merged(S, ToBuild)`: the shapes that `S` became.
    pub fn merged(&self, s: &Shape, to_build: State) -> &[Shape] {
        let m = match to_build {
            State::Out => &self.merged_out,
            State::In => &self.merged_in,
            State::On => &self.merged_on,
            State::Unknown => return &[],
        };
        m.seek(s).map_or(&[], |l| l.list_on_state())
    }

    pub fn change_merged(&mut self, s: &Shape, to_build: State) -> &mut Vec<Shape> {
        let m = match to_build {
            State::Out => &mut self.merged_out,
            State::In => &mut self.merged_in,
            State::On => &mut self.merged_on,
            State::Unknown => return &mut self.empty_shape_list,
        };
        let i = m.add(s, ListOfShapeOn1State::new());
        m.change_from_index(i).change_list_on_state()
    }

    /// `MergeSolid(S, ToBuild)`.
    pub fn merge_solid(&mut self, s: &Shape, to_build: State) -> Result<()> {
        self.merge_shapes(s, to_build, &Shape::default(), to_build)
    }
}

/// The children of a shape, without its location and orientation.
fn children(s: &Shape) -> Vec<Shape> {
    let mut l = Vec::new();
    let mut it = Iterator::new(s, false, false);
    while it.more() {
        occt_parallel::tick();
        l.push(it.value().clone());
        it.next();
    }
    l
}

/// `CorrectEdgeOrientation`: puts the edges of a wire in a row from the first one on, forwards and backwards, and
/// reverses those that lie the other way round. Edges that touch nothing come last.
fn correct_edge_orientation(a_wire: &mut Shape) -> Result<()> {
    let mut edge_list = children(a_wire);
    if edge_list.len() <= 1 {
        return Ok(());
    }
    let first = edge_list.remove(0);
    let (mut vf, mut vl) = top_exp::vertices(&topods::edge(&first)?, true);
    let mut true_edge_list = vec![first];
    let mut append = true;
    while !edge_list.is_empty() && append {
        occt_parallel::tick();
        let mut aux_list = Vec::new();
        for cur_edge in edge_list {
            append = true;
            let (v1f, v1l) = top_exp::vertices(&topods::edge(&cur_edge)?, true);
            if v1f.is_same(&vl) {
                true_edge_list.push(cur_edge);
                vl = v1l;
            } else if v1l.is_same(&vf) {
                true_edge_list.push(cur_edge);
                vf = v1f;
            } else if v1l.is_same(&vl) {
                true_edge_list.push(cur_edge.reversed());
                vl = v1f;
            } else if v1f.is_same(&vf) {
                true_edge_list.push(cur_edge.reversed());
                vf = v1l;
            } else {
                // Whether the C++ goes round again depends on the last edge alone.
                append = false;
                aux_list.push(cur_edge);
            }
        }
        edge_list = aux_list;
    }
    true_edge_list.append(&mut edge_list);

    let w = occt_topo::Builder.make_wire();
    for e in &true_edge_list {
        occt_topo::Builder.add(&w, e)?;
    }
    *a_wire = w.into_shape();
    Ok(())
}

/// `CorrectUnclosedWire`: takes the edges with less than two vertices out of a wire, and then those with a vertex that
/// no other edge has.
fn correct_unclosed_wire(a_wire: &Shape) -> Result<()> {
    for e in children(a_wire) {
        if e.nb_children() <= 1 {
            occt_topo::Builder.remove(a_wire, &e)?;
        }
    }
    let mut v_elists = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(a_wire, ShapeEnum::Vertex, ShapeEnum::Edge, &mut v_elists);
    for elist in v_elists.values() {
        if let [e] = elist.as_slice() {
            occt_topo::Builder.remove(a_wire, e)?;
        }
    }
    Ok(())
}

/// The type of the subshapes of `s` that are split: for a compound, the first of solid, shell, face and edge that is
/// there. With the explorer that goes through them.
fn shapes_to_split(s: &Shape) -> (ShapeEnum, ShapeEnum, ShapeExplorer) {
    let t = top_type(s);
    let explore = |tex: ShapeEnum| ShapeExplorer::new(s, tex, ShapeEnum::Shape);
    match t {
        ShapeEnum::Compound => {
            for tex in [ShapeEnum::Solid, ShapeEnum::Shell, ShapeEnum::Face] {
                let ex = explore(tex);
                if ex.more() {
                    return (t, tex, ex);
                }
            }
            (t, ShapeEnum::Edge, explore(ShapeEnum::Edge))
        }
        ShapeEnum::Wire => (t, ShapeEnum::Edge, explore(ShapeEnum::Edge)),
        _ => (t, t, explore(t)),
    }
}

impl Builder {
    /// `MergeShapes(S1, ToBuild1, S2, ToBuild2)`: splits both shapes and puts their parts with the asked states
    /// together. One of them may be null.
    pub fn merge_shapes(&mut self, s1: &Shape, to_build1: State, s2: &Shape, to_build2: State) -> Result<()> {
        if s1.is_equal(s2) {
            return Ok(());
        }
        self.shape1 = s1.clone();
        self.shape2 = s2.clone();
        self.split_section_edges()?;

        let mut sfs = ShellFaceSet::new()?;
        let mut compounds = Vec::new();
        for (s, to_build, other) in [(s1, to_build1, to_build2), (s2, to_build2, to_build1)] {
            if s.is_null() {
                continue;
            }
            let (t, tex, mut ex) = shapes_to_split(s);
            self.split_shapes(&mut ex, to_build, other, &mut sfs, reverse(to_build, other))?;
            if t == ShapeEnum::Compound {
                compounds.push((s, to_build, tex));
            }
        }
        // A compound gets what its first subshape became.
        for (s, to_build, tex) in compounds {
            let ex = ShapeExplorer::new(s, tex, ShapeEnum::Shape);
            let l = if ex.more() { self.change_merged(&ex.current().clone(), to_build).clone() } else { continue };
            *self.change_merged(s, to_build) = l;
        }
        Ok(())
    }

    /// The current shell of the builder.
    fn shell_of(&self, sobu: &mut SolidBuilder) -> Result<Shape> {
        if sobu.is_old_shell()? {
            return sobu.old_shell();
        }
        let mut new_shell = Shape::default();
        self.build_tool.make_shell(&mut new_shell)?;
        sobu.init_face()?;
        while sobu.more_face() {
            occt_parallel::tick();
            self.build_tool.add_shell_face(&mut new_shell, &sobu.face()?)?;
            sobu.next_face();
        }
        Ok(new_shell)
    }

    /// `MakeSolids(SOBU, L)`: appends the solids of the builder.
    pub fn make_solids(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        sobu.init_solid();
        while sobu.more_solid() {
            occt_parallel::tick();
            let mut new_solid = Shape::default();
            self.build_tool.make_solid(&mut new_solid)?;
            sobu.init_shell();
            while sobu.more_shell() {
                occt_parallel::tick();
                let mut new_shell = self.shell_of(sobu)?;
                self.build_tool.closed(&mut new_shell, true)?;
                self.build_tool.add_solid_shell(&mut new_solid, &new_shell)?;
                sobu.next_shell();
            }
            l.push(new_solid);
            sobu.next_solid();
        }
        Ok(())
    }

    /// `MakeShells(SOBU, L)`: appends the shells of the first solid of the builder.
    pub fn make_shells(&mut self, sobu: &mut SolidBuilder, l: &mut Vec<Shape>) -> Result<()> {
        sobu.init_shell();
        while sobu.more_shell() {
            occt_parallel::tick();
            l.push(self.shell_of(sobu)?);
            sobu.next_shell();
        }
        Ok(())
    }

    /// `MakeFaces`: appends the faces of `fabu`, copies of `a_face` with its wires.
    pub fn make_faces(&mut self, a_face: &Shape, fabu: &mut FaceBuilder, l: &mut Vec<Shape>) -> Result<()> {
        let new_surface = self.data_structure.as_ref().and_then(|hds| hds.ds().new_surface(a_face));
        fabu.init_face();
        while fabu.more_face() {
            occt_parallel::tick();
            let mut new_face = Shape::default();
            self.build_tool.copy_face(a_face, &mut new_face)?;
            if let Some(su) = &new_surface {
                self.build_tool.update_surface(&new_face, su)?;
            }
            fabu.init_wire();
            while fabu.more_wire() {
                occt_parallel::tick();
                let mut new_wire = Shape::default();
                if fabu.is_old_wire()? {
                    new_wire = fabu.old_wire()?;
                } else {
                    self.build_tool.make_wire(&mut new_wire)?;
                    fabu.init_edge()?;
                    while fabu.more_edge() {
                        occt_parallel::tick();
                        let e = fabu.edge()?;
                        if new_surface.is_some() {
                            self.build_tool.update_surface_of_edge(&e, a_face, &new_face)?;
                        }
                        self.build_tool.add_wire_edge(&mut new_wire, &e)?;
                        fabu.next_edge();
                    }
                    let bca = Analyzer::new(&new_wire, false)?;
                    if !bca.is_valid_shape()? {
                        new_wire.set_free(true);
                        correct_unclosed_wire(&new_wire)?;
                        // C++ asks the check made before the correction.
                        let bad = Status::BadOrientationOfSubshape;
                        if bca.result(&new_wire).is_some_and(|r| r.status().contains(&bad)) {
                            correct_edge_orientation(&mut new_wire)?;
                        }
                    }
                }
                self.build_tool.closed(&mut new_wire, true)?;
                self.build_tool.add_face_wire(&mut new_face, &new_wire)?;
                fabu.next_wire();
            }
            l.push(new_face);
            fabu.next_face();
        }
        Ok(())
    }

    /// `MakeEdges(anEdge, EDBU, L)`: appends the edges of the builder that got a vertex.
    pub fn make_edges(&mut self, an_edge: &Shape, edbu: &mut EdgeBuilder, l: &mut Vec<Shape>) -> Result<()> {
        edbu.init_edge();
        while edbu.more_edge() {
            occt_parallel::tick();
            if let Some(new) = self.new_edge(an_edge, edbu)? {
                if !new.added.is_empty() {
                    l.push(new.edge);
                }
            }
            edbu.next_edge();
        }
        Ok(())
    }
}
