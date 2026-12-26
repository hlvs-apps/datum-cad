// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_ShellSplitter.{hxx,cxx}`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::HashSet;

use occt_bopds::boptools::ConnexityBlock;
use occt_inttools::Context;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Builder as BRepBuilder, Edge, Explorer, Face, Orientation, Shape, ShapeEnum};

use crate::error::BopReport;
use crate::shape_ext::{
    map_shapes_and_ancestors, IndexedDataMap, IndexedSet, OrientedShapeKey, ShapeExt, ShapeKey,
};
use crate::tools;

/// Splits a set of faces into closed shells (`BOPAlgo_ShellSplitter`).
pub struct ShellSplitter {
    report: BopReport,
    run_parallel: bool,
    start_shapes: Vec<Shape>,
    shells: Vec<Shape>,
    context: Option<Context>,
}

impl Default for ShellSplitter {
    fn default() -> Self {
        Self::new()
    }
}

impl ShellSplitter {
    pub fn new() -> Self {
        Self {
            report: BopReport::new(),
            run_parallel: false,
            start_shapes: Vec::new(),
            shells: Vec::new(),
            context: None,
        }
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }

    pub fn set_context(&mut self, ctx: Context) {
        self.context = Some(ctx);
    }

    pub fn take_context(&mut self) -> Option<Context> {
        self.context.take()
    }

    pub fn add_start_element(&mut self, s: Shape) {
        self.start_shapes.push(s);
    }

    pub fn start_elements(&self) -> &[Shape] {
        &self.start_shapes
    }

    pub fn shells(&self) -> &[Shape] {
        &self.shells
    }

    pub fn report(&self) -> &BopReport {
        &self.report
    }

    pub fn has_errors(&self) -> bool {
        self.report.has_errors()
    }

    pub fn perform(&mut self) {
        self.report.clear();
        let mut lcb =
            tools::make_connexity_blocks(&self.start_shapes, ShapeEnum::Edge, ShapeEnum::Face);
        self.shells.clear();
        // The shells of the regular blocks come first.
        lcb.retain(|cb| {
            if cb.is_regular() {
                let shell = make_shell(cb.shapes());
                shell.set_closed(true);
                self.shells.push(shell);
            }
            !cb.is_regular()
        });
        // The blocks do not depend on each other. Each has its own context in OCCT too.
        let long = lcb.iter().any(|cb| cb.shapes().len() > 50);
        let own = self.context.get_or_insert_with(Context::new);
        occt_parallel::map_mut(self.run_parallel, long, &mut lcb, own, Context::new, |ctx, _, cb| {
            Self::split_block(cb, ctx);
        });
        for shell in lcb.iter().flat_map(ConnexityBlock::loops) {
            shell.set_closed(true);
            self.shells.push(shell.clone());
        }
    }

    /// `BOPAlgo_ShellSplitter::SplitBlock`.
    pub fn split_block(cb: &mut ConnexityBlock, ctx: &mut Context) {
        let bb = BRepBuilder;
        let my_shapes = cb.shapes().to_vec();
        cb.change_loops().clear();

        // Copy faces into oriented map for recursive free-bound removal.
        let mut mf: HashSet<OrientedShapeKey> =
            my_shapes.iter().map(|f| OrientedShapeKey(f.clone())).collect();
        let mut ef_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
        loop {
            occt_parallel::tick();
            ef_map.clear();
            for f in &my_shapes {
                if mf.contains(&OrientedShapeKey(f.clone())) {
                    map_shapes_and_ancestors(f, ShapeEnum::Edge, ShapeEnum::Face, &mut ef_map);
                }
            }
            let nb_begin = mf.len();
            for i in 0..ef_map.len() {
                let Some((ek, lf)) = ef_map.get_index(i) else { continue };
                let is_bound = lf.len() == 1
                    && ek.0.orientation() != Orientation::Internal
                    && ek.0.as_edge().is_some_and(|e| !brep_tool::degenerated(&e));
                if is_bound {
                    mf.remove(&OrientedShapeKey(lf[0].clone()));
                }
            }
            if mf.len() == nb_begin || mf.is_empty() {
                break;
            }
        }

        if mf.is_empty() {
            return;
        }

        let mut lf_connected: Vec<Shape> = Vec::new();
        let mut boundary_faces: HashSet<ShapeKey> = HashSet::new();
        for f in &my_shapes {
            if mf.contains(&OrientedShapeKey(f.clone())) {
                lf_connected.push(f.clone());
                let fk = ShapeKey(f.clone());
                if !boundary_faces.insert(fk.clone()) {
                    boundary_faces.remove(&fk);
                }
            }
        }

        let nb_shapes = lf_connected.len();
        let mut added: HashSet<OrientedShapeKey> = HashSet::new();
        let mut mefp: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();

        let add_face_edges = |f: &Shape, map: &mut IndexedDataMap<ShapeKey, Vec<Shape>>| {
            map_shapes_and_ancestors(f, ShapeEnum::Edge, ShapeEnum::Face, map);
        };

        for ff in &lf_connected {
            if added.len() == nb_shapes {
                break;
            }
            if !added.insert(OrientedShapeKey(ff.clone())) {
                continue;
            }

            let shell = bb.make_shell().into_shape();
            let _ = bb.add(&shell, ff);
            mefp.clear();
            add_face_edges(ff, &mut mefp);

            // Breadth-first expansion using a queue mirroring TopoDS_Iterator over growing shell.
            let mut queue: Vec<Shape> = vec![ff.clone()];
            let mut qi = 0;
            while qi < queue.len() {
                occt_parallel::tick();
                let f_shape = queue[qi].clone();
                qi += 1;
                let Some(f) = f_shape.as_face() else {
                    continue;
                };
                let is_boundary = boundary_faces.contains(&ShapeKey(f_shape.clone()));

                let mut exp = Explorer::find(&f_shape, ShapeEnum::Edge);
                while exp.more() {
                    occt_parallel::tick();
                    let e_shape = exp.current().clone();
                    exp.next();
                    let Some(e) = e_shape.as_edge() else {
                        continue;
                    };
                    if let Some(lfp) = mefp.get(&ShapeKey(e_shape.clone())) {
                        if lfp.len() > 1 {
                            continue;
                        }
                    }
                    if e_shape.orientation() == Orientation::Internal || brep_tool::degenerated(&e)
                    {
                        continue;
                    }
                    let Some(lf) = ef_map.get(&ShapeKey(e_shape.clone())) else {
                        continue;
                    };
                    if lf.is_empty() {
                        continue;
                    }

                    let mut lcs_off: Vec<(Edge, Face)> = Vec::new();
                    let mut nb_ways_inside = 0;
                    let mut sel_f: Option<Face> = None;

                    for fl_s in lf {
                        if f_shape.is_same(fl_s) || added.contains(&OrientedShapeKey(fl_s.clone()))
                        {
                            continue;
                        }
                        let Some(fl) = fl_s.as_face() else {
                            continue;
                        };
                        let Some(el) = tools::get_edge_off(&e, &fl) else {
                            continue;
                        };
                        if is_boundary && !boundary_faces.contains(&ShapeKey(fl_s.clone())) {
                            nb_ways_inside += 1;
                            sel_f = Some(fl.clone());
                        }
                        lcs_off.push((el, fl));
                    }

                    let nb_off = lcs_off.len();
                    if nb_off == 0 {
                        continue;
                    }

                    if !is_boundary || nb_ways_inside != 1 {
                        if nb_off == 1 {
                            sel_f = Some(lcs_off[0].1.clone());
                        } else {
                            if let Ok((_, Some(picked))) = tools::get_face_off(&e, &f, &lcs_off, ctx) {
                                sel_f = Some(picked);
                            }
                        }
                    }

                    if let Some(sf) = sel_f {
                        let sf_shape = sf.into_shape();
                        if added.insert(OrientedShapeKey(sf_shape.clone())) {
                            let _ = bb.add(&shell, &sf_shape);
                            add_face_edges(&sf_shape, &mut mefp);
                            queue.push(sf_shape);
                        }
                    }
                }
            }

            let mut lsh_sp: Vec<Shape> = Vec::new();
            refine_shell(&shell, &mefp, &mut lsh_sp);
            let nb_lsh_sp = lsh_sp.len();

            let mut lsh_nc: Vec<Shape> = Vec::new();
            for sh_sp in lsh_sp {
                if brep_tool::is_closed(&sh_sp) {
                    sh_sp.set_closed(true);
                    cb.change_loops().push(sh_sp);
                } else {
                    lsh_nc.push(sh_sp);
                }
            }

            if added.len() == nb_shapes {
                break;
            }
            if nb_lsh_sp == 1 {
                continue;
            }
            for sh_nc in &lsh_nc {
                for f_nc in sh_nc.children(true, true) {
                    added.remove(&OrientedShapeKey(f_nc));
                }
            }
        }
    }
}

fn make_shell(faces: &[Shape]) -> Shape {
    let bb = BRepBuilder;
    let mut shell = bb.make_shell().into_shape();
    for f in faces {
        let _ = bb.add(&shell, f);
    }
    tools::orient_faces_on_shell(&mut shell);
    shell
}

/// The orientation of the edge where it comes first in the face.
fn orientation_in(e: &Shape, f: &Shape) -> Option<Orientation> {
    let mut exp = Explorer::find(f, ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        if exp.current().is_same(e) {
            return Some(exp.current().orientation());
        }
        exp.next();
    }
    None
}

fn refine_shell(
    shell: &Shape,
    mef: &IndexedDataMap<ShapeKey, Vec<Shape>>,
    out: &mut Vec<Shape>,
) {
    let faces = shell.children(true, true);
    if faces.is_empty() {
        return;
    }

    // The edges at which the shell is cut into pieces.
    let mut me_stop: HashSet<ShapeKey> = HashSet::new();
    for i in 0..mef.len() {
        let Some((ek, lf)) = mef.get_index(i) else { continue };
        let stops = match &lf[..] {
            [f1, f2] if orientation_in(&ek.0, f1) == orientation_in(&ek.0, f2) => true,
            [_] | [_, _] => {
                let internal = lf.iter().filter(|f| orientation_in(&ek.0, f) == Some(Orientation::Internal)).count();
                lf.len() + internal > 2
            }
            _ => lf.len() > 2,
        };
        if stops {
            me_stop.insert(ek.clone());
        }
    }

    if me_stop.is_empty() {
        out.push(shell.clone());
        return;
    }

    let bb = BRepBuilder;
    let mut processed: HashSet<OrientedShapeKey> = HashSet::new();
    for f1 in &faces {
        if !processed.insert(OrientedShapeKey(f1.clone())) {
            continue;
        }
        let mut mfb: IndexedSet<ShapeKey> = IndexedSet::new();
        let mut lfp: Vec<Shape> = vec![f1.clone()];
        mfb.add(ShapeKey(f1.clone()));

        loop {
            occt_parallel::tick();
            let mut lfp1: Vec<Shape> = Vec::new();
            for fp in &lfp {
                let mut exp = Explorer::find(fp, ShapeEnum::Edge);
                while exp.more() {
                    occt_parallel::tick();
                    let es = exp.current().clone();
                    exp.next();
                    if me_stop.contains(&ShapeKey(es.clone()))
                        || es.orientation() == Orientation::Internal
                    {
                        continue;
                    }
                    if es.as_edge().is_some_and(|e| brep_tool::degenerated(&e)) {
                        continue;
                    }
                    if let Some(lf) = mef.get(&ShapeKey(es)) {
                        for fp1 in lf {
                            if fp1.is_same(fp) || mfb.contains(&ShapeKey(fp1.clone())) {
                                continue;
                            }
                            if processed.insert(OrientedShapeKey(fp1.clone())) {
                                mfb.add(ShapeKey(fp1.clone()));
                                lfp1.push(fp1.clone());
                            }
                        }
                    }
                }
            }
            if lfp1.is_empty() {
                break;
            }
            lfp = lfp1;
        }

        if !mfb.is_empty() {
            let sh_sp = bb.make_shell().into_shape();
            for fb in mfb.iter() {
                let _ = bb.add(&sh_sp, &fb.0);
            }
            out.push(sh_sp);
        }
    }
}
