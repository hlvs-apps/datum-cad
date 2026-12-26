// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_BuilderSolid.{hxx,cxx}`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::{HashMap, HashSet};

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_bopds::boptools::box_tree::BoxTree;
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::precision;
use occt_inttools::Context;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Builder as BRepBuilder, Explorer, Orientation, Shape, ShapeEnum, State};

use crate::bopalgo::builder_area::BuilderAreaState;
use crate::bopalgo::shell_splitter::ShellSplitter;
use crate::error::{BopAlertKind, BopReport, Result};
use crate::shape_ext::{
    map_shapes_and_ancestors, map_shapes_type, IndexedDataMap, IndexedSet, OrientedShapeKey, ShapeExt, ShapeKey,
};
use crate::tools;

/// Reconstructs closed solids from a set of faces (`BOPAlgo_BuilderSolid`).
pub struct BuilderSolid {
    base: BuilderAreaState,
    boxes: HashMap<ShapeKey, BndBox>,
}

impl Default for BuilderSolid {
    fn default() -> Self {
        Self::new()
    }
}

impl BuilderSolid {
    pub fn new() -> Self {
        Self {
            base: BuilderAreaState::new(),
            boxes: HashMap::new(),
        }
    }

    pub fn set_shapes(&mut self, shapes: Vec<Shape>) {
        self.base.shapes = shapes;
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.base.run_parallel = flag;
    }

    pub fn set_avoid_internal_shapes(&mut self, avoid: bool) {
        self.base.avoid_internal_shapes = avoid;
    }

    pub fn set_context(&mut self, ctx: Context) {
        self.base.context = Some(ctx);
    }

    pub fn take_context(&mut self) -> Option<Context> {
        self.base.context.take()
    }

    pub fn loops(&self) -> &[Shape] {
        &self.base.loops
    }

    pub fn areas(&self) -> &[Shape] {
        &self.base.areas
    }

    pub fn report(&self) -> &BopReport {
        &self.base.report
    }

    pub fn has_errors(&self) -> bool {
        self.base.report.has_errors()
    }

    pub fn get_boxes_map(&self) -> &HashMap<ShapeKey, BndBox> {
        &self.boxes
    }

    pub fn perform(&mut self) {
        self.base.report.clear();
        if self.base.shapes.is_empty() {
            return;
        }
        if self.base.context.is_none() {
            self.base.context = Some(Context::new());
        }
        self.boxes.clear();

        self.perform_shapes_to_avoid();
        if self.has_errors() {
            return;
        }
        self.perform_loops();
        if self.has_errors() {
            return;
        }
        if self.perform_areas().is_err() {
            self.base.report.add_error(BopAlertKind::BuilderFailed);
        }
        if self.has_errors() {
            return;
        }
        self.perform_internal_shapes();
    }

    fn perform_shapes_to_avoid(&mut self) {
        self.base.shapes_to_avoid.clear();
        let mut mef: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();

        loop {
            occt_parallel::tick();
            let mut found = false;
            mef.clear();
            for f in &self.base.shapes {
                if !self.base.shapes_to_avoid.contains(&ShapeKey(f.clone())) {
                    let mut exp = Explorer::find(f, ShapeEnum::Edge);
                    while exp.more() {
                        occt_parallel::tick();
                        mef.entry_or_default(ShapeKey(exp.current().clone()))
                            .push(f.clone());
                        exp.next();
                    }
                }
            }
            for i in 0..mef.len() {
                let (ek, lf) = mef.get_index(i).unwrap();
                let Some(e) = ek.0.as_edge() else {
                    continue;
                };
                if brep_tool::degenerated(&e) || lf.is_empty() {
                    continue;
                }
                let or_e = ek.0.orientation();
                if lf.len() == 1 {
                    if or_e == Orientation::Internal {
                        continue;
                    }
                    found = true;
                    self.base.shapes_to_avoid.add(ShapeKey(lf[0].clone()));
                } else if lf.len() == 2 && lf[1].is_same(&lf[0]) {
                    if let Some(f1) = lf[0].as_face() {
                        if brep_tool::is_closed_on_face(&e, &f1) {
                            continue;
                        }
                    }
                    if or_e == Orientation::Internal {
                        continue;
                    }
                    found = true;
                    self.base.shapes_to_avoid.add(ShapeKey(lf[0].clone()));
                    self.base.shapes_to_avoid.add(ShapeKey(lf[1].clone()));
                }
            }
            if !found {
                break;
            }
        }
    }

    fn perform_loops(&mut self) {
        self.base.loops.clear();
        let bb = BRepBuilder;
        let mut ssp = ShellSplitter::new();
        ssp.set_run_parallel(self.base.run_parallel);

        let mut ctx = self.base.context.take().unwrap();
        for f_s in &self.base.shapes {
            if let Some(f) = f_s.as_face() {
                if ctx.is_infinite_face(&f).unwrap_or(false) {
                    let sh = bb.make_shell().into_shape();
                    let _ = bb.add(&sh, f_s);
                    self.base.loops.push(sh);
                    continue;
                }
            }
            if !self.base.shapes_to_avoid.contains(&ShapeKey(f_s.clone())) {
                ssp.add_start_element(f_s.clone());
            }
        }

        ssp.set_context(ctx);
        ssp.perform();
        self.base.context = ssp.take_context();
        let ctx = self.base.context.as_mut().unwrap();
        if ssp.has_errors() {
            let faces_sp = bb.make_compound().into_shape();
            for f in ssp.start_elements() {
                let _ = bb.add(&faces_sp, f);
            }
            self.base
                .report
                .add_warning_with_shape(BopAlertKind::ShellSplitterFailed, faces_sp);
            return;
        }

        for sh in ssp.shells() {
            self.base.loops.push(sh.clone());
        }

        // Post-treatment: collect unprocessed faces into shapes_to_avoid.
        let mut mp: HashSet<OrientedShapeKey> = HashSet::new();
        for sh in &self.base.loops {
            for f in sh.children(true, true) {
                mp.insert(OrientedShapeKey(f));
            }
        }
        for fk in self.base.shapes_to_avoid.iter() {
            mp.insert(OrientedShapeKey(fk.0.clone()));
        }
        for f_s in &self.base.shapes {
            let is_inf = f_s
                .as_face()
                .is_some_and(|f| ctx.is_infinite_face(&f).unwrap_or(false));
            if !is_inf && !mp.contains(&OrientedShapeKey(f_s.clone())) {
                self.base.shapes_to_avoid.add(ShapeKey(f_s.clone()));
            }
        }

        // 3. Internal shells
        self.base.loops_internal.clear();
        let mut ef_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
        let nb_sh = self.base.shapes_to_avoid.len();
        for i in 0..nb_sh {
            map_shapes_and_ancestors(
                &self.base.shapes_to_avoid.get(i).0,
                ShapeEnum::Edge,
                ShapeEnum::Face,
                &mut ef_map,
            );
        }

        let mut added: HashSet<ShapeKey> = HashSet::new();
        for i in 0..nb_sh {
            let ff = self.base.shapes_to_avoid.get(i).0.clone();
            if !added.insert(ShapeKey(ff.clone())) {
                continue;
            }
            let shell = bb.make_shell().into_shape();
            let _ = bb.add(&shell, &ff);
            let mut queue = vec![ff];
            let mut qi = 0;
            while qi < queue.len() {
                occt_parallel::tick();
                let f = queue[qi].clone();
                qi += 1;
                let mut exp = Explorer::find(&f, ShapeEnum::Edge);
                while exp.more() {
                    occt_parallel::tick();
                    if let Some(lf) = ef_map.get(&ShapeKey(exp.current().clone())) {
                        for fl in lf {
                            if added.insert(ShapeKey(fl.clone())) {
                                let _ = bb.add(&shell, fl);
                                queue.push(fl.clone());
                            }
                        }
                    }
                    exp.next();
                }
            }
            let sh_mut = shell;
            sh_mut.set_closed(brep_tool::is_closed(&sh_mut));
            self.base.loops_internal.push(sh_mut);
        }
    }

    fn perform_areas(&mut self) -> Result<()> {
        self.base.areas.clear();
        let bb = BRepBuilder;
        let mut new_solids: Vec<Shape> = Vec::new();
        let mut hole_shells: IndexedSet<ShapeKey> = IndexedSet::new();
        let mut mhf: IndexedSet<ShapeKey> = IndexedSet::new();

        for shell in &self.base.loops {
            let mut is_growth = is_growth_shell(shell, &mhf);
            if !is_growth {
                is_growth = !is_hole_shell(shell)?;
            }
            if is_growth {
                let sol = bb.make_solid().into_shape();
                let _ = bb.add(&sol, shell);
                new_solids.push(sol);
            } else {
                hole_shells.add(ShapeKey(shell.clone()));
                map_shapes_type(shell, ShapeEnum::Face, &mut mhf);
            }
        }

        if hole_shells.is_empty() {
            for sol in new_solids {
                let mut bx = BndBox::new();
                let _ = brep_bnd_lib::add(&sol, &mut bx, false);
                self.boxes.insert(ShapeKey(sol.clone()), bx);
                self.base.areas.push(sol);
            }
            return Ok(());
        }

        let mut tree = BoxTree::with_capacity(hole_shells.len());
        for i in 0..hole_shells.len() {
            let hs = &hole_shells.get(i).0;
            let mut bx = BndBox::new();
            if brep_bnd_lib::add(hs, &mut bx, false).is_err() || tree.add_bnd(i as i32, &bx).is_err() {
                self.base.report.add_error(BopAlertKind::BuilderFailed);
                return Ok(());
            }
            self.boxes.insert(ShapeKey(hs.clone()), bx);
        }
        tree.build();

        let ctx = self.base.context.as_mut().unwrap();
        let mut hole_solid_map: IndexedDataMap<ShapeKey, Shape> = IndexedDataMap::new();
        let mut solid_bounds: IndexedSet<ShapeKey> = IndexedSet::new();

        for sol_s in &new_solids {
            let mut bx = BndBox::new();
            let Some(indices) = brep_bnd_lib::add(sol_s, &mut bx, false).ok().and_then(|()| tree.select(&bx).ok()) else {
                self.base.report.add_error(BopAlertKind::BuilderFailed);
                return Ok(());
            };
            self.boxes.insert(ShapeKey(sol_s.clone()), bx);
            if indices.is_empty() {
                continue;
            }
            solid_bounds.clear();
            map_shapes_type(sol_s, ShapeEnum::Edge, &mut solid_bounds);
            for &k in &indices {
                let hole = &hole_shells.get(k as usize).0;
                if !is_inside_solid_with_bounds(hole, sol_s, &solid_bounds, ctx)? {
                    continue;
                }
                let hk = ShapeKey(hole.clone());
                if let Some(prev) = hole_solid_map.get(&hk).cloned() {
                    if is_inside_solid(sol_s, &prev, ctx)? {
                        *hole_solid_map.get_mut(&hk).unwrap() = sol_s.clone();
                    }
                } else {
                    hole_solid_map.add(hk, sol_s.clone());
                }
            }
        }

        let mut solid_holes_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
        for i in 0..hole_solid_map.len() {
            let (hk, sol) = hole_solid_map.get_index(i).unwrap();
            solid_holes_map
                .entry_or_default(ShapeKey(sol.clone()))
                .push(hk.0.clone());
        }

        for sol_s in new_solids {
            if let Some(holes) = solid_holes_map.get(&ShapeKey(sol_s.clone())) {
                for h in holes {
                    let _ = bb.add(&sol_s, h);
                }
                if let Some(sd) = sol_s.as_solid() {
                    if let Ok(sc) = ctx.solid_classifier(&sd) {
                        let _ = sc.load(&sol_s);
                    }
                }
            }
            self.base.areas.push(sol_s);
        }

        for i in 0..hole_shells.len() {
            let hole = &hole_shells.get(i).0;
            let hk = ShapeKey(hole.clone());
            if !hole_solid_map.contains_key(&hk) {
                let sol = bb.make_solid().into_shape();
                let _ = bb.add(&sol, hole);
                let mut bx = BndBox::new();
                bx.set_whole();
                self.boxes.insert(ShapeKey(sol.clone()), bx);
                self.base.areas.push(sol);
            }
            self.boxes.remove(&hk);
        }
        Ok(())
    }

    fn perform_internal_shapes(&mut self) {
        if self.base.avoid_internal_shapes || self.base.loops_internal.is_empty() {
            return;
        }
        let bb = BRepBuilder;
        let mut mfs: IndexedSet<ShapeKey> = IndexedSet::new();
        for sh in &self.base.loops_internal {
            for f in sh.children(true, true) {
                mfs.add(ShapeKey(f));
            }
        }

        if self.base.areas.is_empty() {
            let sol = bb.make_solid().into_shape();
            for si in make_internal_shells(&mfs) {
                let _ = bb.add(&sol, &si);
            }
            self.base.areas.push(sol);
            return;
        }

        let faces: Vec<Shape> = mfs.iter().map(|k| k.0.clone()).collect();
        let ctx = self.base.context.as_mut().unwrap();
        let sorted = tools::classify_faces(&faces, &self.base.areas, self.base.run_parallel, ctx, &self.boxes, &HashMap::new());
        let Ok(mslf) = sorted else {
            self.base.report.add_error(BopAlertKind::BuilderFailed);
            return;
        };

        let mut mf_done: HashSet<ShapeKey> = HashSet::new();
        for i in 0..mslf.len() {
            let (sk, lf) = mslf.get_index(i).unwrap();
            if lf.is_empty() {
                continue;
            }
            let mut mf: IndexedSet<ShapeKey> = IndexedSet::new();
            for f in lf {
                let fk = ShapeKey(f.clone());
                mf.add(fk.clone());
                mf_done.insert(fk);
            }
            for si in make_internal_shells(&mf) {
                let _ = bb.add(&sk.0, &si);
            }
        }

        let mut unused: IndexedSet<ShapeKey> = IndexedSet::new();
        for fk in mfs.iter() {
            if !mf_done.contains(fk) {
                unused.add(fk.clone());
            }
        }
        if !unused.is_empty() {
            let lsi = make_internal_shells(&unused);
            let w_shape = if lsi.len() == 1 {
                lsi[0].clone()
            } else {
                let c = bb.make_compound().into_shape();
                for si in &lsi {
                    let _ = bb.add(&c, si);
                }
                c
            };
            self.base
                .report
                .add_warning_with_shape(BopAlertKind::SolidBuilderUnusedFaces, w_shape);
        }
    }
}

fn make_internal_shells(mf: &IndexedSet<ShapeKey>) -> Vec<Shape> {
    let bb = BRepBuilder;
    let mut mef: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    for fk in mf.iter() {
        map_shapes_and_ancestors(&fk.0, ShapeEnum::Edge, ShapeEnum::Face, &mut mef);
    }
    let mut added: HashSet<ShapeKey> = HashSet::new();
    let mut shells: Vec<Shape> = Vec::new();
    for fk in mf.iter() {
        if !added.insert(fk.clone()) {
            continue;
        }
        let sh = bb.make_shell().into_shape();
        let ff = fk.0.oriented_shape(Orientation::Internal);
        let _ = bb.add(&sh, &ff);
        let mut queue = vec![ff];
        let mut qi = 0;
        while qi < queue.len() {
            occt_parallel::tick();
            let f = queue[qi].clone();
            qi += 1;
            let mut exp = Explorer::find(&f, ShapeEnum::Edge);
            while exp.more() {
                occt_parallel::tick();
                if let Some(lf) = mef.get(&ShapeKey(exp.current().clone())) {
                    for fl in lf {
                        if added.insert(ShapeKey(fl.clone())) {
                            let fl_i = fl.oriented_shape(Orientation::Internal);
                            let _ = bb.add(&sh, &fl_i);
                            queue.push(fl_i);
                        }
                    }
                }
                exp.next();
            }
        }
        let sh_mut = sh;
        sh_mut.set_closed(brep_tool::is_closed(&sh_mut));
        shells.push(sh_mut);
    }
    shells
}

fn is_hole_shell(shell: &Shape) -> Result<bool> {
    let mut clsf = SolidClassifier::new(shell)?;
    clsf.perform_infinite_point()?;
    Ok(clsf.state() == State::In)
}

fn is_inside_solid(s1: &Shape, s2: &Shape, ctx: &mut Context) -> Result<bool> {
    let mut bounds = IndexedSet::new();
    map_shapes_type(s2, ShapeEnum::Edge, &mut bounds);
    is_inside_solid_with_bounds(s1, s2, &bounds, ctx)
}

fn is_inside_solid_with_bounds(
    s1: &Shape,
    s2: &Shape,
    bounds: &IndexedSet<ShapeKey>,
    ctx: &mut Context,
) -> Result<bool> {
    let Some(sd2) = s2.as_solid() else {
        return Ok(false);
    };
    let exp = Explorer::find(s1, ShapeEnum::Face);
    let state = if !exp.more() {
        let clsf = ctx.solid_classifier(&sd2)?;
        clsf.perform_infinite_point()?;
        clsf.state()
    } else if let Some(f) = exp.current().as_face() {
        tools::compute_state_face(&f, &sd2, precision::confusion(), bounds, ctx)?
    } else {
        State::Unknown
    };
    Ok(state == State::In)
}

fn is_growth_shell(shell: &Shape, mhf: &IndexedSet<ShapeKey>) -> bool {
    if mhf.is_empty() {
        return false;
    }
    for f in shell.children(true, true) {
        if mhf.contains(&ShapeKey(f)) {
            return true;
        }
    }
    false
}
