// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_BuilderFace.{hxx,cxx}`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::collections::HashSet;

use occt_bnd::{brep_bnd_lib, BndBox, BndBox2d};
use occt_bopds::boptools::box_tree::BoxTree;
use occt_geom::geom2d::GeomCurve2d;
use occt_inttools::Context;
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Builder as BRepBuilder, Explorer, Face, Orientation, Shape, ShapeEnum, State};

use crate::bopalgo::builder_area::BuilderAreaState;
use crate::bopalgo::wire_edge_set::WireEdgeSet;
use crate::bopalgo::wire_splitter::WireSplitter;
use crate::error::{BopAlertKind, BopReport, Result};
use crate::shape_ext::{
    edge_vertices, map_shapes_and_ancestors, map_shapes_type, IndexedDataMap, IndexedSet,
    OrientedShapeKey, ShapeExt, ShapeKey,
};

/// Reconstructs planar/curved faces from a set of split edges (`BOPAlgo_BuilderFace`).
pub struct BuilderFace {
    base: BuilderAreaState,
    face: Face,
    orientation: Orientation,
}

impl Default for BuilderFace {
    fn default() -> Self {
        Self::new()
    }
}

impl BuilderFace {
    pub fn new() -> Self {
        Self {
            base: BuilderAreaState::new(),
            face: Face::default(),
            orientation: Orientation::External,
        }
    }

    pub fn set_face(&mut self, face: &Face) {
        self.orientation = face.as_shape().orientation();
        self.face = face
            .as_shape()
            .oriented_shape(Orientation::Forward)
            .as_face()
            .unwrap();
    }

    pub fn orientation(&self) -> Orientation {
        self.orientation
    }

    pub fn face(&self) -> &Face {
        &self.face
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

    fn check_data(&mut self) {
        if self.face.as_shape().is_null() {
            self.base.report.add_error(BopAlertKind::NullInputShapes);
            return;
        }
        if self.base.context.is_none() {
            self.base.context = Some(Context::new());
        }
    }

    /// `Perform`. An error is an exception in OCCT, which ends the algorithm that asked for the faces too.
    pub fn perform(&mut self) -> Result<()> {
        self.base.report.clear();
        self.check_data();
        if self.has_errors() {
            return Ok(());
        }
        self.perform_shapes_to_avoid();
        if self.has_errors() {
            return Ok(());
        }
        self.perform_loops()?;
        if self.has_errors() {
            return Ok(());
        }
        self.perform_areas()?;
        if self.has_errors() {
            return Ok(());
        }
        self.perform_internal_shapes()
    }

    fn perform_shapes_to_avoid(&mut self) {
        self.base.shapes_to_avoid.clear();
        let mut mve: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();

        loop {
            occt_parallel::tick();
            let mut found = false;
            mve.clear();
            for e in &self.base.shapes {
                if !self.base.shapes_to_avoid.contains(&ShapeKey(e.clone())) {
                    map_shapes_and_ancestors(e, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve);
                }
            }
            for i in 0..mve.len() {
                let (vk, le) = mve.get_index(i).unwrap();
                if le.is_empty() {
                    continue;
                }
                let Some(e1) = le[0].as_edge() else {
                    continue;
                };
                if le.len() == 1 {
                    if brep_tool::degenerated(&e1) || vk.0.orientation() == Orientation::Internal {
                        continue;
                    }
                    found = true;
                    self.base.shapes_to_avoid.add(ShapeKey(le[0].clone()));
                } else if le.len() == 2 && le[1].is_same(&le[0]) {
                    let (v1, v2) = edge_vertices(&e1, false);
                    let same = match (v1, v2) {
                        (Some(a), Some(b)) => a.as_shape().is_same(b.as_shape()),
                        (None, None) => true,
                        _ => false,
                    };
                    if same {
                        continue;
                    }
                    found = true;
                    self.base.shapes_to_avoid.add(ShapeKey(le[0].clone()));
                    self.base.shapes_to_avoid.add(ShapeKey(le[1].clone()));
                }
            }
            if !found {
                break;
            }
        }
    }

    fn perform_loops(&mut self) -> Result<()> {
        self.base.loops.clear();
        let mut wes = WireEdgeSet::new();
        wes.set_face(self.face.clone());
        for e in &self.base.shapes {
            if !self.base.shapes_to_avoid.contains(&ShapeKey(e.clone())) {
                wes.add_start_element(e.clone());
            }
        }

        let mut wsp = WireSplitter::new();
        wsp.set_run_parallel(self.base.run_parallel);
        if let Some(ctx) = self.base.context.take() {
            wsp.set_context(ctx);
        }
        let done = wsp.perform(&mut wes);
        self.base.context = wsp.take_context();
        done?;
        if wsp.has_errors() {
            return Ok(());
        }

        for w in wes.shapes() {
            self.base.loops.push(w.clone());
        }

        // Post treatment: collect unprocessed edges into shapes_to_avoid.
        let mut mep: HashSet<OrientedShapeKey> = HashSet::new();
        for w in &self.base.loops {
            for e in w.children(true, true) {
                mep.insert(OrientedShapeKey(e));
            }
        }
        for k in self.base.shapes_to_avoid.iter() {
            mep.insert(OrientedShapeKey(k.0.clone()));
        }
        for e in &self.base.shapes {
            if !mep.contains(&OrientedShapeKey(e.clone())) {
                self.base.shapes_to_avoid.add(ShapeKey(e.clone()));
            }
        }

        // 2. Internal wires
        self.base.loops_internal.clear();
        let bb = BRepBuilder;
        let mut ve_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
        let nb_ea = self.base.shapes_to_avoid.len();
        for i in 0..nb_ea {
            let ee = &self.base.shapes_to_avoid.get(i).0;
            map_shapes_and_ancestors(ee, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
        }

        let mut added: HashSet<OrientedShapeKey> = HashSet::new();
        let mut flag = true;
        for i in 0..nb_ea {
            if !flag {
                break;
            }
            let ee = self.base.shapes_to_avoid.get(i).0.clone();
            if !added.insert(OrientedShapeKey(ee.clone())) {
                continue;
            }
            let w = bb.make_wire().into_shape();
            bb.add(&w, &ee)?;
            let mut queue = vec![ee];
            let mut qi = 0;
            while qi < queue.len() && flag {
                occt_parallel::tick();
                let e = queue[qi].clone();
                qi += 1;
                for v in e.children(true, true) {
                    if !flag {
                        break;
                    }
                    if let Some(le) = ve_map.get(&ShapeKey(v)) {
                        for ex in le {
                            if added.insert(OrientedShapeKey(ex.clone())) {
                                bb.add(&w, ex)?;
                                queue.push(ex.clone());
                                if added.len() == nb_ea {
                                    flag = false;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            let w_mut = w;
            w_mut.set_closed(brep_tool::is_closed(&w_mut));
            self.base.loops_internal.push(w_mut);
        }
        Ok(())
    }

    fn perform_areas(&mut self) -> Result<()> {
        self.base.areas.clear();
        let bb = BRepBuilder;
        let (surf_opt, loc) = brep_tool::surface(&self.face);
        let tol = brep_tool::tolerance_face(&self.face);
        let ctx = self.base.context.as_mut().unwrap();

        if self.base.loops.is_empty() {
            if ctx.is_infinite_face(&self.face)? {
                let f = bb.make_face_empty();
                if let Some(s) = surf_opt {
                    bb.update_face(&f, Some(s), &loc, tol)?;
                }
                if brep_tool::natural_restriction(&self.face) {
                    bb.natural_restriction(&f, true)?;
                }
                self.base.areas.push(f.into_shape());
            }
            return Ok(());
        }

        let mut new_faces: Vec<Face> = Vec::new();
        let mut hole_faces: IndexedSet<ShapeKey> = IndexedSet::new();
        let mut mhe: IndexedSet<ShapeKey> = IndexedSet::new();

        for wire in &self.base.loops {
            let f = bb.make_face_empty();
            if let Some(ref s) = surf_opt {
                bb.update_face(&f, Some(s.clone()), &loc, tol)?;
            }
            bb.add(f.as_shape(), wire)?;

            let is_growth = is_growth_wire(wire, &mhe) || !ctx.fclass2d(&f)?.is_hole();
            if is_growth {
                new_faces.push(f);
            } else {
                hole_faces.add(ShapeKey(f.into_shape()));
                map_shapes_type(wire, ShapeEnum::Edge, &mut mhe);
            }
        }

        if hole_faces.is_empty() {
            for f in new_faces {
                self.base.areas.push(f.into_shape());
            }
            return Ok(());
        }

        let mut tree = BoxTree::with_capacity(hole_faces.len());
        for i in 0..hole_faces.len() {
            if let Some(hf) = hole_faces.get(i).0.as_face() {
                let mut b2 = BndBox2d::new();
                brep_bnd_lib::add_uv_bounds(&hf, &mut b2)?;
                tree.add_bnd_2d(i as i32, &b2)?;
            }
        }
        tree.build();

        // Map each hole to its innermost enclosing growth face.
        let mut hole_face_map: IndexedDataMap<ShapeKey, Face> = IndexedDataMap::new();
        let mut face_edges_cache: HashSet<ShapeKey> = HashSet::new();
        for face in &new_faces {
            let mut b2 = BndBox2d::new();
            brep_bnd_lib::add_uv_bounds(face, &mut b2)?;
            let indices = tree.select_2d(&b2)?;
            if indices.is_empty() {
                continue;
            }
            face_edges_cache.clear();
            let mut exp_fe = Explorer::find(face.as_shape(), ShapeEnum::Edge);
            while exp_fe.more() {
                occt_parallel::tick();
                face_edges_cache.insert(ShapeKey(exp_fe.current().clone()));
                exp_fe.next();
            }
            for &k in &indices {
                let hole_s = &hole_faces.get(k as usize).0;
                if !is_inside_face_with_edges(hole_s, face, &face_edges_cache, ctx)? {
                    continue;
                }
                let hk = ShapeKey(hole_s.clone());
                if let Some(prev) = hole_face_map.get(&hk).cloned() {
                    if is_inside_face(face.as_shape(), &prev, ctx)? {
                        *hole_face_map.get_mut(&hk).unwrap() = face.clone();
                    }
                } else {
                    hole_face_map.add(hk, face.clone());
                }
            }
        }

        let mut face_holes_map: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
        for i in 0..hole_face_map.len() {
            let (hk, face) = hole_face_map.get_index(i).unwrap();
            face_holes_map
                .entry_or_default(ShapeKey(face.as_shape().clone()))
                .push(hk.0.clone());
        }

        // Unused holes on open faces.
        if hole_faces.len() != hole_face_map.len() {
            let mut bf = BndBox::new();
            brep_bnd_lib::add(self.face.as_shape(), &mut bf, false)?;
            if bf.is_open()
            {
                let f = bb.make_face_empty();
                if let Some(ref s) = surf_opt {
                    bb.update_face(&f, Some(s.clone()), &loc, tol)?;
                }
                let mut unused = Vec::new();
                for i in 0..hole_faces.len() {
                    let hs = &hole_faces.get(i).0;
                    if !hole_face_map.contains_key(&ShapeKey(hs.clone())) {
                        unused.push(hs.clone());
                    }
                }
                face_holes_map.add(ShapeKey(f.as_shape().clone()), unused);
                new_faces.push(f);
            }
        }

        for f in new_faces {
            if let Some(holes) = face_holes_map.get(&ShapeKey(f.as_shape().clone())) {
                for fh in holes {
                    if let Some(w) = fh.children(true, true).into_iter().next() {
                        bb.add(f.as_shape(), &w)?;
                    }
                }
                ctx.renew_fclass2d(&f, tol)?;
            }
            self.base.areas.push(f.into_shape());
        }
        Ok(())
    }

    fn perform_internal_shapes(&mut self) -> Result<()> {
        if self.base.avoid_internal_shapes || self.base.loops_internal.is_empty() {
            return Ok(());
        }
        let bb = BRepBuilder;
        let mut edges_map: IndexedSet<ShapeKey> = IndexedSet::new();
        let mut tree = BoxTree::new();

        for w in &self.base.loops_internal {
            for es in w.children(true, true) {
                let ek = ShapeKey(es.clone());
                if !edges_map.contains(&ek) {
                    let idx = edges_map.add(ek);
                    if let Some(e) = es.as_edge() {
                        let mut b2 = BndBox2d::new();
                        brep_bnd_lib::add_uv_bounds_edge(&self.face, &e, &mut b2)?;
                        tree.add_bnd_2d(idx as i32, &b2)?;
                    }
                }
            }
        }
        tree.build();

        let ctx = self.base.context.as_mut().unwrap();
        let mut me_done: HashSet<usize> = HashSet::new();

        for fs in &self.base.areas {
            let Some(f) = fs.as_face() else {
                continue;
            };
            let mut b2 = BndBox2d::new();
            brep_bnd_lib::add_uv_bounds(&f, &mut b2)?;
            let indices = tree.select_2d(&b2)?;
            if indices.is_empty() {
                continue;
            }
            let mut face_edges_cache: HashSet<ShapeKey> = HashSet::new();
            let mut exp_fe = Explorer::find(f.as_shape(), ShapeEnum::Edge);
            while exp_fe.more() {
                occt_parallel::tick();
                face_edges_cache.insert(ShapeKey(exp_fe.current().clone()));
                exp_fe.next();
            }
            let mut edges_inside: IndexedSet<ShapeKey> = IndexedSet::new();
            for &ne in &indices {
                let idx = ne as usize;
                if me_done.contains(&idx) {
                    continue;
                }
                let es = &edges_map.get(idx).0;
                if is_inside_face_with_edges(es, &f, &face_edges_cache, ctx)? {
                    edges_inside.add(ShapeKey(es.clone()));
                    me_done.insert(idx);
                }
            }
            if edges_inside.is_empty() {
                continue;
            }
            let lsi = make_internal_wires(&edges_inside)?;
            for wi in &lsi {
                bb.add(fs, wi)?;
            }
            if me_done.len() == edges_map.len() {
                return Ok(());
            }
        }

        let mut unused: IndexedSet<ShapeKey> = IndexedSet::new();
        for i in 0..edges_map.len() {
            if !me_done.contains(&i) {
                unused.add(edges_map.get(i).clone());
            }
        }
        if !unused.is_empty() {
            let lsi = make_internal_wires(&unused)?;
            let w_shape = bb.make_compound().into_shape();
            bb.add(&w_shape, self.face.as_shape())?;
            if lsi.len() == 1 {
                bb.add(&w_shape, &lsi[0])?;
            } else {
                let ce = bb.make_compound().into_shape();
                for wi in &lsi {
                    bb.add(&ce, wi)?;
                }
                bb.add(&w_shape, &ce)?;
            }
            self.base
                .report
                .add_warning_with_shape(BopAlertKind::FaceBuilderUnusedEdges, w_shape);
        }
        Ok(())
    }
}

fn make_internal_wires(me: &IndexedSet<ShapeKey>) -> Result<Vec<Shape>> {
    let bb = BRepBuilder;
    let mut mve: IndexedDataMap<ShapeKey, Vec<Shape>> = IndexedDataMap::new();
    for ek in me.iter() {
        map_shapes_and_ancestors(&ek.0, ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve);
    }
    let mut added: HashSet<ShapeKey> = HashSet::new();
    let mut wires: Vec<Shape> = Vec::new();
    for ek in me.iter() {
        if !added.insert(ek.clone()) {
            continue;
        }
        let w = bb.make_wire().into_shape();
        let ee = ek.0.oriented_shape(Orientation::Internal);
        bb.add(&w, &ee)?;
        let mut queue = vec![ee];
        let mut qi = 0;
        while qi < queue.len() {
            occt_parallel::tick();
            let e = queue[qi].clone();
            qi += 1;
            let mut exp = Explorer::find(&e, ShapeEnum::Vertex);
            while exp.more() {
                occt_parallel::tick();
                let v = exp.current();
                if let Some(le) = mve.get(&ShapeKey(v.clone())) {
                    for el in le {
                        if added.insert(ShapeKey(el.clone())) {
                            let el_i = el.oriented_shape(Orientation::Internal);
                            bb.add(&w, &el_i)?;
                            queue.push(el_i);
                        }
                    }
                }
                exp.next();
            }
        }
        let w_mut = w;
        w_mut.set_closed(brep_tool::is_closed(&w_mut));
        wires.push(w_mut);
    }
    Ok(wires)
}

fn is_inside_face(wire_or_edge: &Shape, f: &Face, ctx: &mut Context) -> Result<bool> {
    let mut face_edges: HashSet<ShapeKey> = HashSet::new();
    let mut exp = Explorer::find(f.as_shape(), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        face_edges.insert(ShapeKey(exp.current().clone()));
        exp.next();
    }
    is_inside_face_with_edges(wire_or_edge, f, &face_edges, ctx)
}

fn is_inside_face_with_edges(
    wire_or_edge: &Shape,
    f: &Face,
    face_edges: &HashSet<ShapeKey>,
    ctx: &mut Context,
) -> Result<bool> {
    let fclass = ctx.fclass2d(f)?;
    let mut exp = Explorer::find(wire_or_edge, ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        let es = exp.current().clone();
        exp.next();
        let Some(e) = es.as_edge().filter(|e| !brep_tool::degenerated(e)) else {
            continue;
        };
        if face_edges.contains(&ShapeKey(es)) {
            return Ok(false);
        }
        if let (Some(c2d), t1, t2, _) = brep_tool::curve_on_surface(&e, f) {
            return Ok(fclass.perform(&c2d.value((t1 + t2) / 2.0)?)? == State::In);
        }
    }
    Ok(false)
}

fn is_growth_wire(wire: &Shape, mhe: &IndexedSet<ShapeKey>) -> bool {
    if mhe.is_empty() {
        return false;
    }
    for e in wire.children(true, true) {
        if mhe.contains(&ShapeKey(e)) {
            return true;
        }
    }
    false
}
