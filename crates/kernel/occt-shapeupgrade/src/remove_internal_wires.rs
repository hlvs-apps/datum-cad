// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_RemoveInternalWires: takes small holes out of faces, and the small faces that closed them.

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{contour_area, outer_wire};

use crate::tool::ShapeUpgradeTool;
use crate::Result;

type Lists = IndexedDataMapOfShape<Vec<Shape>>;

pub struct RemoveInternalWires {
    pub tool: ShapeUpgradeTool,
    /// Wires with a smaller area go out.
    pub min_area: f64,
    pub remove_face_mode: bool,
    shape: Shape,
    result: Shape,
    status: i32,
    edge_faces: Lists,
    removed_edges: Lists,
    removed_wires: Vec<Shape>,
    removed_faces: Vec<Shape>,
}

impl RemoveInternalWires {
    pub fn new(s: &Shape) -> Self {
        let mut tool = ShapeUpgradeTool::default();
        tool.context().apply(s);
        let mut edge_faces = Lists::new();
        top_exp::map_shapes_and_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_faces);
        RemoveInternalWires {
            tool,
            min_area: 0.,
            remove_face_mode: true,
            shape: s.clone(),
            result: Shape::default(),
            status: encode_status(Status::Ok),
            edge_faces,
            removed_edges: Lists::new(),
            removed_wires: vec![],
            removed_faces: vec![],
        }
    }

    pub fn result(&self) -> &Shape {
        &self.result
    }

    pub fn removed_faces(&self) -> &[Shape] {
        &self.removed_faces
    }

    pub fn removed_wires(&self) -> &[Shape] {
        &self.removed_wires
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    fn clear(&mut self) {
        self.removed_edges = Lists::new();
        self.removed_wires.clear();
        self.removed_faces.clear();
        self.status = encode_status(Status::Ok);
    }

    /// Perform for all faces of the shape.
    pub fn perform(&mut self) -> Result<bool> {
        self.clear();
        if self.shape.is_null() {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        }
        for f in Explorer::find(&self.shape.clone(), ShapeEnum::Face) {
            self.remove_small_wires(&as_f(&f), None)?;
        }
        self.finish()
    }

    /// Perform for the faces and the wires that are given.
    pub fn perform_for(&mut self, shapes: &[Shape]) -> Result<bool> {
        if self.shape.is_null() {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        }
        self.clear();
        let mut wire_faces = Lists::new();
        for s in shapes {
            match s.shape_type() {
                ShapeEnum::Face => self.remove_small_wires(&as_f(s), None)?,
                ShapeEnum::Wire => {
                    if wire_faces.extent() == 0 {
                        top_exp::map_shapes_and_ancestors(&self.shape, ShapeEnum::Wire, ShapeEnum::Face, &mut wire_faces);
                    }
                    for f in wire_faces.seek(s).cloned().unwrap_or_default() {
                        self.remove_small_wires(&as_f(&f), Some(s))?;
                    }
                }
                _ => {}
            }
        }
        self.finish()
    }

    fn finish(&mut self) -> Result<bool> {
        if self.remove_face_mode {
            self.remove_small_faces()?;
        }
        self.result = self.tool.context().apply(&self.shape);
        Ok(self.status(Status::Done))
    }

    fn remove_small_wires(&mut self, f: &Face, only: Option<&Shape>) -> Result<()> {
        let outer = outer_wire(f)?;
        for w in TIter::of(f) {
            if w.shape_type() != ShapeEnum::Wire || w.is_same(&outer) || only.is_some_and(|o| !o.is_same(&w)) {
                continue;
            }
            if contour_area(&as_w(&w))? >= self.min_area - CONFUSION {
                continue;
            }
            self.tool.context().remove(&w);
            self.removed_wires.push(w.clone());
            self.status |= encode_status(Status::Done1);
            if self.remove_face_mode {
                for e in TIter::new(&w, false, true) {
                    bound_list(&mut self.removed_edges, &e).push(f.as_shape().clone());
                }
            }
        }
        Ok(())
    }

    fn remove_small_faces(&mut self) -> Result<()> {
        let ctx = self.tool.context();
        for w in self.removed_wires.clone() {
            let mut candidates = IndexedMapOfShape::new();
            for e in TIter::new(&w, false, true) {
                let Some(around) = self.edge_faces.seek(&e) else {
                    self.status |= encode_status(Status::Fail2);
                    continue;
                };
                // The faces the wire was taken out of are walked through only once for all faces round the edge.
                let mut cut = self.removed_edges.seek(&e).into_iter().flatten();
                for f in around {
                    let f = ctx.apply(f);
                    if f.is_null() || cut.by_ref().any(|c| f.is_same(&ctx.apply(c))) {
                        continue;
                    }
                    let outer = outer_wire(&as_f(&f))?;
                    if TIter::new(&outer, false, true).any(|x| e.is_same(&x)) {
                        candidates.add(&f);
                    }
                }
            }
            for f in candidates.iter() {
                let mut wd = WireData::from_wire(&outer_wire(&as_f(f))?, true, true).0;
                let mut has_other = false;
                for n in 1..=wd.nb_edges() {
                    if wd.is_seam(n) {
                        continue;
                    }
                    let e = wd.edge(n);
                    if self.removed_edges.seek(&e).is_some() {
                        continue;
                    }
                    for g in self.edge_faces.seek(&e).into_iter().flatten() {
                        let g = ctx.apply(g);
                        has_other |= !g.is_null() && !f.is_same(&g) && !candidates.contains(&g);
                    }
                }
                if !has_other {
                    ctx.remove(f);
                    self.removed_faces.push(f.clone());
                }
            }
        }
        if !self.removed_faces.is_empty() {
            self.status |= encode_status(Status::Done2);
        }
        Ok(())
    }
}
