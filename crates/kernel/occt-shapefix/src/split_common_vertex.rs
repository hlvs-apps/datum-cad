// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_SplitCommonVertex: two wires of a face that share a vertex get one each.

use crate::Result;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;

use crate::root::ShapeFixRoot;

#[derive(Clone)]
pub struct ShapeFixSplitCommonVertex {
    pub root: ShapeFixRoot,
    shape: Shape,
}

impl Default for ShapeFixSplitCommonVertex {
    fn default() -> Self {
        let mut root = ShapeFixRoot::new();
        root.set_precision(CONFUSION);
        ShapeFixSplitCommonVertex { root, shape: Shape::default() }
    }
}

impl ShapeFixSplitCommonVertex {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
        self.context().apply(s);
    }

    fn context(&mut self) -> HReShape {
        match self.root.context() {
            Some(c) => c.clone(),
            None => {
                let c = HReShape::new();
                self.root.set_context(Some(c.clone()));
                c
            }
        }
    }

    pub fn perform(&mut self) -> Result<()> {
        if self.shape.is_null() || self.shape.shape_type() > ShapeEnum::Face {
            return Ok(());
        }
        let ctx = self.context();
        let sae = ShapeAnalysisEdge::new();
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let f = ctx.apply(&x);
            if f.is_null() {
                continue;
            }
            let wires: Vec<Wire> = TIter::new(&f, false, true).filter(|w| w.shape_type() == ShapeEnum::Wire).map(|w| as_w(&w)).collect();
            let mut new_vertices: IndexedDataMapOfShape<Vertex> = IndexedDataMapOfShape::new();
            for (n, w1) in wires.iter().enumerate() {
                for w2 in &wires[n + 1..] {
                    let (wd2, _) = WireData::from_wire(w2, true, true);
                    for v1 in Explorer::find(w1, ShapeEnum::Vertex) {
                        for v2 in Explorer::find(w2, ShapeEnum::Vertex) {
                            if !v1.is_equal(&v2) {
                                continue;
                            }
                            let v = as_v(&v2);
                            let i = match new_vertices.find_index(&v2) {
                                0 => new_vertices.add(&v2, Builder.make_vertex(&point_of(&v)?, tol_of(&v)?)),
                                i => i,
                            };
                            let new_v = new_vertices.find_from_index(i);
                            for k in 1..=wd2.nb_edges() {
                                let e = wd2.edge(k);
                                let (mut first, mut last) = (sae.first_vertex(&e), sae.last_vertex(&e));
                                let mut coinc = false;
                                for end in [&mut first, &mut last] {
                                    if end.is_equal(&v2) {
                                        *end = new_v.clone();
                                        coinc = true;
                                    }
                                }
                                if coinc {
                                    ctx.replace(&e, &ShapeBuildEdge.copy_replace_vertices(&e, &first, &last));
                                }
                            }
                        }
                    }
                }
            }
            if !new_vertices.is_empty() {
                self.root.warn(&self.shape, "Fix.SplitCommonVertex.MSG0");
            }
        }
        self.shape = ctx.apply(&self.shape);
        Ok(())
    }

    pub fn shape(&self) -> Shape {
        self.shape.clone()
    }
}
