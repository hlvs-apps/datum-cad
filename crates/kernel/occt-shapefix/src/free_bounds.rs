// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_FreeBounds: the free bounds of a shape as wires, with ends that lie near each other closed.

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::FreeBounds;
use occt_shapeanalysis::shape_extend::explorer::seq_from_compound;
use occt_topo::Compound;

use crate::Result;

#[derive(Clone, Default)]
pub struct ShapeFixFreeBounds {
    wires: Compound,
    edges: Compound,
    shape: Shape,
}

impl ShapeFixFreeBounds {
    /// With a tolerance for sewing: faces that only lie near each other count as neighbours.
    pub fn sewn(shape: &Shape, sew_toler: f64, close_toler: f64, split_closed: bool, split_open: bool) -> Result<Self> {
        let safb = FreeBounds::from_shape_toler(shape, sew_toler, split_closed, split_open)?;
        Self::perform(shape, safb, sew_toler, close_toler, false)
    }

    /// Without: only faces that share an edge are neighbours.
    pub fn shared(shape: &Shape, close_toler: f64, split_closed: bool, split_open: bool) -> Result<Self> {
        let safb = FreeBounds::from_shape_shared(shape, split_closed, split_open, false)?;
        Self::perform(shape, safb, 0., close_toler, true)
    }

    fn perform(shape: &Shape, safb: FreeBounds, sew_toler: f64, close_toler: f64, shared: bool) -> Result<Self> {
        let mut wires = safb.get_closed_wires().clone();
        let mut edges = safb.get_open_wires().clone();
        if close_toler > sew_toler {
            let mut open = seq_from_compound(&edges, false);
            let mut vertices: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
            let new_wires = FreeBounds::connect_wires_to_wires_map(&mut open, close_toler, shared, &mut vertices)?;
            edges = Compound::default();
            FreeBounds::dispatch_wires(&new_wires, &mut wires, &mut edges);
            // The vertices that were joined are joined in the shape too.
            let b = Builder;
            for e in Explorer::find(shape, ShapeEnum::Edge) {
                let old: Vec<Shape> = TIter::new(&e, true, true).collect();
                for v in old {
                    if let Some(n) = vertices.seek(&v) {
                        b.remove(&e, &v)?;
                        b.add(&e, &n.oriented(v.orientation()))?;
                    }
                }
            }
        }
        Ok(ShapeFixFreeBounds { wires, edges, shape: shape.clone() })
    }

    pub fn closed_wires(&self) -> &Compound {
        &self.wires
    }
    pub fn open_wires(&self) -> &Compound {
        &self.edges
    }
    pub fn shape(&self) -> &Shape {
        &self.shape
    }
}
