// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_WireVertex: gives the edges of a wire common vertices where ShapeAnalysis_WireVertex found them to meet.

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, WireVertex};

use crate::Result;

#[derive(Clone, Default)]
pub struct ShapeFixWireVertex {
    analyzer: WireVertex,
}

impl ShapeFixWireVertex {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn init_wire(&mut self, wire: &Wire, preci: f64) -> Result<()> {
        self.init_wire_data(WireData::from_wire(wire, true, true).0, preci)
    }
    pub fn init_wire_data(&mut self, sbwd: WireData, preci: f64) -> Result<()> {
        self.analyzer.load(sbwd);
        self.analyzer.set_precision(preci);
        self.analyzer.analyze()?;
        Ok(())
    }
    pub fn init_analyzer(&mut self, sawv: WireVertex) {
        self.analyzer = sawv;
    }
    pub fn analyzer(&self) -> &WireVertex {
        &self.analyzer
    }
    pub fn wire_data(&self) -> &WireData {
        self.analyzer.wire_data()
    }
    pub fn wire(&self) -> Wire {
        self.analyzer.wire_data().wire()
    }

    /// FixSame: only where the ends already lie in one place. The number of vertices that were joined.
    pub fn fix_same(&mut self) -> Result<i32> {
        if !self.analyzer.is_done() {
            return Ok(0);
        }
        let mut nbfix = 0;
        let b = Builder;
        let sae = ShapeAnalysisEdge::new();
        let preci = self.analyzer.precision();
        let nb = self.wire_data().nb_edges();
        for i in 1..=nb {
            let stat = self.analyzer.status(i);
            if stat != 1 && stat != 2 {
                continue;
            }
            let (e1, e2) = (self.wire_data().edge(i), self.wire_data().edge(if i == nb { 1 } else { i + 1 }));
            let v1 = sae.last_vertex(&e1);
            if v1.is_equal(&sae.first_vertex(&e2)) {
                self.analyzer.set_same_vertex(i);
                continue;
            }
            if stat == 2 {
                b.update_vertex_on_edge(&v1, sae.curve3d(&e1, true).2, &e1, preci)?;
                b.update_vertex_on_edge(&v1, sae.curve3d(&e2, true).1, &e2, preci)?;
            }
            b.add(&e2, &v1.oriented(e2.orientation()))?;
            b.add(&e1, &v1.oriented(e1.orientation()).reversed())?;
            self.analyzer.set_same_vertex(i);
            nbfix += 1;
        }
        Ok(nbfix)
    }

    /// Fix: also where an end lies on the way of the other edge.
    pub fn fix(&mut self) -> Result<i32> {
        if !self.analyzer.is_done() {
            return Ok(0);
        }
        let b = Builder;
        let sae = ShapeAnalysisEdge::new();
        let nb = self.wire_data().nb_edges();
        let nbfix = (1..=nb).filter(|&i| self.analyzer.status(i) > 0).count() as i32;
        if nbfix == 0 {
            return Ok(0);
        }
        // For the end of each edge: the vertex and the parameters on the edge and on the next.
        let edges: Vec<Edge> = (1..=nb).map(|i| self.wire_data().edge(i)).collect();
        let mut ends = Vec::new();
        for i in 1..=nb {
            let j = if i == nb { 1 } else { i + 1 };
            let stat = self.analyzer.status(i);
            let (ei, ej) = (&edges[i as usize - 1], &edges[j as usize - 1]);
            let upre = if stat < 4 { sae.curve3d(ei, true).2 } else { self.analyzer.u_previous(i) };
            let ufol = if stat < 3 || stat == 4 { sae.curve3d(ej, true).1 } else { self.analyzer.u_following(j) };
            ends.push((sae.last_vertex(ei), upre, ufol));
        }
        for e in &edges {
            let e1 = e.oriented(Orientation::Forward);
            let (va, vb) = top_exp::vertices(&e1, false);
            e1.set_free(true);
            b.remove(&e1, &va)?;
            b.remove(&e1, &vb)?;
        }
        let preci = self.analyzer.precision();
        for i in 1..=nb {
            let j = if i == nb { 1 } else { i + 1 };
            let stat = self.analyzer.status(i);
            let (v, upre, ufol) = ends[i as usize - 1].clone();
            let (e1, e2) = (&edges[i as usize - 1], &edges[j as usize - 1]);
            let mut v1 = v;
            if stat > 2 {
                b.update_vertex(&v1, &Pnt::from_xyz(self.analyzer.position(i)), preci)?;
            }
            if stat > 0 {
                b.update_vertex_on_edge(&v1, upre, e1, preci)?;
                b.update_vertex_on_edge(&v1, ufol, e2, preci)?;
                v1 = v1.oriented(Orientation::Forward);
            }
            e2.set_free(true);
            b.add(e2, &v1)?;
            e1.set_free(true);
            b.add(e1, &v1.oriented(Orientation::Reversed))?;
            self.analyzer.set_same_vertex(i);
        }
        for (i, e) in edges.iter().enumerate() {
            self.analyzer.wire_data_mut().set(e, i as i32 + 1);
        }
        Ok(nbfix)
    }
}
