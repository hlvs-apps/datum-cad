// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_EdgeConnect: gives edges that follow each other one common vertex, in the middle of the ends of their curves.

use occt_shapeanalysis::prelude::*;
use occt_topo::brep::CurveRepresentation as Cr;

use crate::{Error, Result};

/// A vertex, and the edge that it ends.
type End = (Vertex, Edge);

#[derive(Clone, Default)]
pub struct ShapeFixEdgeConnect {
    /// For each vertex the one it shares its place with.
    vertices: IndexedDataMapOfShape<Vertex>,
    /// For each shared vertex the ends that meet there.
    lists: IndexedDataMapOfShape<Vec<End>>,
}

/// BRep_GCurve::D0 of all curves of an edge, at the ends that `at` picks out of the range.
fn ends_of_curves(e: &Edge, at: [bool; 2], out: &mut Vec<XYZ>) -> Result<()> {
    let Some(te) = e.tshape().and_then(|t| t.edge_data()) else { return Ok(()) };
    for cr in &te.curves {
        let Some(g) = cr.gcurve() else { continue };
        for par in [g.first, g.last].into_iter().zip(at).filter(|x| x.1).map(|x| x.0) {
            let mut p = match cr {
                Cr::Curve3D { curve: Some(c), .. } => c.value(par)?,
                Cr::CurveOnSurface { pcurve, surface: Some(s), .. } | Cr::CurveOnClosedSurface { pcurve, surface: Some(s), .. } => {
                    let uv = pcurve.value(par)?;
                    s.value(uv.x(), uv.y())?
                }
                _ => continue,
            };
            if !g.location.is_identity() {
                p.transform(g.location.transformation());
            }
            out.push(p.xyz());
        }
    }
    Ok(())
}

impl ShapeFixEdgeConnect {
    pub fn new() -> Self {
        Self::default()
    }

    /// Add: the end of the first edge and the begin of the second are one vertex.
    pub fn add_edges(&mut self, first: &Edge, second: &Edge) {
        let v1 = top_exp::last_vertex(first, true);
        let v2 = top_exp::first_vertex(second, true);
        let (shared1, shared2) = (self.vertices.seek(&v1).cloned(), self.vertices.seek(&v2).cloned());
        match (shared1, shared2) {
            (Some(s1), Some(s2)) => {
                if s1.is_same(&s2) {
                    return;
                }
                let i = self.lists.find_index(&s2);
                if i == 0 {
                    return;
                }
                let second_list = std::mem::take(self.lists.change_from_index(i));
                self.lists.remove_from_index(i);
                for (v, _) in &second_list {
                    bind(&mut self.vertices, v, s1.clone());
                }
                if let Some(l) = self.lists.change_seek(&s1) {
                    l.extend(second_list);
                }
            }
            (Some(s1), None) => {
                self.vertices.add(&v2, s1.clone());
                if let Some(l) = self.lists.change_seek(&s1) {
                    l.push((v2, second.clone()));
                }
            }
            (None, Some(s2)) => {
                self.vertices.add(&v1, s2.clone());
                if let Some(l) = self.lists.change_seek(&s2) {
                    l.push((v1, first.clone()));
                }
            }
            (None, None) => {
                bind(&mut self.vertices, &v1, v1.clone());
                bind(&mut self.vertices, &v2, v1.clone());
                bind(&mut self.lists, &v1, vec![(v1.clone(), first.clone()), (v2, second.clone())]);
            }
        }
    }

    /// Add: all neighbouring edges of the wires of a shape.
    pub fn add_shape(&mut self, shape: &Shape) {
        for w in Explorer::find(shape, ShapeEnum::Wire) {
            let edges: Vec<Edge> = Explorer::find(&w, ShapeEnum::Edge).map(|e| as_e(&e)).collect();
            for pair in edges.windows(2) {
                self.add_edges(&pair[0], &pair[1]);
            }
            if let (true, Some(first), Some(last)) = (w.closed(), edges.first(), edges.last()) {
                self.add_edges(last, first);
            }
        }
    }

    /// Build: moves the shared vertices and puts them into the edges.
    pub fn build(&mut self) -> Result<()> {
        let b = Builder;
        for (shared, list) in self.lists.iter() {
            let ends = |(v, e): &End| {
                let e = as_e(&e.oriented(Orientation::Forward));
                let (start, end) = top_exp::vertices(&e, false);
                (e, v.is_same(&start), v.is_same(&end), start, end)
            };
            let mut positions: Vec<XYZ> = Vec::new();
            for x in list {
                let (e, use_start, use_end, _, _) = ends(x);
                ends_of_curves(&e, [use_start, use_end], &mut positions)?;
            }
            // The middle of the box round the points.
            let mut position = positions.last().copied().unwrap_or(XYZ::new(0., 0., 0.));
            if positions.len() > 1 {
                let (mut lo, mut hi) = (positions[0], positions[0]);
                for p in &positions {
                    lo = XYZ::new(p.x().min(lo.x()), p.y().min(lo.y()), p.z().min(lo.z()));
                    hi = XYZ::new(p.x().max(hi.x()), p.y().max(hi.y()), p.z().max(hi.z()));
                }
                position = lo.added(hi).divided(2.);
            }
            let mut max_dev = 0.;
            for p in &positions {
                let d = position.subtracted(*p).modulus();
                if d > max_dev {
                    max_dev = d;
                }
            }
            max_dev *= 1.0001;
            if max_dev < CONFUSION {
                max_dev = CONFUSION;
            }
            if shared.is_null() {
                return Err(Error::NullObject("ShapeFix_EdgeConnect::Build: an edge without vertices"));
            }
            b.update_vertex(&as_v(shared), &Pnt::from_xyz(position), max_dev)?;

            for x in list {
                let (e, use_start, use_end, start, end) = ends(x);
                let (old, o) = if use_start { (start, Orientation::Forward) } else { (end, Orientation::Reversed) };
                if old.is_same(shared) {
                    continue;
                }
                let free = e.free();
                e.set_free(true);
                if !old.is_null() {
                    b.remove(&e, &old)?;
                }
                b.add(&e, &shared.oriented(o))?;
                if use_start && use_end {
                    if !old.is_null() {
                        b.remove(&e, &old.oriented(Orientation::Reversed))?;
                    }
                    b.add(&e, &shared.oriented(Orientation::Reversed))?;
                }
                e.set_free(free);
            }
        }
        self.clear();
        Ok(())
    }

    pub fn clear(&mut self) {
        self.vertices.clear();
        self.lists.clear();
    }
}
