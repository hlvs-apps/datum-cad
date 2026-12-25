// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whether the wires of a parallel cross themselves or each other: no part of OCCT, a check of its answers.

use occt_gp::{precision, Pnt2d};
use occt_int2d::intres2d::TypeTrans;
use occt_int2d::GInter;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::vertices;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

use crate::spine_distance::SpineDistance;
use crate::trim_edge_tool::pcurve;
use crate::{Error, Result};

/// Whether two edges cross beside the vertices that they share. Edges that only touch do not cross.
pub fn edges_cross(wires: &Shape) -> Result<bool> {
    let mut curves = Vec::new();
    for x in Explorer::find(wires, ShapeEnum::Edge) {
        let (c, f, l) = pcurve(&topods::edge(&x)?)?;
        curves.push((x, c, f, l));
    }
    let edges = SpineDistance::from_curves(curves)?.edges;
    let mut ends = Vec::with_capacity(edges.len());
    for e in &edges {
        let (v1, v2) = vertices(&topods::edge(&e.edge)?, false);
        let place = |u: f64| e.adaptor.value(u);
        ends.push([(v1, place(e.adaptor.first_parameter())?), (v2, place(e.adaptor.last_parameter())?)]);
    }
    const CONF: f64 = precision::confusion();
    for i in 0..edges.len() {
        for j in 0..i {
            if !edges[i].may_meet(&edges[j]) {
                continue;
            }
            let shared: Vec<(Pnt2d, f64)> = ends[i]
                .iter()
                .filter(|(v, _)| ends[j].iter().any(|(w, _)| w.is_same(v)))
                .map(|(v, p)| (*p, 10. * CONF + 1.5 * bt::tolerance_vertex(v)))
                .collect();
            let mut inter = GInter::new();
            inter.perform(&edges[i].adaptor, &edges[j].adaptor, CONF, CONF)?;
            if !inter.is_done() {
                return Err(Error::NotDone("Geom2dInt_GInter"));
            }
            for p in inter.points() {
                let crosses = |t: TypeTrans| matches!(t, TypeTrans::In | TypeTrans::Out);
                if crosses(p.transition_of_first().transition_type())
                    && crosses(p.transition_of_second().transition_type())
                    && !shared.iter().any(|(q, tol)| q.distance(p.value()) <= *tol)
                {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}
