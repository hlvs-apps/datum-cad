// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whether the wires of a parallel cross themselves or each other: no part of OCCT, a check of its answers.

use occt_gp::{precision, Pnt2d};
use occt_int2d::intres2d::TypeTrans;
use occt_int2d::GInter;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::vertices;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

use crate::spine_distance::SpineDistance;
use crate::trim_edge_tool::pcurve;
use crate::{Error, Result};

/// How the edges of wires meet beside the vertices that they share.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Meeting {
    No,
    /// A wire touches itself: it is the border of nothing until it is cut there.
    Touch,
    Crossing,
}

/// Whether edges cross, or else two of one wire touch.
pub fn edges_meet(shape: &Shape) -> Result<Meeting> {
    const CONF: f64 = precision::confusion();
    let mut curves = Vec::new();
    let mut wire_of = Vec::new();
    for (i, w) in Explorer::find(shape, ShapeEnum::Wire).enumerate() {
        for x in TIterator::of(&w) {
            let (c, f, l) = pcurve(&topods::edge(&x)?)?;
            curves.push((x, c, f, l));
            wire_of.push(i);
        }
    }
    let edges = SpineDistance::from_curves(curves)?;
    // Edges that leave their vertex without an angle are apart when they have gone on by about the root of the tolerance.
    let cusp = 12. * (CONF * edges.size()).sqrt();
    let edges = edges.edges;
    let mut ends = Vec::with_capacity(edges.len());
    for e in &edges {
        let (v1, v2) = vertices(&topods::edge(&e.edge)?, false);
        let place = |u: f64| e.adaptor.value(u);
        ends.push([(v1, place(e.adaptor.first_parameter())?), (v2, place(e.adaptor.last_parameter())?)]);
    }
    let mut r = Meeting::No;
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
                    return Ok(Meeting::Crossing);
                }
            }
            if wire_of[i] == wire_of[j] {
                let mut places: Vec<Pnt2d> = inter.points().iter().map(|p| *p.value()).collect();
                for s in inter.segments() {
                    places.extend([*s.first_point()?.value(), *s.last_point()?.value()]);
                }
                if places.iter().any(|p| !shared.iter().any(|(q, tol)| q.distance(p) <= tol.max(cusp))) {
                    r = Meeting::Touch;
                }
            }
        }
    }
    Ok(r)
}
