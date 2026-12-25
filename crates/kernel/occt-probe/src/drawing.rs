// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings with hidden lines.

use crate::shapes::origin;
use crate::Outcome;
use occt_gp::{Ax2, Dir};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{HlrAlgo, HlrEdge2d, HlrEdge2dKind, HlrToShape};
use occt_topo::Shape;

/// How long the lines of a drawing are that one sees and that are hidden, looked at from `towards`.
pub fn lengths(s: Shape, towards: Dir) -> Outcome<(f64, f64)> {
    let mut algorithm = HlrAlgo::new();
    algorithm.add(s, 0);
    algorithm.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(origin(), towards)));
    algorithm.update()?;
    algorithm.hide();
    let lines = HlrToShape::new(&algorithm);
    let sum = |e: &[HlrEdge2d]| e.iter().map(length).sum::<f64>();
    Ok((
        sum(&lines.v_compound()) + sum(&lines.out_line_v_compound()),
        sum(&lines.h_compound()) + sum(&lines.out_line_h_compound()),
    ))
}

fn length(e: &HlrEdge2d) -> f64 {
    let turn = (e.u2 - e.u1).abs();
    match &e.kind {
        HlrEdge2dKind::Line(_) => e.p_start.distance(&e.p_end),
        HlrEdge2dKind::Circle(c) => c.radius() * turn,
        HlrEdge2dKind::Ellipse(c) => {
            const PARTS: usize = 2000;
            let speed = |i: usize| {
                let u = e.u1 + (e.u2 - e.u1) * (i as f64 + 0.5) / PARTS as f64;
                (c.major_radius() * u.sin()).hypot(c.minor_radius() * u.cos())
            };
            (0..PARTS).map(speed).sum::<f64>() * turn / PARTS as f64
        }
        HlrEdge2dKind::Polyline(p) => p.windows(2).map(|w| w[0].distance(&w[1])).sum(),
    }
}
