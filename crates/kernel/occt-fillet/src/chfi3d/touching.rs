// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Where the lines of two fillets on a common face meet although they run in one direction. OCCT has nothing of that kind.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_topo::Face;

use super::builder_0::there;
use crate::error::Result;

/// One line on a face with its range.
struct Trace {
    pc: HCurve2d,
    range: [f64; 2],
}

/// A place of the first line beside the second one.
struct Beside {
    on: [f64; 2],
    /// The distance in the parameters of the face, with a sign for the side.
    off: f64,
    /// The same in space.
    gap: f64,
}

/// Two edges that go on in each other at a vertex have lines that lie on each other, or cross at an angle that the
/// intersection of curves does not see. This looks for a change of the side along the first line, and for places where the
/// lines are not further apart than `tol3d`. Of several the one counts that lies nearest to the `vertex`. `None` when there is
/// no such place.
///
/// `lines` are the lines on the face with their ranges, and `known` is the crossing that the intersection has found. It counts
/// when the lines cross there at an angle that can be seen. Otherwise only the roundings say where it is.
pub(crate) fn lines_touch(
    face: &Face,
    vertex: &Pnt,
    lines: [(Option<&HCurve2d>, [f64; 2]); 2],
    known: Option<[f64; 2]>,
    tol3d: f64,
) -> Result<Option<[f64; 2]>> {
    const PARTS: i32 = 200;
    const SEEN: f64 = 0.01;
    let trace = |(pc, range): (Option<&HCurve2d>, [f64; 2])| -> Result<Trace> {
        Ok(Trace { pc: there(pc, "ChFiDS_FaceInterference::PCurveOnFace")?.clone(), range })
    };
    let [first, second] = lines;
    let (a, b) = (trace(first)?, trace(second)?);
    let surface = BRepAdaptorSurface::new(face, true)?;
    let in_space = |p: Pnt2d| surface.d0(p.x(), p.y());
    if let Some([t, u]) = known {
        let direction = |c: &HCurve2d, w: f64| -> Result<Vec3> {
            let on_face = c.d1(w)?;
            let at = surface.d1(on_face.p.x(), on_face.p.y())?;
            Ok(at.d1u.multiplied(on_face.d1.x()).added(&at.d1v.multiplied(on_face.d1.y())))
        };
        let (d1, d2) = (direction(&a.pc, t)?, direction(&b.pc, u)?);
        if d1.crossed(&d2).magnitude() >= SEEN * d1.magnitude() * d2.magnitude() {
            return Ok(known);
        }
    }

    let beside = |t: f64| -> Result<Option<Beside>> {
        let p = a.pc.value(t)?;
        let foot = ProjectPointOnCurve2d::init(&p, &b.pc, b.range[0], b.range[1])?;
        if foot.nb_points() == 0 {
            return Ok(None);
        }
        let u = foot.lower_distance_parameter()?;
        let q = b.pc.d1(u)?;
        let length = q.d1.magnitude();
        if length < f64::MIN_POSITIVE {
            return Ok(None);
        }
        let off = (q.d1.x() * (p.y() - q.p.y()) - q.d1.y() * (p.x() - q.p.x())) / length;
        Ok(Some(Beside { on: [t, u], off, gap: in_space(p)?.distance(&in_space(q.p)?) }))
    };

    let at = |i: i32| a.range[0] + (a.range[1] - a.range[0]) * f64::from(i) / f64::from(PARTS);
    let mut places = vec![];
    for i in 0..=PARTS {
        places.push(beside(at(i))?);
    }
    let from_vertex = |t: f64| -> Result<f64> { Ok(in_space(a.pc.value(t)?)?.distance(vertex)) };
    let mut best: Option<([f64; 2], f64)> = match known {
        Some(on) => Some((on, from_vertex(on[0])?)),
        None => None,
    };
    let mut offer = |on: [f64; 2]| -> Result<()> {
        let away = from_vertex(on[0])?;
        if best.is_none_or(|b| away < b.1) {
            best = Some((on, away));
        }
        Ok(())
    };
    for p in places.iter().flatten().filter(|p| p.gap <= tol3d) {
        offer(p.on)?;
    }
    for two in places.windows(2) {
        let [Some(x), Some(y)] = two else { continue };
        if (x.off < 0.0) == (y.off < 0.0) {
            continue;
        }
        let (mut lo, mut hi) = (x.on[0], y.on[0]);
        let mut on = if x.gap < y.gap { (x.on, x.gap) } else { (y.on, y.gap) };
        for _ in 0..60 {
            let t = 0.5 * (lo + hi);
            let Some(p) = beside(t)? else { break };
            if p.gap < on.1 {
                on = (p.on, p.gap);
            }
            if (p.off < 0.0) == (x.off < 0.0) {
                lo = t;
            } else {
                hi = t;
            }
        }
        // Where the foot jumps to another part of the second line, the side changes without a crossing.
        if on.1 <= tol3d {
            offer(on.0)?;
        }
    }
    Ok(best.map(|b| b.0))
}
