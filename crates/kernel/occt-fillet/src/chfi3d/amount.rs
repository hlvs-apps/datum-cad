// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! How much a fillet or chamfer can change the volume of a body. OCCT has nothing of that kind.

use occt_blend::chfids::AnySpine;
use occt_geom::GeomCurve;
use occt_gp::{Pnt, Vec3};

use super::builder::spine_of;
use super::Builder;
use crate::error::Result;

/// The distance from a point to a contour, of which some points with their parameters are known. It is never too small.
fn distance_to(spine: &AnySpine, known: &[(f64, Pnt)], p: &Pnt) -> Result<f64> {
    let mut best = (f64::INFINITY, 0.0);
    for two in known.windows(2) {
        let along = Vec3::from_points(&two[0].1, &two[1].1);
        let l2 = along.square_magnitude();
        let t = if l2 > 0.0 { (Vec3::from_points(&two[0].1, p).dot(&along) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let off = p.distance(&two[0].1.translated(&along.multiplied(t)));
        if off < best.0 {
            best = (off, two[0].0 + t * (two[1].0 - two[0].0));
        }
    }
    // From the chord to the contour itself.
    let mut w = best.1;
    let mut distance = f64::INFINITY;
    for _ in 0..5 {
        let (q, d) = spine.d1(w)?;
        distance = distance.min(p.distance(&q));
        let l2 = d.square_magnitude();
        if l2 <= f64::MIN_POSITIVE {
            break;
        }
        w += Vec3::from_points(&q, p).dot(&d) / l2;
    }
    Ok(distance)
}

impl Builder {
    /// A bound for the volume that the surfaces along the contours can take away or add. A section of that lies between the
    /// edge and the two lines on the faces: it is at most half as large as the product of the distances between them. The
    /// corners reach no further from the vertices than these lines.
    pub fn largest_change(&self) -> Result<f64> {
        const PER_EDGE: i32 = 24;
        const PER_LINE: i32 = 24;
        let hds = self.hds();
        let dstr = hds.ds();
        let mut most = 0.0;
        for stripe in &self.my_list_stripe {
            let spine = spine_of(stripe)?.get();
            // The surfaces go on beyond the ends of the contour, as far as its tangents do.
            let at = |w: f64| -> Result<(f64, Pnt)> { Ok((w, spine.d1(w)?.0)) };
            let mut edge = vec![at(spine.first_parameter())?];
            for i in 1..=spine.nb_edges() {
                let (a, b) = (spine.first_parameter_of(i)?, spine.last_parameter_of(i)?);
                for k in 0..=PER_EDGE {
                    edge.push(at(a + (b - a) * f64::from(k) / f64::from(PER_EDGE))?);
                }
            }
            edge.push(at(spine.last_parameter()?)?);
            let (mut widest, mut largest): (f64, f64) = (0.0, 0.0);
            for sd in stripe.get().set_of_surf_data() {
                let sd = sd.get();
                // The points of each line, with their distances from the edge.
                let line = |on_s: i32| -> Result<Vec<(Pnt, f64)>> {
                    let side = sd.interference(on_s);
                    let Some(c) = dstr.curve(side.line_index()).curve().cloned() else { return Ok(vec![]) };
                    let (a, b) = (side.first_parameter(), side.last_parameter());
                    let point = |k: i32| -> Result<(Pnt, f64)> {
                        let p = c.value(a + (b - a) * f64::from(k) / f64::from(PER_LINE))?;
                        Ok((p, distance_to(&spine, &edge, &p)?))
                    };
                    (0..=PER_LINE).map(point).collect()
                };
                let (one, other) = (line(1)?, line(2)?);
                let wide = one.iter().chain(&other).map(|p| p.1).fold(0.0, f64::max);
                widest = widest.max(wide);
                if one.is_empty() || other.is_empty() {
                    // One side is a point.
                    let long: f64 = [one, other].iter().flat_map(|l| l.windows(2)).map(|two| two[0].0.distance(&two[1].0)).sum();
                    largest = largest.max(0.5 * wide * wide);
                    most += 0.5 * wide * wide * long;
                    continue;
                }
                for (a, b) in one.windows(2).zip(other.windows(2)) {
                    let area = (0.5 * a[0].1 * b[0].1).max(0.5 * a[1].1 * b[1].1);
                    largest = largest.max(area);
                    most += area * a[0].0.distance(&a[1].0).max(b[0].0.distance(&b[1].0));
                }
            }
            most += 6.0 * widest * largest;
        }
        Ok(most)
    }
}
