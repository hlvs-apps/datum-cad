// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The places where an edge crosses a face that OCCT did not find: it looks from a few points of the edge, and one that
//! dips into the face between two of them is lost. Not in OCCT.

use std::collections::VecDeque;

use occt_classify::pieces::vec3::{cross, dot, length, sub, times};
use occt_classify::pieces::{Node, Part, Piece, Sheet};

use super::pair::{apart, judge_edge, Verdict};
use crate::error::{Error, Result};

/// So many pairs of pieces are looked at. An edge that nearly touches a face along its way needs the most.
const MOST_PAIRS: usize = 50_000;

/// A crossing: the parameter of the edge, and how far to both sides of it the edge is within the tolerance of the face.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub t: f64,
    pub near: f64,
}

/// Where `edge` crosses the surface of `face` for parameters within `range`, but for the stretches that are `known`.
pub(crate) fn places(edge: &Part, face: &Part, range: [f64; 2], known: &[[f64; 2]], tol: f64) -> Result<Vec<Place>> {
    let mut queue: VecDeque<(&Node, &Node)> = VecDeque::new();
    for p in edge.pieces(0)? {
        queue.extend(face.pieces(0)?.iter().map(|q| (p, q)));
    }
    let least = (20.0 * tol).max(1e-5);
    let mut found: Vec<Place> = Vec::new();
    let mut pairs = 0;
    while let Some((p, q)) = queue.pop_front() {
        occt_parallel::tick();
        pairs += 1;
        if pairs > MOST_PAIRS {
            return Err(Error::Undecided("an edge runs so near a face that their pieces do not tell whether they cross".into()));
        }
        let (Some(pp), Some(qq)) = (p.piece(), q.piece()) else {
            if !apart(p, q) {
                if p.piece().is_none() {
                    queue.extend(edge.below(p, 0)?.iter().map(|x| (x, q)));
                } else {
                    queue.extend(face.below(q, 0)?.iter().map(|x| (p, x)));
                }
            }
            continue;
        };
        let (from, to) = (pp.middle[0] - pp.half[0], pp.middle[0] + pp.half[0]);
        // (A kink of a curve or a surface is no piece of it.)
        let is_kink = p.count < 1 || q.count < 2;
        if is_kink || to < range[0] || from > range[1] || known.iter().any(|k| k[0] <= from && to <= k[1]) {
            continue;
        }
        let small = p.reach < least && q.reach < least;
        let cut = match judge_edge((p, pp), (q, qq), tol) {
            Verdict::Apart | Verdict::Contact => continue,
            Verdict::Single(_) => {
                let (Some(c), Some(s)) = (edge.sheet(pp), face.sheet(qq)) else { continue };
                match settle((c, pp), (s, qq), tol)? {
                    Settled::At(x) => {
                        let same = |y: &Place| (y.t - x.t).abs() <= x.near.max(y.near);
                        if x.t >= range[0] && x.t <= range[1] && !found.iter().any(same) {
                            found.push(x);
                        }
                        continue;
                    }
                    Settled::Beside => continue,
                    // (Newton's method left the pieces: both have to be smaller, whichever is bent.)
                    Settled::Unknown => None,
                }
            }
            Verdict::Open(cut) => cut,
        };
        if small {
            continue;
        }
        let (first, across) = cut.unwrap_or((p.reach > q.reach, qq.across(q, q.off > 0.02 * q.reach)));
        if first {
            queue.extend(edge.below(p, 0)?.iter().map(|x| (x, q)));
        } else {
            queue.extend(face.below(q, across)?.iter().map(|x| (p, x)));
        }
    }
    found.sort_by(|a, b| a.t.total_cmp(&b.t));
    Ok(found)
}

enum Settled {
    At(Place),
    /// They would cross outside of the pieces.
    Beside,
    Unknown,
}

/// The crossing of two pieces that have one at most.
fn settle((c, a): (&Sheet, &Piece), (s, b): (&Sheet, &Piece), tol: f64) -> Result<Settled> {
    // The parameters of the edge and the surface, in halves of the pieces.
    let mut x = [0.0f64; 3];
    for _ in 0..30 {
        let e = c.geometry.jet([a.middle[0] + x[0] * a.half[0], 0.0])?;
        let f = s.geometry.jet([b.middle[0] + x[1] * b.half[0], b.middle[1] + x[2] * b.half[1]])?;
        let miss = sub(f.p, e.p);
        let (d, u, v) = (times(e.d[0], a.half[0]), times(f.d[0], -b.half[0]), times(f.d[1], -b.half[1]));
        let normal = cross(u, v);
        let det = dot(d, normal);
        if det.abs() < 1e-300 {
            return Ok(Settled::Unknown);
        }
        let step = [dot(miss, normal) / det, dot(miss, cross(v, d)) / det, dot(miss, cross(d, u)) / det];
        for i in 0..3 {
            x[i] += step[i];
        }
        // (Farther outside nobody knows how the pieces go on.)
        if x.iter().any(|x| x.is_nan() || x.abs() > 2.0) {
            return Ok(Settled::Unknown);
        }
        if step.iter().any(|s| s.abs() > 1e-10) {
            continue;
        }
        if x.iter().any(|x| x.abs() > 1.0 + 1e-6) {
            return Ok(Settled::Beside);
        }
        // How fast it leaves the face, and how much the two bend apart.
        let rate = (dot(e.d[0], normal) / length(normal)).abs();
        let bend = length(e.dd[0]);
        let near = (tol / rate.max(1e-300)).min((2.0 * tol / bend.max(1e-300)).sqrt());
        return Ok(Settled::At(Place { t: a.middle[0] + x[0] * a.half[0], near }));
    }
    Ok(Settled::Unknown)
}
