// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Curves through the points of a crossing line, with their curves on both surfaces: cubic pieces from point to point
//! with the right directions, cut in half until the middle of each is where it should be. OCCT's approximations
//! (GeomInt_WLApprox, ProjLib) have a fixed number of pieces, and beside the pole of a ball, where the angle turns by half
//! a turn within a hair, their curve on the surface leaves the line by millimetres.

use std::sync::Arc;

use occt_classify::pieces::vec3::{cross, dot, length, sub, times, V};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve, GeomAdaptorSurface, GeomSurface, HCurve, HSurface};
use occt_gp::{Pnt, Pnt2d};
use occt_intss::intpatch::intersection::two::{Fix, Two, Uv};

use crate::curve::Curve3d;
use crate::error::Result;

/// So far a line may be off its curve where the surfaces are together but for rounding.
const NOWHERE: f64 = 1e-4;
/// So far a curve may be off where Newton's method finds no point of the line to measure it by.
const UNMEASURED: f64 = 1e-5;
const MOST_PIECES: usize = 5_000;
/// Where a whole turn of a parameter moves a point by less (mm), as beside a pole, its speed is rounding.
const STANDS: f64 = 1e-6;

/// `N` numbers and how fast they change.
#[derive(Clone, Copy)]
struct Knot<const N: usize> {
    t: f64,
    x: [f64; N],
    dx: [f64; N],
}

/// The cubic from `a` to `b` at the part `w` of the way.
fn between<const N: usize>(a: &Knot<N>, b: &Knot<N>, w: f64) -> [f64; N] {
    let h = b.t - a.t;
    let (w2, w3) = (w * w, w * w * w);
    let (p, q) = (2.0 * w3 - 3.0 * w2 + 1.0, 3.0 * w2 - 2.0 * w3);
    let (r, s) = ((w3 - 2.0 * w2 + w) * h, (w3 - w2) * h);
    std::array::from_fn(|i| p * a.x[i] + q * b.x[i] + r * a.dx[i] + s * b.dx[i])
}

/// The poles, knots and multiplicities of the cubic pieces through all of them.
fn spline<const N: usize>(k: &[Knot<N>]) -> (Vec<[f64; N]>, Vec<f64>, Vec<i32>) {
    let mut poles = vec![k[0].x];
    for w in k.windows(2) {
        let third = (w[1].t - w[0].t) / 3.0;
        poles.push(std::array::from_fn(|i| w[0].x[i] + w[0].dx[i] * third));
        poles.push(std::array::from_fn(|i| w[1].x[i] - w[1].dx[i] * third));
    }
    poles.push(k[k.len() - 1].x);
    let mut mults = vec![2; k.len()];
    mults[0] = 4;
    mults[k.len() - 1] = 4;
    (poles, k.iter().map(|k| k.t).collect(), mults)
}

fn curve_2d<const N: usize>(k: &[Knot<N>], first: usize) -> Result<HCurve2d> {
    let (poles, knots, mults) = spline(k);
    let poles = poles.iter().map(|p| Pnt2d::new(p[first], p[first + 1])).collect();
    Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, knots, mults, 3, false)?)))
}

/// The curve through the points of a traced line: 3 numbers for the place, 4 for the parameters.
pub(crate) fn curve_through(two: &Two<'_>, at: &[Uv], tol: f64) -> Result<Option<Curve3d>> {
    let knot = |x: &Uv, like: V| -> Option<Knot<7>> {
        let g = two.ders(x)?;
        let (m, n) = (cross(g.d[0], g.d[1]), cross(g.d[2], g.d[3]));
        let t = cross(times(m, 1.0 / length(m)), times(n, 1.0 / length(n)));
        // Where the surfaces touch the line goes on as it came.
        let t = if length(t) > 1e-7 { times(t, 1.0 / length(t)) } else { times(like, 1.0 / length(like)) };
        let t = if dot(t, like) < 0.0 { times(t, -1.0) } else { t };
        let rate = Two::rates(&g, t)?;
        let p = g.p;
        Some(Knot { t: 0.0, x: [p[0], p[1], p[2], x[0], x[1], x[2], x[3]], dx: [t[0], t[1], t[2], rate[0], rate[1], rate[2], rate[3]] })
    };
    let place = |k: &Knot<7>| -> V { [k.x[0], k.x[1], k.x[2]] };
    let way = |k: &Knot<7>| -> V { [k.dx[0], k.dx[1], k.dx[2]] };
    let points: Option<Vec<V>> = at.iter().map(|x| two.ders(x).map(|g| g.p)).collect();
    let Some(points) = points else { return Ok(None) };
    let mut knots: Vec<Knot<7>> = Vec::with_capacity(at.len());
    for (i, x) in at.iter().enumerate() {
        let like = sub(points[(i + 1).min(points.len() - 1)], points[i.saturating_sub(1)]);
        let Some(mut k) = knot(x, like) else { return Ok(None) };
        if let Some(last) = knots.last() {
            let chord = length(sub(place(&k), place(last)));
            if chord < 1e-12 {
                continue;
            }
            // The length of the arc, not of its chord.
            let turn = dot(way(&k), way(last)).clamp(-1.0, 1.0).acos();
            k.t = last.t + chord * (1.0 + turn * turn / 24.0);
        }
        knots.push(k);
    }
    if knots.len() < 2 {
        return Ok(None);
    }
    for i in 0..knots.len() {
        let k = knots[i];
        let Some(g) = two.ders(&[k.x[3], k.x[4], k.x[5], k.x[6]]) else { return Ok(None) };
        let beside = knots[if i == 0 { 1 } else { i - 1 }];
        for c in (0..4).filter(|&c| length(g.d[c]) * two.width(c) < STANDS) {
            knots[i].dx[3 + c] = (beside.x[3 + c] - k.x[3 + c]) / (beside.t - k.t);
        }
    }
    let mut done = vec![knots[0]];
    let mut open: Vec<Knot<7>> = knots[1..].iter().rev().copied().collect();
    let mut worst = 0.0f64;
    while let Some(b) = open.last().copied() {
        let a = done[done.len() - 1];
        let m = between(&a, &b, 0.5);
        let p: V = [m[0], m[1], m[2]];
        let dir = sub(place(&b), place(&a));
        let dir = times(dir, 1.0 / length(dir));
        let on = two.ders(&[m[3], m[4], m[5], m[6]]);
        let real = two.solve([m[3], m[4], m[5], m[6]], &Fix::Ahead(p, dir, 0.0));
        let Some(on) = on else { return Ok(None) };
        let off = length(sub(on.p, p)).max(length(sub(on.q, p)));
        let Some(real) = real else {
            // (Beside a place where the surfaces touch Newton's method may fail.)
            if off > UNMEASURED {
                return Ok(None);
            }
            worst = worst.max(off);
            done.push(b);
            open.pop();
            continue;
        };
        let Some(mut k) = knot(&real, dir) else { return Ok(None) };
        // (Where the surfaces hardly cross, the line lies nowhere in particular: what is on both is on it.)
        let aside = length(sub(place(&k), p));
        let miss = if off < 0.1 * tol && aside < NOWHERE { off } else { off.max(aside) };
        if miss > tol && b.t - a.t > 1e-7 * (1.0 + b.t.abs()) && done.len() + open.len() < MOST_PIECES {
            k.t = 0.5 * (a.t + b.t);
            open.push(k);
        } else {
            worst = worst.max(miss);
            done.push(b);
            open.pop();
        }
    }
    let (poles, k, mults) = spline(&done);
    let poles = poles.iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let curve: HCurve = Arc::new(Curve::BSpline(BSplineCurve::new(poles, k, mults, 3, false)?));
    Ok(Some(Curve3d::new(Some(curve), Some(curve_2d(&done, 3)?), Some(curve_2d(&done, 5)?), worst, 0.0)))
}

/// The curve on `s` that `c` is from `from` to `to`, if all of it lies within `tol` of the surface. `start` are the parameters
/// of its first point, about.
pub(crate) fn curve_on(h: &GeomAdaptorSurface, c: &HCurve, [from, to]: [f64; 2], start: [f64; 2], tol: f64) -> Result<Option<HCurve2d>> {
    let Some(s) = h.surface() else { return Ok(None) };
    let (u0, u1, v0, v1) = h.bounds();
    let (width, middle) = ([u1 - u0, v1 - v0], [0.5 * (u0 + u1), 0.5 * (v0 + v1)]);
    let closed = [h.is_u_closed(), h.is_v_closed()];
    let xyz = |p: &occt_gp::Pnt| -> V { [p.x(), p.y(), p.z()] };
    let vec = |v: &occt_gp::Vec3| -> V { [v.x(), v.y(), v.z()] };
    let point = |t: f64| c.d1(t).ok().map(|r| (xyz(&r.p), vec(&r.d1)));
    // The nearest point of the surface to that of the curve, from `x` on, and how fast it moves.
    let foot = |t: f64, mut x: [f64; 2], far: bool| -> Option<Knot<2>> {
        let (p, dp) = point(t)?;
        let mut last = None;
        for _ in 0..30 {
            let r = s.d1(x[0], x[1]).ok()?;
            let (a, b) = (vec(&r.d1u), vec(&r.d1v));
            let (aa, bb, ab) = (dot(a, a), dot(b, b), dot(a, b));
            let det = aa * bb - ab * ab;
            if det <= 1e-24 * aa * bb || det == 0.0 {
                return None;
            }
            let by = |v: V| [(dot(v, a) * bb - dot(v, b) * ab) / det, (dot(v, b) * aa - dot(v, a) * ab) / det];
            let miss = sub(p, xyz(&r.p));
            let mut step = by(miss);
            last = Some((Knot { t, x, dx: by(dp) }, length(miss)));
            if (0..2).any(|i| step[i].abs() > 0.1 * width[i]) {
                if !far {
                    return None;
                }
                step = [0, 1].map(|i| step[i].clamp(-0.1 * width[i], 0.1 * width[i]));
            }
            if step.iter().zip(width).all(|(s, w)| s.abs() < 1e-14 * w) {
                break;
            }
            x = [x[0] + step[0], x[1] + step[1]];
        }
        last.filter(|(_, off)| *off <= tol).map(|(k, _)| k)
    };
    // Beside a pole the old curve may be wrong by any angle: then the same height with other angles.
    let starts = (0..32).map(|i| {
        let turned = |k: usize| start[k] + if i % 2 == k { (i / 2) as f64 / 16.0 * width[k] } else { 0.0 };
        [turned(0), turned(1)]
    });
    let Some(mut now) = starts.into_iter().find_map(|x| foot(from, x, true)) else { return Ok(None) };
    let mut done = vec![now];
    let mut h = (to - from) / 50.0;
    while now.t < to {
        // A step along which neither parameter runs far, and which ends where the speed at its start leads.
        let fastest = (0..2).map(|i| 0.02 * width[i] / now.dx[i].abs().max(1e-300)).fold(h, f64::min);
        let mut step = fastest.min(to - now.t);
        let next = loop {
            if step < 1e-13 * (to - from) || done.len() > MOST_PIECES {
                return Ok(None);
            }
            let end = if step >= (to - now.t) * 0.999 { to } else { now.t + step };
            let step_on = foot(end, [now.x[0] + now.dx[0] * (end - now.t), now.x[1] + now.dx[1] * (end - now.t)], false);
            if let Some(k) = step_on {
                let steady = (0..2).all(|i| (k.x[i] - now.x[i] - now.dx[i] * (end - now.t)).abs() < 0.01 * width[i]);
                if steady {
                    let m = between(&now, &k, 0.5);
                    let there = s.d0(m[0], m[1]).ok().map(|p| xyz(&p));
                    let here = point(0.5 * (now.t + end)).map(|p| p.0);
                    if let (Some(a), Some(b)) = (there, here) {
                        if length(sub(a, b)) <= tol {
                            break k;
                        }
                    }
                }
            }
            step *= 0.5;
        };
        h = 2.0 * (next.t - now.t);
        done.push(next);
        now = next;
    }
    // Into the range of the surface, which may turn full circle. A curve that goes over its border would have to be cut.
    for i in 0..2 {
        let (low, high) = done.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), k| (l.min(k.x[i]), h.max(k.x[i])));
        let turns = if closed[i] { ((0.5 * (low + high) - middle[i]) / width[i]).round() * width[i] } else { 0.0 };
        done.iter_mut().for_each(|k| k.x[i] -= turns);
        if closed[i] && (low - turns < middle[i] - 0.500001 * width[i] || high - turns > middle[i] + 0.500001 * width[i]) {
            return Ok(None);
        }
    }
    Ok(Some(curve_2d(&done, 0)?))
}

/// How far the curves on the surfaces are from the curve in space, and the points of the two surfaces from each other.
pub(crate) fn off(c: &Curve3d, surfaces: [&HSurface; 2]) -> Result<Option<[f64; 2]>> {
    let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok(None) };
    let (from, to) = (c3.first_parameter(), c3.last_parameter());
    if !(to - from).is_finite() || (to - from).abs() > 1e50 {
        return Ok(None);
    }
    let mut most = [0.0f64; 2];
    // (Between two knots that are close together an approximation may leave the line by metres.)
    let mut knots: Vec<f64> = (0..=25).map(|i| from + (to - from) * i as f64 / 25.0).collect();
    if let Curve::BSpline(b) = &**c3 {
        knots.extend(b.knots());
    }
    for c in [p1, p2] {
        if let Curve2d::BSpline(b) = &**c {
            knots.extend(b.knots());
        }
    }
    knots.retain(|t| *t >= from && *t <= to);
    knots.sort_by(f64::total_cmp);
    let inner = knots.windows(2).filter(|w| w[1] > w[0]).flat_map(|w| [0.2, 0.5, 0.8].map(|x| w[0] + (w[1] - w[0]) * x));
    for t in [from, to].into_iter().chain(inner) {
        let p = c3.d0(t)?;
        for (k, (pc, s)) in [p1, p2].into_iter().zip(surfaces).enumerate() {
            let x = pc.d0(t)?;
            most[k] = most[k].max(s.d0(x.x(), x.y())?.distance(&p));
        }
    }
    Ok(Some(most))
}
