// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Curves through the points of a crossing line, with their curves on both surfaces: a spline of degree 5 through as few of
//! them as will do. Where that does not settle, cubic pieces from point to point with the right directions, cut in half until
//! the middle of each is where it should be. (A curve of many pieces costs all that is done with it later.) OCCT's approximations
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
use super::nodes::NODE;

/// So far a line may be off its curve where the surfaces are together but for rounding.
const NOWHERE: f64 = 1e-4;
/// So far a curve may be off where Newton's method finds no point of the line to measure it by.
const UNMEASURED: f64 = 1e-5;
const MOST_PIECES: usize = 5_000;
/// Where the sine of the angle of two surfaces is less, the place of their line is known from its direction alone.
const CLEAR: f64 = 3e-3;
/// Through more points than this no spline of degree 5 is laid.
const MOST_POINTS: usize = 200;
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

/// The poles, knots and multiplicities of a spline.
type Spline<const N: usize> = (Vec<[f64; N]>, Vec<f64>, Vec<i32>);

/// The spline of degree 5 through the points, with four derivatives everywhere. At least 6 points.
fn through<const N: usize>(at: &[(f64, [f64; N])]) -> Option<Spline<N>> {
    const P: usize = 5;
    let n = at.len();
    let (first, last) = (at[0].0, at[n - 1].0);
    let inner = (1..n - P).map(|j| at[j..j + P].iter().map(|x| x.0).sum::<f64>() / P as f64);
    let knots: Vec<f64> = std::iter::once(first).chain(inner).chain([last]).collect();
    if knots.windows(2).any(|w| w[1] <= w[0]) {
        return None;
    }
    let mut mults = vec![1; knots.len()];
    let ends = P as i32 + 1;
    (mults[0], mults[knots.len() - 1]) = (ends, ends);
    let flat: Vec<f64> = [first; P].into_iter().chain(knots.iter().copied()).chain([last; P]).collect();
    let mut poles: Vec<f64> = at.iter().flat_map(|x| x.1).collect();
    let ts: Vec<f64> = at.iter().map(|x| x.0).collect();
    occt_bspl::bsplclib::interpolate(P as i32, &flat, &ts, &vec![0; n], N, &mut poles).ok()?;
    let poles = poles.chunks(N).map(|p| std::array::from_fn(|i| p[i])).collect();
    Some((poles, knots, mults))
}

/// The point of a spline of degree 5 at `t`.
fn on_spline<const N: usize>((poles, knots, _): &Spline<N>, t: f64) -> [f64; N] {
    const P: usize = 5;
    let last = knots.len() - 1;
    let span = knots.partition_point(|k| *k <= t).clamp(1, last) - 1;
    let flat = |i: usize| knots[i.saturating_sub(P).min(last)];
    let mut d: [[f64; N]; P + 1] = std::array::from_fn(|i| poles[span + i]);
    for r in 1..=P {
        for j in (r..=P).rev() {
            let (a, b) = (flat(span + j), flat(span + j + P + 1 - r));
            let w = (t - a) / (b - a);
            d[j] = std::array::from_fn(|i| (1.0 - w) * d[j - 1][i] + w * d[j][i]);
        }
    }
    d[P]
}

/// The spline through as few of the points as will do. `real`: the right point for `t`, near a guess; `miss`: how far a point
/// of the spline is off, given the right one. With it how far it is off at most. None if it does not settle.
fn few<const N: usize>(
    at: &[(f64, [f64; N])],
    tol: f64,
    real: impl Fn(f64, &[f64; N]) -> Option<[f64; N]>,
    miss: impl Fn(f64, &[f64; N], &[f64; N]) -> Option<f64>,
) -> Option<(Spline<N>, f64)> {
    let mut all = at.to_vec();
    // By how many of the points it begins with.
    let step = (all.len() / 10).max(1);
    let mut used: Vec<bool> = (0..all.len()).map(|i| i % step == 0 || i + 1 == at.len()).collect();
    for _ in 0..12 {
        loop {
            // The widest gap gets one more until there are 6, and one that is much wider than its neighbour: such a spline
            // swings where the points do not come evenly.
            let on: Vec<usize> = (0..all.len()).filter(|&i| used[i]).collect();
            let wide = |w: &[usize]| all[w[1]].0 - all[w[0]].0;
            let gaps: Vec<&[usize]> = on.windows(2).collect();
            let uneven = |i: usize| {
                let beside = [i.checked_sub(1), Some(i + 1).filter(|&k| k < gaps.len())];
                beside.into_iter().flatten().any(|k| wide(gaps[i]) > 3.0 * wide(gaps[k]))
            };
            let few = on.len() < 6;
            let widest = (0..gaps.len()).filter(|&i| few || uneven(i)).max_by(|&i, &k| wide(gaps[i]).total_cmp(&wide(gaps[k])));
            let Some([i, k]) = widest.map(|i| [gaps[i][0], gaps[i][1]]).filter(|_| on.len() <= MOST_POINTS) else { break };
            if k - i > 1 {
                // The one nearest to the middle.
                let middle = 0.5 * (all[i].0 + all[k].0);
                let near = (i + 1..k).min_by(|&a, &b| (all[a].0 - middle).abs().total_cmp(&(all[b].0 - middle).abs()))?;
                used[near] = true;
                continue;
            }
            let t = 0.5 * (all[i].0 + all[k].0);
            let x = real(t, &std::array::from_fn(|c| 0.5 * (all[i].1[c] + all[k].1[c])))?;
            all.insert(k, (t, x));
            used.insert(k, true);
        }
        let chosen: Vec<(f64, [f64; N])> = all.iter().zip(&used).filter(|(_, u)| **u).map(|(x, _)| *x).collect();
        if chosen.len() > MOST_POINTS {
            return None;
        }
        let spline = through(&chosen)?;
        let mut worst = 0.0f64;
        // Between two points that it goes through it is held against those left out, or against a new one.
        let mut next = Vec::with_capacity(all.len());
        let mut good = true;
        let mut i = 0;
        while i < all.len() {
            next.push((all[i], used[i]));
            let Some(k) = (i + 1..all.len()).find(|&k| used[k]) else { break };
            let mut between: Vec<((f64, [f64; N]), bool)> = all[i + 1..k].iter().map(|x| (*x, false)).collect();
            if between.is_empty() {
                let t = 0.5 * (all[i].0 + all[k].0);
                between.push(((t, real(t, &on_spline(&spline, t))?), false));
            }
            let mut off = 0.0f64;
            for (x, _) in &between {
                off = off.max(miss(x.0, &on_spline(&spline, x.0), &x.1)?);
            }
            worst = worst.max(off);
            if off > tol {
                good = false;
                let middle = between.len() / 2;
                between[middle].1 = true;
            }
            next.extend(between);
            i = k;
        }
        if good {
            return Some((spline, worst));
        }
        (all, used) = next.into_iter().unzip();
    }
    None
}

/// Two of the numbers of a spline as a curve on a surface.
fn on_surface<const N: usize>((poles, knots, mults): &Spline<N>, first: usize) -> Result<HCurve2d> {
    let poles = poles.iter().map(|p| Pnt2d::new(p[first], p[first + 1])).collect();
    Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, knots.clone(), mults.clone(), 5, false)?)))
}

fn curve_2d<const N: usize>(k: &[Knot<N>], first: usize) -> Result<HCurve2d> {
    let (poles, knots, mults) = spline(k);
    let poles = poles.iter().map(|p| Pnt2d::new(p[first], p[first + 1])).collect();
    Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, knots, mults, 3, false)?)))
}

/// The sine of the angle of the two surfaces, by their four derivatives.
pub(super) fn sine(d: &[V; 4]) -> f64 {
    let (m, n) = (cross(d[0], d[1]), cross(d[2], d[3]));
    length(cross(m, n)) / (length(m) * length(n))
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
    let Some(mut points) = points else { return Ok(None) };
    // Beside a node the points lie to and fro.
    let mut at = at.to_vec();
    let is_node = |x: &Uv| two.ders(x).is_some_and(|g| sine(&g.d) < 1e-7);
    let ends = [is_node(&at[0]), is_node(&at[at.len() - 1])].map(|is| if is { NODE } else { 0.0 });
    let (first, last) = (points[0], points[points.len() - 1]);
    let says = |i: usize, p: V| i == 0 || i + 1 == points.len() || length(sub(p, first)) >= ends[0] && length(sub(p, last)) >= ends[1];
    let kept: Vec<bool> = points.iter().enumerate().map(|(i, p)| says(i, *p)).collect();
    let mut i = kept.iter();
    at.retain(|_| i.next() == Some(&true));
    let mut i = kept.iter();
    points.retain(|_| i.next() == Some(&true));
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
    let points: Vec<(f64, [f64; 7])> = knots.iter().map(|k| (k.t, k.x)).collect();
    let whole = |x: &Uv, p: V| [p[0], p[1], p[2], x[0], x[1], x[2], x[3]];
    let real = |_: f64, m: &[f64; 7]| {
        // Across the line, whose way is that of the two normals.
        let (x, p) = ([m[3], m[4], m[5], m[6]], [m[0], m[1], m[2]]);
        let g = two.ders(&x)?;
        let way = cross(cross(g.d[0], g.d[1]), cross(g.d[2], g.d[3]));
        let on = two.solve(x, &Fix::Ahead(p, times(way, 1.0 / length(way)), 0.0))?;
        two.ders(&on).map(|g| whole(&on, g.p))
    };
    let miss = |_: f64, m: &[f64; 7], real: &[f64; 7]| {
        let (p, on) = ([m[0], m[1], m[2]], two.ders(&[m[3], m[4], m[5], m[6]])?);
        let off = length(sub(on.p, p)).max(length(sub(on.q, p)));
        let aside = length(sub([real[0], real[1], real[2]], p));
        Some(if off < 0.1 * tol && aside < NOWHERE { off } else { off.max(aside) })
    };
    // (Where the surfaces hardly cross the points lie beside the line by chance, and a spline through them swings.)
    let clear = |x: &Uv| two.ders(x).is_some_and(|g| sine(&g.d) > CLEAR);
    let fit = if at.iter().all(clear) { few(&points, tol, real, miss) } else { None };
    if let Some((spline, worst)) = fit {
        let (first, second) = (on_surface(&spline, 3)?, on_surface(&spline, 5)?);
        let poles = spline.0.iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
        let curve: HCurve = Arc::new(Curve::BSpline(BSplineCurve::new(poles, spline.1, spline.2, 5, false)?));
        return Ok(Some(Curve3d::new(Some(curve), Some(first), Some(second), worst, 0.0)));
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

/// The line of which `c` is a rough curve, made anew from its points. None where they do not lie on a line beside it.
pub(crate) fn anew(two: &Two<'_>, c: &Curve3d, off: f64) -> Result<Option<Curve3d>> {
    let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok(None) };
    let (from, to) = (c3.first_parameter(), c3.last_parameter());
    let pieces = 40.max(if let Curve::BSpline(b) = &**c3 { b.knots().len() } else { 0 });
    let ts: Vec<f64> = (0..=pieces).map(|i| from + (to - from) * i as f64 / pieces as f64).collect();
    let places = ts.iter().map(|t| c3.d0(*t).map(|p| [p.x(), p.y(), p.z()])).collect::<occt_geom::Result<Vec<V>>>()?;
    let mut at = Vec::with_capacity(ts.len());
    for (i, t) in ts.iter().enumerate() {
        let (a, b, p) = (p1.d0(*t)?, p2.d0(*t)?, places[i]);
        // (A ring ends in the very point where it begins.)
        let i = if i == pieces && length(sub(places[0], places[pieces])) < two.tol() { 0 } else { i };
        let way = sub(places[i + usize::from(i < pieces)], places[i.saturating_sub(1)]);
        let x = [a.x(), a.y(), b.x(), b.y()];
        let ahead = Fix::Ahead(p, times(way, 1.0 / length(way)), 0.0);
        // An end on the border of a face stays there: an edge of the face passes, and the two have to meet.
        let border = (0..4).filter(|_| i == 0 || i == pieces).find_map(|k| {
            let speed = length(two.ders(&x)?.d[k]);
            [two.lo[k], two.hi[k]].into_iter().find(|end| (x[k] - end).abs() * speed <= off).map(|end| Fix::Param(k, end))
        });
        let on = border.and_then(|fix| two.solve(x, &fix)).or_else(|| two.solve(x, &ahead));
        let Some((x, g)) = on.and_then(|x| Some((x, two.ders(&x)?))) else { return Ok(None) };
        if length(sub(g.p, p)) > 10.0 * off {
            return Ok(None);
        }
        at.push(x);
    }
    let made = curve_through(two, &at, 0.5 * occt_gp::precision::confusion())?;
    Ok(made.map(|m| Curve3d::new(m.curve().cloned(), m.first_curve2d().cloned(), m.second_curve2d().cloned(), m.tolerance(), c.tangential_tolerance())))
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
    let points: Vec<(f64, [f64; 2])> = done.iter().map(|k| (k.t, k.x)).collect();
    let real = |t: f64, x: &[f64; 2]| foot(t, *x, false).map(|k| k.x);
    let miss = |t: f64, x: &[f64; 2], _: &[f64; 2]| Some(length(sub(xyz(&s.d0(x[0], x[1]).ok()?), point(t)?.0)));
    if let Some((spline, _)) = few(&points, tol, real, miss) {
        return Ok(Some(on_surface(&spline, 0)?));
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
