// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Curves along the points of a crossing line, with their curves on both surfaces, by OCCT's own approximation of the lines
//! that it walks (GeomInt_WLApprox). OCCT looks at the distance in the points alone and takes one tolerance for millimetres and
//! radians: between the points, where the line has a sharp bend, and on a large surface its curve may be off by far more. Here
//! the curve is looked at between its knots too, and where it is off the line gets more points.

use std::collections::BTreeSet;
use std::sync::Arc;

use occt_brepadaptor::SurfaceAdaptor;
use occt_classify::pieces::vec3::{cross, dot, length, sub, times, V};
use occt_extrema::ProjectPointOnCurve;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineCurve, Curve, GeomCurve, GeomSurface, HCurve, HSurface};
use occt_geomint::knot_tools::define_par_type;
use occt_geomint::WLApprox;
use occt_gp::{Pnt, Pnt2d};
use occt_intss::intpatch::intersection::two::{Fix, Two, Uv};
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::line_on_2s::LineOn2S;
use occt_intss::intsurf::pnt_on_2s::PntOn2S;
use occt_intss::intsurf::quadric::Quadric;

use crate::curve::Curve3d;
use crate::error::Result;
use crate::face_face::{mbspc_curve2d, mbspc_curve3d};
use super::nodes::NODE;

/// Two points of a line whose directions have a smaller cosine (0.2 rad) get one between them, unless they are this near (mm).
const BENT: f64 = 0.98;
const SHORT: f64 = 1e-5;
/// Along more points than this no curve is laid, and it does not get more so many times.
const MOST_POINTS: usize = 4000;
const ROUNDS: usize = 16;
/// A wall of many spans (a banked rail) bends its line at every one of them, and each point more helps little. From so many
/// points on the curve is good where it is no farther off than OCCT's own curves may be (mm).
const MANY_POINTS: usize = 1000;
/// A known curve that is farther than this from one of the faces is made anew.
pub(crate) const ASTRAY: f64 = 1e-6;

/// A point of a crossing line: its place, its parameters on both surfaces, the way of the line and how fast the parameters
/// change along it.
#[derive(Clone, Copy)]
struct Point {
    p: V,
    x: Uv,
    way: V,
    rate: Uv,
}

impl Point {
    /// `like`: which way the line goes, about.
    fn new(two: &Two<'_>, x: Uv, like: V) -> Option<Point> {
        let g = two.ders(&x)?;
        let (m, n) = (cross(g.d[0], g.d[1]), cross(g.d[2], g.d[3]));
        let t = cross(times(m, 1.0 / length(m)), times(n, 1.0 / length(n)));
        // Where the surfaces touch the line goes on as it came.
        let t = if length(t) > 1e-7 { times(t, 1.0 / length(t)) } else { times(like, 1.0 / length(like)) };
        let way = if dot(t, like) < 0.0 { times(t, -1.0) } else { t };
        // (In the pole of a surface nothing says how fast the angle changes.)
        Some(Point { p: g.p, x, way, rate: Two::rates(&g, way).unwrap_or([0.0; 4]) })
    }

    /// The point of the line between two that are near each other.
    fn between(two: &Two<'_>, a: &Point, b: &Point) -> Option<Point> {
        let chord = sub(b.p, a.p);
        let far = length(chord);
        // (In the pole of a ball the rate of the angle is rounding.)
        let bend = |i: usize| Some(0.125 * far * (a.rate[i] - b.rate[i])).filter(|d| d.abs() < (b.x[i] - a.x[i]).abs());
        let x = std::array::from_fn(|i| 0.5 * (a.x[i] + b.x[i]) + bend(i).unwrap_or(0.0));
        let p = std::array::from_fn(|i| 0.5 * (a.p[i] + b.p[i]) + 0.125 * far * (a.way[i] - b.way[i]));
        Point::new(two, two.solve(x, &Fix::Ahead(p, times(chord, 1.0 / far), 0.0))?, chord)
    }
}

/// Puts a point between those with the numbers `at` and the next ones. Gives the numbers of the new ones.
fn halve(two: &Two<'_>, all: &mut Vec<Point>, at: &BTreeSet<usize>) -> Vec<usize> {
    let (mut next, mut new) = (Vec::with_capacity(all.len() + at.len()), Vec::new());
    for (i, a) in all.iter().enumerate() {
        next.push(*a);
        if let Some(m) = all.get(i + 1).filter(|_| at.contains(&i)).and_then(|b| Point::between(two, a, b)) {
            new.push(next.len());
            next.push(m);
        }
    }
    *all = next;
    new
}

/// The sine of the angle of the two surfaces, by their four derivatives.
pub(super) fn sine(d: &[V; 4]) -> f64 {
    let (m, n) = (cross(d[0], d[1]), cross(d[2], d[3]));
    length(cross(m, n)) / (length(m) * length(n))
}

/// The curve through the points of a traced line, nowhere farther than `tol` from either surface (or than [`ASTRAY`], where that
/// takes too many points), with as few poles as that allows. None if it does not settle.
pub(crate) fn curve_through(two: &Two<'_>, at: &[Uv], tol: f64) -> Result<Option<Curve3d>> {
    let Some(mut all) = points(two, at) else { return Ok(None) };
    let surfaces = two.surfaces();
    let [SurfaceAdaptor::Geom(h1), SurfaceAdaptor::Geom(h2)] = surfaces else { return Ok(None) };
    let (Some(s1), Some(s2)) = (h1.surface(), h2.surface()) else { return Ok(None) };
    // How far a point moves at most with a parameter of a surface: so much finer has the approximation to be in them.
    let mut speed = 1.0f64;
    // (Nor can it be nearer to both surfaces than the points that it goes through.)
    let mut tol = tol;
    for a in &all {
        let Some(g) = two.ders(&a.x) else { return Ok(None) };
        tol = tol.max(1.1 * length(sub(g.p, g.q)));
        speed = g.d.iter().map(|d| length(*d)).fold(speed, f64::max);
    }
    let mut app = WLApprox::new();
    for _ in 0..ROUNDS {
        angles_in_poles(two, &mut all);
        let mut line = LineOn2S::new();
        for Point { p, x, .. } in &all {
            let mut on = PntOn2S::new();
            on.set_value(&Pnt::new(p[0], p[1], p[2]), x[0], x[1], x[2], x[3]);
            line.add(&on);
        }
        let line = WLine::new(line, false, LineTrans::Undecided);
        let n = line.nb_pnts();
        app.set_parameters(tol, tol / speed, 4, 8, 0, 30, true, define_par_type(&line, 1, n, true, true, true));
        if app.perform(surfaces[0], surfaces[1], &line, true, true, true, 1, n).is_err() || !app.is_done() {
            return Ok(None);
        }
        let made = app.value(1);
        let (n, knots, mults, degree) = (made.nb_poles() as usize, made.knots(), made.multiplicities(), made.degree());
        let flat = |i: usize| -> Result<HCurve2d> {
            let poles = mbspc_curve2d(made, i, n);
            Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, knots.to_vec(), mults.to_vec(), degree, false)?)))
        };
        let poles = mbspc_curve3d(made, 1, n);
        let c: HCurve = Arc::new(Curve::BSpline(BSplineCurve::new(poles, knots.to_vec(), mults.to_vec(), degree, false)?));
        let mut curve = Curve3d::new(Some(c.clone()), Some(flat(2)?), Some(flat(3)?), 0.0, 0.0);
        let mut worst = 0.0f64;
        let mut wide = BTreeSet::new();
        for t in samples(&curve) {
            let [a, b] = far_at(&curve, [s1, s2], t)?;
            worst = worst.max(a).max(b);
            if a.max(b) > tol {
                let p = c.d0(t)?;
                let away = |i: usize| length(sub(all[i].p, [p.x(), p.y(), p.z()]));
                let near = (0..all.len()).min_by(|&a, &b| away(a).total_cmp(&away(b))).unwrap_or(0);
                wide.extend(near.saturating_sub(3)..(near + 3).min(all.len() - 1));
            }
        }
        if worst <= tol || worst <= ASTRAY && all.len() >= MANY_POINTS {
            curve.set_tolerance(worst);
            return Ok(Some(curve));
        }
        if all.len() + wide.len() > MOST_POINTS || halve(two, &mut all, &wide).is_empty() {
            return Ok(None);
        }
    }
    Ok(None)
}

/// The end of a line may be the pole of a ball or the tip of a cone, and any angle is right for that point. The curve needs
/// the one with which the line comes there: it goes on as at the three points beside it.
fn angles_in_poles(two: &Two<'_>, all: &mut [Point]) {
    let last = all.len() - 1;
    if last < 3 {
        return;
    }
    for at in [[0, 1, 2, 3], [last, last - 1, last - 2, last - 3]] {
        let Some(g) = two.ders(&all[at[0]].x) else { continue };
        let far = at.map(|i| length(sub(all[i].p, all[at[0]].p)));
        for k in [0, 2] {
            // (No angle moves the point by as much as the tolerance then.)
            if length(g.d[k]) < 0.1 * occt_gp::precision::confusion() && far[0] < far[1] && far[1] < far[2] && far[2] < far[3] {
                let share = |i: usize| [1, 2, 3].iter().filter(|&&j| j != i).map(|&j| far[j] / (far[j] - far[i])).product::<f64>();
                all[at[0]].x[k] = (1..4).map(|i| share(i) * all[at[i]].x[k]).sum();
            }
        }
    }
}

/// The points that a curve is laid along: none beside a node, where they lie to and fro, none twice, and more in a bend.
fn points(two: &Two<'_>, at: &[Uv]) -> Option<Vec<Point>> {
    let last = at.len() - 1;
    let places = at.iter().map(|x| two.ders(x).map(|g| g.p)).collect::<Option<Vec<V>>>()?;
    let beside = [0, last].map(|e| two.ders(&at[e]).filter(|g| sine(&g.d) < 1e-7).map(|g| g.p));
    let says = |i: usize| i == 0 || i == last || beside.iter().flatten().all(|node| length(sub(places[i], *node)) >= NODE);
    let kept: Vec<usize> = (0..=last).filter(|&i| says(i)).collect();
    let mut all: Vec<Point> = Vec::with_capacity(kept.len());
    for (k, &i) in kept.iter().enumerate() {
        let like = sub(places[kept[(k + 1).min(kept.len() - 1)]], places[kept[k.saturating_sub(1)]]);
        let a = Point::new(two, at[i], like)?;
        if all.last().is_none_or(|b| length(sub(a.p, b.p)) >= 1e-12) {
            all.push(a);
        }
    }
    if all.len() < 2 {
        return None;
    }
    let is_bent = |a: &Point, b: &Point| dot(a.way, b.way) < BENT && length(sub(a.p, b.p)) > SHORT;
    let mut bent: BTreeSet<usize> = (1..all.len()).map(|i| i - 1).filter(|&i| is_bent(&all[i], &all[i + 1])).collect();
    while !bent.is_empty() && all.len() < MOST_POINTS {
        occt_parallel::tick();
        let new = halve(two, &mut all, &bent);
        bent = new.into_iter().flat_map(|i| [i - 1, i]).filter(|&i| is_bent(&all[i], &all[i + 1])).collect();
    }
    Some(all)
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
        if length(sub(g.p, p)) > 2.0 * off / sine(&g.d).max(1e-3) {
            return Ok(None);
        }
        at.push(x);
    }
    let made = curve_through(two, &at, 0.5 * occt_gp::precision::confusion())?;
    Ok(made.map(|m| Curve3d::new(m.curve().cloned(), m.first_curve2d().cloned(), m.second_curve2d().cloned(), m.tolerance(), c.tangential_tolerance())))
}

/// The parameters at which a curve is looked at: all along it, and between any two knots of it and of its curves on the surfaces.
/// (Between two knots that are close together an approximation may leave the line by metres.)
fn samples(c: &Curve3d) -> Vec<f64> {
    let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Vec::new() };
    let (from, to) = (c3.first_parameter(), c3.last_parameter());
    if !(to - from).is_finite() || (to - from).abs() > 1e50 {
        return Vec::new();
    }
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
    [from, to].into_iter().chain(inner).collect()
}

/// How far the points of the two surfaces are from the point of the curve at `t`.
fn far_at(c: &Curve3d, surfaces: [&HSurface; 2], t: f64) -> Result<[f64; 2]> {
    let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok([0.0; 2]) };
    let (p, x, y) = (c3.d0(t)?, p1.d0(t)?, p2.d0(t)?);
    Ok([surfaces[0].d0(x.x(), x.y())?.distance(&p), surfaces[1].d0(y.x(), y.y())?.distance(&p)])
}

/// Whether the curve in space is a line, a circle or another conic that lies in both surfaces.
pub(crate) fn is_exact(c: &Curve3d, surfaces: &[Quadric; 2]) -> bool {
    let Some(c3) = c.curve() else { return false };
    let whole = if let Curve::Trimmed(t) = &**c3 { t.basis_curve() } else { c3 };
    if !matches!(**whole, Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_)) {
        return false;
    }
    let ts = samples(c);
    !ts.is_empty() && ts.iter().all(|t| c3.d0(*t).is_ok_and(|p| surfaces.iter().all(|s| s.distance(&p).abs() <= ASTRAY)))
}

/// Whether the curve in space passes beside a pole of a ball or the tip of a cone, farther than `tol` from it but not much farther
/// than its curves on the surfaces are `off`. Those may go through the pole then, or around it on the wrong side.
pub(crate) fn passes_a_pole(c: &Curve3d, surfaces: &[Quadric; 2], tol: f64, off: f64) -> Result<bool> {
    let Some(c3) = c.curve() else { return Ok(false) };
    let (from, to) = (c3.first_parameter(), c3.last_parameter());
    for p in surfaces.iter().flat_map(Quadric::points) {
        let mut aside = c3.d0(from)?.distance(&p).min(c3.d0(to)?.distance(&p));
        let on = ProjectPointOnCurve::with_range(&p, c3, from, to)?;
        if on.nb_points() > 0 {
            aside = aside.min(on.lower_distance()?);
        }
        if aside > tol && aside <= 2.0 * off {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The curve `c`, which is exact in space, with new curves on the surfaces where they are off by more than [`ASTRAY`]: cubic
/// pieces, the shorter the faster the angle turns. None if that does not settle.
pub(crate) fn laid_anew(c: &Curve3d, quadrics: &[Quadric; 2], surfaces: [&HSurface; 2]) -> Result<Option<Curve3d>> {
    let (Some(c3), Some(p1), Some(p2)) = (c.curve(), c.first_curve2d(), c.second_curve2d()) else { return Ok(None) };
    let mut flat = [p1.clone(), p2.clone()];
    for k in 0..2 {
        let one = |t: f64| far_at(c, surfaces, t).map(|far| far[k]);
        let far = samples(c).into_iter().map(one).collect::<Result<Vec<f64>>>()?;
        if far.into_iter().fold(0.0, f64::max) > ASTRAY {
            let Some(new) = laid_on(c3, &flat[k], &quadrics[k], surfaces[k])? else { return Ok(None) };
            flat[k] = new;
        }
    }
    let [a, b] = flat;
    Ok(Some(Curve3d::new(Some(c3.clone()), Some(a), Some(b), c.tolerance(), c.tangential_tolerance())))
}

/// `old` tells how many turns to add to the angles.
fn laid_on(c3: &HCurve, old: &HCurve2d, q: &Quadric, s: &HSurface) -> Result<Option<HCurve2d>> {
    let period = [s.is_u_periodic().then(|| s.u_period()).transpose()?, s.is_v_periodic().then(|| s.v_period()).transpose()?];
    // The parameters at `t` and how fast they change, with the angles as near as can be to `like`.
    let at = |t: f64, like: [f64; 2]| -> Result<Option<[[f64; 2]; 2]>> {
        let d = c3.d1(t)?;
        let (u, v) = q.parameters(&d.p);
        let mut x = [u, v];
        for i in 0..2 {
            x[i] -= period[i].map_or(0.0, |p| ((x[i] - like[i]) / p).round() * p);
        }
        let g = s.d1(x[0], x[1])?;
        let [a, b, way] = [&g.d1u, &g.d1v, &d.d1].map(|w| [w.x(), w.y(), w.z()]);
        let (aa, ab, bb) = (dot(a, a), dot(a, b), dot(b, b));
        let det = aa * bb - ab * ab;
        let rate = [bb * dot(a, way) - ab * dot(b, way), aa * dot(b, way) - ab * dot(a, way)].map(|r| r / det);
        Ok(rate.iter().all(|r| r.is_finite()).then_some([x, rate]))
    };
    let (from, to) = (c3.first_parameter(), c3.last_parameter());
    let middle = 0.5 * (from + to);
    let x = old.d0(middle)?;
    let Some(start) = at(middle, [x.x(), x.y()])? else { return Ok(None) };
    // Both ways from the middle, so that the angles follow each other.
    let mut halves = [Vec::new(), Vec::new()];
    for (half, end) in halves.iter_mut().zip([from, to]) {
        let mut open: Vec<f64> = vec![end, middle + 0.75 * (end - middle), middle + 0.5 * (end - middle), middle + 0.25 * (end - middle)];
        let mut last = (middle, start);
        half.push(last);
        while let Some(t) = open.pop() {
            occt_parallel::tick();
            if half.len() + open.len() > MOST_POINTS {
                return Ok(None);
            }
            let Some(next) = at(t, last.1[0])? else { return Ok(None) };
            let step = t - last.0;
            let mut good = (0..2).all(|i| period[i].is_none_or(|p| (next[0][i] - last.1[0][i]).abs() < 0.25 * p));
            for w in [0.25, 0.5, 0.75] {
                let x: [f64; 2] = std::array::from_fn(|i| {
                    let (a, b, r, s) = (last.1[0][i], next[0][i], step * last.1[1][i], step * next[1][i]);
                    a + w * (r + w * (3.0 * (b - a) - 2.0 * r - s + w * (r + s - 2.0 * (b - a))))
                });
                good = good && s.d0(x[0], x[1])?.distance(&c3.d0(last.0 + w * step)?) <= 0.1 * occt_gp::precision::confusion();
            }
            if good {
                last = (t, next);
                half.push(last);
            } else {
                open.extend([t, last.0 + 0.5 * step]);
            }
        }
    }
    let [before, after] = halves;
    let on: Vec<(f64, [[f64; 2]; 2])> = before.into_iter().rev().chain(after.into_iter().skip(1)).collect();
    let last = on.len() - 1;
    let (mut poles, mut knots, mut mults) = (Vec::with_capacity(2 * on.len()), Vec::new(), Vec::new());
    for (i, (t, [x, rate])) in on.iter().enumerate() {
        let beside = |other: f64| Pnt2d::new(x[0] + (other - t) / 3.0 * rate[0], x[1] + (other - t) / 3.0 * rate[1]);
        poles.extend((i > 0).then(|| beside(on[i - 1].0)));
        poles.extend((i == 0 || i == last).then(|| Pnt2d::new(x[0], x[1])));
        poles.extend((i < last).then(|| beside(on[i + 1].0)));
        knots.push(*t);
        mults.push(if i == 0 || i == last { 4 } else { 2 });
    }
    Ok(Some(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, knots, mults, 3, false)?))))
}

/// How far the curves on the surfaces are from the curve in space at most. None where there is nothing to look at.
pub(crate) fn off(c: &Curve3d, surfaces: [&HSurface; 2]) -> Result<Option<f64>> {
    let mut most = None;
    for t in samples(c) {
        let [a, b] = far_at(c, surfaces, t)?;
        most = Some(a.max(b).max(most.unwrap_or(0.0)));
    }
    Ok(most)
}
