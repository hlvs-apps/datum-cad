// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Nodes: where the surfaces touch and two crossing lines cross each other, as at the highest point of two equal rings.
//! Around a node both surfaces are together but for rounding, so each curve that was found ends anywhere within a hair of it,
//! or runs past it. Here all of them get their end in the node itself.

use occt_classify::pieces::vec3::{length, sub, times, V};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, GeomCurve};
use occt_intss::intpatch::intersection::two::{Fix, Two, Uv};

use super::contact::branches;
use super::fit::{curve_through, sine};
use crate::curve::Curve3d;
use crate::error::Result;

/// So near to a node (mm) the points of a line say nothing about its way: there it is straight.
pub(super) const NODE: f64 = 1e-3;
/// Only where the sine of the angle of the surfaces is less can a node be that near.
const FLAT: f64 = 1e-2;

/// A curve through points that is asked by its parameter. (Straight lines and conics go through their nodes exactly, and
/// stay what they are.)
struct Line<'a> {
    two: &'a Two<'a>,
    curve: &'a Curve3d,
    range: [f64; 2],
}

impl<'a> Line<'a> {
    fn new(two: &'a Two<'a>, curve: &'a Curve3d) -> Option<Line<'a>> {
        let c = curve.curve().filter(|c| matches!(&***c, Curve::BSpline(_)))?;
        (curve.first_curve2d().is_some() && curve.second_curve2d().is_some())
            .then(|| Line { two, curve, range: [c.first_parameter(), c.last_parameter()] })
    }

    fn place(&self, t: f64) -> Option<V> {
        self.curve.curve()?.d0(t).ok().map(|p| [p.x(), p.y(), p.z()])
    }

    fn on_both(&self, t: f64) -> Option<Uv> {
        let (a, b) = (self.curve.first_curve2d()?.d0(t).ok()?, self.curve.second_curve2d()?.d0(t).ok()?);
        Some([a.x(), a.y(), b.x(), b.y()])
    }

    /// The node beside the point at `t`, if there is one.
    fn node(&self, t: f64) -> Option<(Uv, V)> {
        let two = self.two;
        let x = self.on_both(t)?;
        let g = two.ders(&x)?;
        if sine(&g.d) > FLAT {
            return None;
        }
        let (y, p, gap) = two.touch(x)?;
        let is_inside = (0..4).all(|c| {
            let slack = 1e-9 * two.width(c);
            y[c] > two.lo[c] - slack && y[c] < two.hi[c] + slack
        });
        (gap < 0.01 * two.tol() && length(sub(p, g.p)) < NODE && is_inside).then_some((y, p))
    }

    /// Parameters all along the curve: `pieces` equal steps.
    fn steps(&self, [from, to]: [f64; 2]) -> impl Iterator<Item = f64> {
        let knots = self.curve.curve().map_or(0, |c| if let Curve::BSpline(b) = &**c { b.knots().len() } else { 0 });
        let pieces = knots.max(40);
        (0..=pieces).map(move |i| from + (to - from) * i as f64 / pieces as f64)
    }

    /// Where the curve is nearest to `p`, and how near.
    fn nearest(&self, p: V) -> Option<(f64, f64)> {
        let far = |t: f64| self.place(t).map(|q| length(sub(p, q)));
        let ts: Vec<f64> = self.steps(self.range).collect();
        let far_all: Vec<f64> = ts.iter().map(|t| far(*t)).collect::<Option<_>>()?;
        let i = (0..ts.len()).min_by(|a, b| far_all[*a].total_cmp(&far_all[*b]))?;
        // (No step is longer than twice what the nearest point is off, if the curve comes near at all.)
        let (mut low, mut high) = (ts[i.saturating_sub(1)], ts[(i + 1).min(ts.len() - 1)]);
        let chord = length(sub(self.place(low)?, self.place(high)?));
        if far_all[i] > chord + NODE {
            return None;
        }
        for _ in 0..60 {
            let (a, b) = (low + (high - low) / 3.0, high - (high - low) / 3.0);
            if far(a)? < far(b)? {
                high = b;
            } else {
                low = a;
            }
        }
        let t = [0.5 * (low + high), self.range[0], self.range[1]].into_iter().map(|t| Some((t, far(t)?))).collect::<Option<Vec<_>>>()?;
        t.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// The curve from `ends[0]` to `ends[1]` through the nodes that are there.
    fn between(&self, ends: [&(f64, Option<(Uv, V)>); 2]) -> Result<Option<Curve3d>> {
        let range = ends.map(|e| e.0);
        // Points beside a node are few enough; the farther the fewer.
        let speed = |t: f64| self.curve.curve().and_then(|c| c.d1(t).ok()).map(|d| d.d1.magnitude());
        let mut ts: Vec<f64> = self.steps(range).collect();
        for (k, sign) in [(0, 1.0), (1, -1.0)] {
            if let Some(speed) = speed(range[k]).filter(|s| ends[k].1.is_some() && *s > 0.0) {
                let first = (ts[1] - ts[0]).abs();
                ts.extend((1..20).map(|i| 1.5 * NODE * f64::powi(3.0, i - 1) / speed).take_while(|d| *d < 0.7 * first).map(|d| range[k] + sign * d));
            }
        }
        ts.sort_by(f64::total_cmp);
        let mut at: Vec<Uv> = Vec::with_capacity(ts.len());
        let last = ts.len() - 1;
        for (i, t) in ts.iter().enumerate() {
            let (Some(x), Some(p)) = (self.on_both(*t), self.place(*t)) else { return Ok(None) };
            let end = if i == 0 { ends[0] } else if i == last { ends[1] } else { &(0.0, None) };
            if let Some((node, _)) = end.1 {
                at.push(node);
                continue;
            }
            if ends.iter().any(|e| e.1.is_some_and(|(_, q)| length(sub(p, q)) < NODE)) {
                continue;
            }
            // (What ends elsewhere stays there.)
            let on = if i == 0 || i == last { Some(x) } else {
                let way = self.place(ts[i + 1]).zip(self.place(ts[i - 1])).map(|(a, b)| sub(a, b));
                way.and_then(|w| self.two.solve(x, &Fix::Ahead(p, times(w, 1.0 / length(w)), 0.0)))
            };
            let Some(on) = on.filter(|on| self.two.ders(on).is_some_and(|g| length(sub(g.p, p)) < NODE)) else { return Ok(None) };
            at.push(on);
        }
        let made = curve_through(self.two, &at, 0.5 * occt_gp::precision::confusion())?;
        let old = self.curve;
        Ok(made.map(|m| Curve3d::new(m.curve().cloned(), m.first_curve2d().cloned(), m.second_curve2d().cloned(), m.tolerance(), old.tangential_tolerance())))
    }
}

/// Every one of the curves ends in the nodes that it comes to.
pub(crate) fn to_nodes(two: &Two<'_>, curves: &mut Vec<Curve3d>) -> Result<()> {
    let mut nodes: Vec<V> = Vec::new();
    for line in curves.iter().filter_map(|c| Line::new(two, c)) {
        for (x, p) in line.range.into_iter().filter_map(|t| line.node(t)) {
            if nodes.iter().all(|q| length(sub(p, *q)) > two.tol()) && branches(two, two.tol(), &x).is_some() {
                nodes.push(p);
            }
        }
    }
    if nodes.is_empty() {
        return Ok(());
    }
    let mut out = Vec::with_capacity(curves.len());
    for c in curves.drain(..) {
        out.extend(match Line::new(two, &c) {
            Some(line) => parts(&line, &nodes)?.unwrap_or_else(|| vec![c]),
            None => vec![c],
        });
    }
    *curves = out;
    Ok(())
}

/// The parts of a curve between the nodes on it. None if it stays as it is.
fn parts(line: &Line<'_>, nodes: &[V]) -> Result<Option<Vec<Curve3d>>> {
    let [from, to] = line.range;
    let mut stops: Vec<(f64, Option<(Uv, V)>)> = Vec::new();
    for p in nodes {
        let near = line.nearest(*p).filter(|(_, far)| *far < NODE);
        // (A ring that begins there comes to it twice.)
        for t in near.into_iter().flat_map(|(t, _)| [from, to].into_iter().filter(|e| line.place(*e).is_some_and(|q| length(sub(q, *p)) < NODE)).chain([t])) {
            let step = 1e-3 * (to - from);
            if let Some(node) = line.node(t).filter(|_| stops.iter().all(|s| (s.0 - t).abs() > step)) {
                stops.push((t, Some(node)));
            }
        }
    }
    if stops.is_empty() {
        return Ok(None);
    }
    for t in [from, to] {
        if stops.iter().all(|s| (s.0 - t).abs() > 1e-3 * (to - from)) {
            stops.push((t, None));
        }
    }
    stops.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = Vec::new();
    for pair in stops.windows(2) {
        // A curve that only wanders about its node is none.
        let stays = |p: V| line.steps([pair[0].0, pair[1].0]).all(|t| line.place(t).is_some_and(|q| length(sub(p, q)) < 5.0 * NODE));
        if pair[0].1.zip(pair[1].1).is_some_and(|(a, b)| length(sub(a.1, b.1)) < NODE && stays(a.1)) {
            continue;
        }
        match line.between([&pair[0], &pair[1]])? {
            Some(c) => out.push(c),
            None => return Ok(None),
        }
    }
    Ok(Some(out))
}
