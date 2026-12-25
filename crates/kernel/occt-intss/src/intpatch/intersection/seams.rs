// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Two repairs of what OCCT 8.0.2 (and 7.9) loses when two faces cross. Neither is in OCCT: a deliberate departure.
//!
//! `close_seam_gaps`: a crossing line that runs over the seams of both surfaces close together. The walk stops at the
//! first seam it meets in either direction, so the long way round is walked and the short piece between the two seams
//! is not: the coarse mesh that gives the start points does not see it, and a line of two points is dropped. The loop
//! stays open, the faces are not cut, and the boolean builds its result from whole faces without an error (two rings
//! nearly stacked). Here every line that ends on a seam is looked at from the other side of the seam. Where no line
//! goes on there, it is walked on, to the end of another line or to the next border. A line that runs along a seam does
//! not end there.
//!
//! `near_parallel_starts`: two cylinders whose axes are nearly parallel. IntPatch_ImpImpIntersection's own method goes
//! round the first one in steps of its angle, and the line runs almost along the axis, within one step. Points of the
//! crossing are computed here: at a height of the one cylinder the other one is a circle, but for 1 - cos(tilt), and two
//! circles cross in no more than two points. Where OCCT's lines do not hold all of them, or go on beyond the ends of the
//! cylinders, the pair is walked along the line from them (IntPatch_PrmPrmIntersection).

use crate::adaptor::Surface;
use crate::intpatch::line::{Line, LineTrans};
use crate::intpatch::point::Point;
use crate::intpatch::wline::{WLType, WLine};
use crate::intsurf::{LineOn2S, PntOn2S, TypeTrans};
use crate::Result;
use occt_geom::SurfaceType;
use occt_gp::elslib::{cylinder_d1, parameters_cylinder};
use occt_gp::Pnt;
use occt_intana::{QuadQuadGeo, ResultType};
use std::f64::consts::TAU;

pub type V = [f64; 3];
/// u, v on the first surface, u, v on the second.
pub type Uv = [f64; 4];

fn xyz(p: &Pnt) -> V {
    [p.x(), p.y(), p.z()]
}
pub(super) fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(super) fn along(a: V, d: V, t: f64) -> V {
    [a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t]
}
pub(super) fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub(super) fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
pub(super) fn unit(a: V, least: f64) -> Option<V> {
    let n = norm(a);
    (n > least).then(|| [a[0] / n, a[1] / n, a[2] / n])
}

/// The two surfaces, the range of their four parameters, and which of them close on themselves.
pub struct Two<'a> {
    s1: &'a Surface,
    s2: &'a Surface,
    pub lo: Uv,
    pub hi: Uv,
    pub closed: [bool; 4],
    /// No step of a walk changes a parameter by more.
    pub(super) step: Uv,
    pub(super) tol: f64,
}

/// The end of a line: where it is, and which way the line goes there.
#[derive(Clone, Copy)]
struct End {
    at: Uv,
    p: V,
    out: V,
}

/// Point on either surface and the four derivatives.
pub struct Ders {
    pub p: V,
    pub q: V,
    pub d: [V; 4],
}

/// What a point on both surfaces has to fulfil besides.
pub enum Fix {
    /// One parameter has this value.
    Param(usize, f64),
    /// It lies this far from the point along the direction.
    Ahead(V, V, f64),
}

impl<'a> Two<'a> {
    pub fn new(s1: &'a Surface, s2: &'a Surface, tol: f64) -> Result<Two<'a>> {
        let lo = [s1.first_u_parameter(), s1.first_v_parameter(), s2.first_u_parameter(), s2.first_v_parameter()];
        let hi = [s1.last_u_parameter(), s1.last_v_parameter(), s2.last_u_parameter(), s2.last_v_parameter()];
        let closed = [s1.is_u_closed()?, s1.is_v_closed()?, s2.is_u_closed()?, s2.is_v_closed()?];
        let step = std::array::from_fn(|i| (hi[i] - lo[i]) / 200.0);
        Ok(Two { s1, s2, lo, hi, closed, step, tol })
    }

    /// The longest step of a walk, for each parameter.
    pub fn step(&self) -> Uv {
        self.step
    }

    pub fn width(&self, i: usize) -> f64 {
        self.hi[i] - self.lo[i]
    }

    pub fn ders(&self, x: &Uv) -> Option<Ders> {
        let (a, b) = (self.s1.d1(x[0], x[1]).ok()?, self.s2.d1(x[2], x[3]).ok()?);
        let v = |d: &occt_gp::Vec3| [d.x(), d.y(), d.z()];
        Some(Ders { p: xyz(&a.p), q: xyz(&b.p), d: [v(&a.d1u), v(&a.d1v), v(&b.d1u), v(&b.d1v)] })
    }

    /// Moves `x` to a point of both surfaces that fulfils `fix` (Newton). None where it does not get there.
    pub fn solve(&self, mut x: Uv, fix: &Fix) -> Option<Uv> {
        for _ in 0..30 {
            let g = self.ders(&x)?;
            let mut m = [[0.0; 5]; 4];
            for r in 0..3 {
                for c in 0..4 {
                    m[r][c] = if c < 2 { g.d[c][r] } else { -g.d[c][r] };
                }
                m[r][4] = g.q[r] - g.p[r];
            }
            match *fix {
                Fix::Param(k, value) => {
                    m[3][k] = 1.0;
                    m[3][4] = value - x[k];
                }
                Fix::Ahead(from, dir, far) => {
                    m[3][0] = dot(g.d[0], dir);
                    m[3][1] = dot(g.d[1], dir);
                    m[3][4] = far - dot(sub(g.p, from), dir);
                }
            }
            let mut most = 0.0f64;
            for (c, s) in gauss(m)?.into_iter().enumerate() {
                if !s.is_finite() || s.abs() > 0.2 * self.width(c) {
                    return None;
                }
                x[c] += s;
                most = most.max(s.abs());
            }
            if most < 1e-12 {
                break;
            }
        }
        let g = self.ders(&x)?;
        (norm(sub(g.p, g.q)) < 0.1 * self.tol).then_some(x)
    }

    /// The point at `x` and the direction of the line there, the way `like` points. None where the surfaces touch.
    fn tangent(&self, x: &Uv, like: V) -> Option<(V, V)> {
        let g = self.ders(x)?;
        let t = unit(cross(unit(cross(g.d[0], g.d[1]), 1e-12)?, unit(cross(g.d[2], g.d[3]), 1e-12)?), 1e-6)?;
        Some((g.p, if dot(t, like) < 0.0 { [-t[0], -t[1], -t[2]] } else { t }))
    }

    /// The end `x` of a line from the other side of the seams it lies on. None where it lies on none, or where the line,
    /// which has the point `next` before, runs along the seam.
    pub fn over_seam(&self, x: &Uv, next: &Uv) -> Option<Uv> {
        let (mut o, mut any) = (*x, false);
        for i in (0..4).filter(|&i| self.closed[i]) {
            let e = 1e-7 * self.width(i);
            let along = (next[i] - x[i]).abs() < e;
            if (x[i] - self.lo[i]).abs() < e {
                o[i] = self.hi[i];
                any |= !along;
            } else if (x[i] - self.hi[i]).abs() < e {
                o[i] = self.lo[i];
                any |= !along;
            }
        }
        any.then_some(o)
    }

    pub fn same(&self, a: &Uv, b: &Uv) -> bool {
        (0..4).all(|i| (a[i] - b[i]).abs() <= 1e-6 * self.width(i))
    }

    /// The ends of all lines, and those of them beyond whose seam no line goes on, seen from the other side of the seam.
    fn ends(&self, lines: &[Line]) -> (Vec<End>, Vec<End>) {
        let (mut all, mut over) = (Vec::new(), Vec::new());
        for l in lines {
            let Ok(n) = l.nb_pnts() else { continue };
            if !l.is_point_line() || n < 2 {
                continue;
            }
            for (at, next) in [(1, 2), (n, n - 1)] {
                let (Ok(a), Ok(b)) = (l.point(at), l.point(next)) else { continue };
                let uv = |p: &PntOn2S| <Uv>::from(p.parameters());
                let p = xyz(a.value());
                over.push(self.over_seam(&uv(a), &uv(b)));
                all.push(End { at: uv(a), p, out: sub(p, xyz(b.value())) });
            }
        }
        let goes_on = |i: usize, at: &Uv| all.iter().enumerate().any(|(k, f)| k != i && self.same(&f.at, at));
        let is_open = |(i, at): (usize, Option<Uv>)| at.filter(|at| !goes_on(i, at)).map(|at| End { at, ..all[i] });
        let open = over.into_iter().enumerate().filter_map(is_open).collect();
        (all, open)
    }

    /// The line on from `e`, to one of the `ends` of others or to a border. None where it gets nowhere.
    fn walk(&self, e: &End, ends: &[End]) -> Option<Vec<Uv>> {
        let mut x = e.at;
        let (mut p, mut t) = self.tangent(&x, e.out)?;
        if norm(sub(p, e.p)) > 10.0 * self.tol {
            return None;
        }
        let mut out = vec![x];
        for _ in 0..4000 {
            let g = self.ders(&x)?;
            // How fast each parameter changes along the line, and so the longest step.
            let mut rate = [0.0; 4];
            for s in [0, 2] {
                let (a, b) = (g.d[s], g.d[s + 1]);
                let (aa, bb, ab) = (dot(a, a), dot(b, b), dot(a, b));
                let det = aa * bb - ab * ab;
                if det <= 0.0 {
                    return None;
                }
                rate[s] = (dot(t, a) * bb - dot(t, b) * ab) / det;
                rate[s + 1] = (dot(t, b) * aa - dot(t, a) * ab) / det;
            }
            let h = (0..4).filter(|&i| rate[i].abs() > 1e-15).map(|i| self.step[i] / rate[i].abs()).fold(1e100, f64::min);
            // The nearest border ahead, and the nearest end ahead. Lines may run side by side where the surfaces nearly touch.
            let (mut stop, mut border) = (1e100, 0);
            for i in 0..4 {
                let room = if rate[i] > 0.0 {
                    (self.hi[i] - x[i]) / rate[i]
                } else if rate[i] < 0.0 {
                    (self.lo[i] - x[i]) / rate[i]
                } else {
                    1e100
                };
                if room >= 0.0 && room < stop {
                    (stop, border) = (room, i);
                }
            }
            let mut goal: Option<(f64, &End)> = None;
            for f in ends {
                let to = sub(f.p, p);
                let a = dot(to, t);
                let aside = norm(along(to, t, -a));
                if a > self.tol && a < 2.5 * h && aside < 0.2 * a + self.tol && goal.is_none_or(|(near, _)| a < near) {
                    let by = |i: usize| (f.at[i] - x[i] - rate[i] * a).abs() < 0.5 * (rate[i] * a).abs() + 0.2 * self.step[i] + 1e-7;
                    if (0..4).all(by) {
                        goal = Some((a, f));
                    }
                }
            }
            const LAST: usize = 4; // so many pieces make the way to where it ends: a line of two points is no line
            if let Some((near, f)) = goal {
                for i in 1..LAST {
                    let w = i as f64 / LAST as f64;
                    let guess = std::array::from_fn(|c| x[c] + (f.at[c] - x[c]) * w);
                    out.push(self.solve(guess, &Fix::Ahead(p, t, near * w))?);
                }
                out.push(f.at);
                return Some(out);
            }
            if stop < 1.2 * h {
                let at = if rate[border] > 0.0 { self.hi[border] } else { self.lo[border] };
                let pieces = if out.len() < 3 { LAST } else { 1 };
                for i in 1..=pieces {
                    let w = i as f64 / pieces as f64;
                    let guess = std::array::from_fn(|c| x[c] + rate[c] * stop * w);
                    let value = if i == pieces { at } else { x[border] + (at - x[border]) * w };
                    let mut q = self.solve(guess, &Fix::Param(border, value))?;
                    q[border] = value;
                    if (0..4).any(|c| q[c] < self.lo[c] - 1e-9 || q[c] > self.hi[c] + 1e-9) {
                        return None;
                    }
                    out.push(std::array::from_fn(|c| q[c].clamp(self.lo[c], self.hi[c])));
                }
                return (norm(sub(p, e.p)) + stop > self.tol).then_some(out);
            }
            let q = self.solve(std::array::from_fn(|c| x[c] + rate[c] * h), &Fix::Ahead(p, t, h))?;
            if (0..4).any(|c| q[c] < self.lo[c] || q[c] > self.hi[c]) {
                return None;
            }
            (p, t) = self.tangent(&q, t)?;
            out.push(q);
            x = q;
        }
        None
    }

    fn line(&self, at: &[Uv]) -> Option<WLine> {
        let mut l = LineOn2S::new();
        for x in at {
            let mut p = PntOn2S::new();
            p.set_value(&self.s1.value(x[0], x[1]).ok()?, x[0], x[1], x[2], x[3]);
            l.add(&p);
        }
        let mid = at.len() / 2;
        let g = self.ders(&at[mid])?;
        let way = sub(xyz(l.value(mid as i32 + 1).value()), xyz(l.value(mid as i32).value()));
        let trans = if dot(way, cross(cross(g.d[2], g.d[3]), cross(g.d[0], g.d[1]))) >= 0.0 {
            LineTrans::Trans(TypeTrans::Out, TypeTrans::In)
        } else {
            LineTrans::Trans(TypeTrans::In, TypeTrans::Out)
        };
        let ends = [(1, at[0]), (at.len() as i32, at[at.len() - 1])];
        let places = ends.map(|(i, _)| *l.value(i).value());
        let mut w = WLine::new(l, false, trans);
        w.set_creating_way_info(WLType::PrmPrm);
        for ((i, x), p) in ends.into_iter().zip(places) {
            let mut v = Point::new();
            v.set_value_tol(&p, self.tol, false);
            v.set_parameters(x[0], x[1], x[2], x[3]);
            v.set_parameter(f64::from(i));
            w.add_vertex(&v, false);
        }
        w.enable_purging(false);
        Some(w)
    }
}

pub(super) fn gauss(mut m: [[f64; 5]; 4]) -> Option<Uv> {
    for c in 0..4 {
        let b = (c..4).max_by(|&i, &k| m[i][c].abs().total_cmp(&m[k][c].abs()))?;
        if m[b][c].abs() < 1e-12 {
            return None;
        }
        m.swap(b, c);
        let pivot = m[c];
        for (r, row) in m.iter_mut().enumerate() {
            if r != c {
                let f = row[c] / pivot[c];
                for q in c..5 {
                    row[q] -= f * pivot[q];
                }
            }
        }
    }
    Some(std::array::from_fn(|c| m[c][4] / m[c][c]))
}

/// Adds the pieces that are missing between two seams to `lines`. How many it was.
pub(super) fn close_seam_gaps(s1: &Surface, s2: &Surface, tol: f64, lines: &mut Vec<Line>) -> Result<usize> {
    let two = Two::new(s1, s2, tol)?;
    let mut added = 0;
    if !two.closed.contains(&true) {
        return Ok(0);
    }
    for _ in 0..40 {
        let (mut ends, open) = two.ends(lines);
        ends.extend_from_slice(&open);
        let Some(w) = open.iter().find_map(|e| two.walk(e, &ends).and_then(|at| two.line(&at))) else { break };
        lines.push(Line::W(w));
        added += 1;
    }
    Ok(added)
}

/// How many of the points lie on none of the lines of two cylinders. All of them are missed when one of the lines is
/// broken: it goes on beyond the end of a cylinder, where nothing cuts it later, its points are not where their parameters
/// are, or they are not neighbours on the crossing, which passes beside the middle between them.
pub(super) fn nb_missed(lines: &[Line], points: &[PntOn2S], s1: &Surface, s2: &Surface, tol: f64) -> Result<usize> {
    if points.is_empty() {
        return Ok(0);
    }
    let two = Two::new(s1, s2, tol)?;
    // How far the crossing may be from a straight piece.
    let bend = |a: V, b: V| (0.01 * norm(sub(b, a))).max(10.0 * tol);
    let beyond = |v: f64, s: &Surface| v < s.first_v_parameter() - 10.0 * tol || v > s.last_v_parameter() + 10.0 * tol;
    let mut pieces: Vec<(V, V)> = Vec::new();
    for l in lines.iter().filter(|l| l.is_point_line()) {
        let points_of = (1..=l.nb_pnts()?).map(|i| l.point(i)).collect::<Result<Vec<_>>>()?;
        for p in &points_of {
            let (u1, v1, u2, v2) = p.parameters();
            let aside = |q: Pnt| norm(sub(xyz(&q), xyz(p.value()))) > 10.0 * tol;
            if beyond(v1, s1) || beyond(v2, s2) || aside(s1.value(u1, v1)?) || aside(s2.value(u2, v2)?) {
                return Ok(points.len());
            }
        }
        for w in points_of.windows(2) {
            let (a, b) = (xyz(w[0].value()), xyz(w[1].value()));
            let (x, y) = (Uv::from(w[0].parameters()), Uv::from(w[1].parameters()));
            let Some(ahead) = unit(sub(b, a), 10.0 * tol) else { continue };
            let half = 0.5 * norm(sub(b, a));
            let on = two.solve(std::array::from_fn(|c| 0.5 * (x[c] + y[c])), &Fix::Ahead(a, ahead, half));
            let on = on.and_then(|x| two.ders(&x)).map(|g| norm(sub(g.p, along(a, ahead, half))));
            if on.is_none_or(|off| off > bend(a, b)) {
                return Ok(points.len());
            }
            pieces.push((a, b));
        }
    }
    let beside = |p: V, &(a, b): &(V, V)| {
        let ab = sub(b, a);
        let w = if dot(ab, ab) > 0.0 { (dot(sub(p, a), ab) / dot(ab, ab)).clamp(0.0, 1.0) } else { 0.0 };
        norm(sub(p, along(a, ab, w))) <= bend(a, b)
    };
    Ok(points.iter().filter(|p| !pieces.iter().any(|x| beside(xyz(p.value()), x))).count())
}

/// Points of the crossing of two cylinders that are nearly, not quite parallel. None for other surfaces.
pub(super) fn near_parallel_starts(s1: &Surface, s2: &Surface, tol: f64) -> Result<Vec<PntOn2S>> {
    let mut starts = Vec::new();
    if s1.get_type()? != SurfaceType::Cylinder || s2.get_type()? != SurfaceType::Cylinder {
        return Ok(starts);
    }
    let (a, b) = (s1.cylinder()?, s2.cylinder()?);
    let dir = |c: &occt_gp::Cylinder| {
        let d = c.axis().direction();
        [d.x(), d.y(), d.z()]
    };
    let tilt = norm(cross(dir(&a), dir(&b)));
    let long = (s1.last_v_parameter() - s1.first_v_parameter()).max(s2.last_v_parameter() - s2.first_v_parameter());
    // Exactly parallel, to what the ends are off by: straight lines, which the kernel finds.
    if tilt > 0.02 || !long.is_finite() || long >= 1e6 || tilt * long < tol {
        return Ok(starts);
    }
    // Equal cylinders whose axes meet cross in two ellipses, which IntPatch_ImpImpIntersection knows.
    let known = QuadQuadGeo::cylinder_cylinder(&a, &b, tol);
    if known.is_done() && known.type_inter()? != ResultType::NoGeometricSolution {
        return Ok(starts);
    }
    const HEIGHTS: usize = 9;
    for first in [true, false] {
        let (f, g, c, o) = if first { (s1, s2, &a, &b) } else { (s2, s1, &b, &a) };
        let (z, w, r, big) = (dir(c), dir(o), c.radius(), o.radius());
        let (v0, v1) = (f.first_v_parameter(), f.last_v_parameter());
        for i in 0..HEIGHTS {
            let v = match i {
                0 => v0,
                _ if i == HEIGHTS - 1 => v1,
                _ => v0 + (v1 - v0) * (i as f64 + 0.13) / HEIGHTS as f64,
            };
            // Where the other axis goes through the plane at that height.
            let mid = along(xyz(c.location()), z, v);
            let foot = xyz(o.location());
            let m = sub(along(foot, w, dot(sub(mid, foot), z) / dot(w, z)), mid);
            let e = norm(m);
            if e < 1e-9 || e > r + big || e < (r - big).abs() {
                continue;
            }
            let x = (e * e + r * r - big * big) / (2.0 * e);
            let y = (r * r - x * x).max(0.0).sqrt();
            let ex = [m[0] / e, m[1] / e, m[2] / e];
            let ey = cross(z, ex);
            for side in [-1.0, 1.0] {
                let p = along(along(mid, ex, x), ey, side * y);
                let (mut u, _) = parameters_cylinder(c, &Pnt::new(p[0], p[1], p[2]));
                // Turned about its own axis until it is as far from the other one as that is thick.
                let off = |u: f64| {
                    let (p, du, _) = cylinder_d1(u, v, c.position(), r);
                    let d = sub(xyz(&p), foot);
                    let rad = along(d, w, -dot(d, w));
                    (p, norm(rad) - big, dot(rad, [du.x(), du.y(), du.z()]) / norm(rad))
                };
                for _ in 0..20 {
                    let (_, miss, slope) = off(u);
                    if slope.abs() < 1e-12 {
                        break;
                    }
                    let k = (miss / slope).clamp(-0.05, 0.05);
                    u -= k;
                    if k.abs() < 1e-14 {
                        break;
                    }
                }
                let (p, miss, _) = off(u);
                if miss.abs() > 0.1 * tol {
                    continue;
                }
                let (u2, q2) = parameters_cylinder(o, &p);
                let (Some(u), Some(u2)) = (within(u, f), within(u2, g)) else { continue };
                if q2 < g.first_v_parameter() || q2 > g.last_v_parameter() {
                    continue;
                }
                let mut s = PntOn2S::new();
                if first {
                    s.set_value(&p, u, v, u2, q2);
                } else {
                    s.set_value(&p, u2, q2, u, v);
                }
                starts.push(s);
            }
        }
    }
    Ok(starts)
}

/// The angle in the range of the surface, if it has one there.
fn within(u: f64, s: &Surface) -> Option<f64> {
    let (lo, hi) = (s.first_u_parameter() - 1e-12, s.last_u_parameter() + 1e-12);
    let u = lo + (u - lo).rem_euclid(TAU);
    (u <= hi).then_some(u)
}
