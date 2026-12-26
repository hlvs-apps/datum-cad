// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Follows a crossing line of two surfaces from a point of it to both of its ends. Not in OCCT: its walks
//! (IntWalk_PWalking, IntWalk_IWalking) are for the lines whose start points it finds itself. This one takes any two
//! surfaces, goes in steps as short as the line is bent, and says how the line ends.

use super::two::{Ders, Fix, Two, Uv, V};
use super::two::{along, cross, dot, norm, sub, unit};

/// Where a line ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// At the border of the range of a parameter.
    Border,
    /// Where it began.
    Closed,
    /// Where the surfaces touch: another line may go through that point.
    Touch,
    /// It could not be followed further.
    Lost,
}

/// A line, and what is at its two ends.
pub struct Traced {
    pub at: Vec<Uv>,
    pub ends: [End; 2],
}

const MOST_STEPS: usize = 20_000;
/// The line turns by no more than this within a step.
const TURN: f64 = 0.12;

/// A point of the line and which way it goes there. `sign` tells the two sides of a point where the surfaces touch.
#[derive(Clone, Copy)]
struct Stand {
    x: Uv,
    p: V,
    t: V,
    sign: f64,
}

impl<'a> Two<'a> {
    fn stand(&self, x: Uv, like: Option<V>) -> Option<Stand> {
        let g = self.ders(&x)?;
        let raw = unit(cross(unit(cross(g.d[0], g.d[1]), 1e-14)?, unit(cross(g.d[2], g.d[3]), 1e-14)?), 1e-9)?;
        let sign = if like.is_some_and(|l| dot(l, raw) < 0.0) { -1.0 } else { 1.0 };
        Some(Stand { x, p: g.p, t: raw.map(|c| c * sign), sign })
    }

    /// The line through `x`, which lies on both surfaces, with `x` at its start if it is closed.
    pub fn trace(&self, x: &Uv) -> Option<Traced> {
        let start = self.stand(*x, None)?;
        let (mut back, end) = self.one_way(Stand { t: start.t.map(|c| -c), sign: -1.0, ..start });
        if end == End::Closed {
            return Some(Traced { at: back, ends: [end; 2] });
        }
        let (on, last) = self.one_way(start);
        back.reverse();
        back.extend_from_slice(&on[1..]);
        Some(Traced { at: self.without_doubles(back), ends: [end, last] })
    }

    /// A walk that begins a hair beside a border has a point there and one on the border. The way from the one to the other
    /// is nothing but rounding, and a curve through both would turn back.
    fn without_doubles(&self, at: Vec<Uv>) -> Vec<Uv> {
        let last = at.len() - 1;
        let mut out: Vec<Uv> = Vec::with_capacity(at.len());
        for (i, x) in at.iter().enumerate() {
            let is_double = |y: &Uv| match (self.ders(x), self.ders(y)) {
                (Some(a), Some(b)) => self.same(x, y) && norm(sub(a.p, b.p)) < 0.01 * self.tol,
                _ => false,
            };
            if out.last().is_some_and(is_double) {
                if i < last || out.len() < 2 {
                    continue;
                }
                out.pop();
            }
            out.push(*x);
        }
        out
    }

    /// The line on from `x`, about where one ends that comes from `beside`. None where the surfaces touch.
    pub fn follow(&self, x: &Uv, beside: &Uv) -> Option<(Vec<Uv>, End)> {
        let (p, q) = (self.ders(x)?.p, self.ders(beside)?.p);
        let out = unit(sub(p, q), 1e-12)?;
        let on = self.solve(*x, &Fix::Ahead(p, out, 0.0))?;
        let (at, end) = self.one_way(self.stand(on, Some(out))?);
        Some((self.without_doubles(at), end))
    }

    /// How fast each parameter changes along `t`.
    pub fn rates(g: &Ders, t: V) -> Option<Uv> {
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
        Some(rate)
    }

    fn one_way(&self, from: Stand) -> (Vec<Uv>, End) {
        let mut out = vec![from.x];
        let mut now = from;
        let mut wish = f64::INFINITY;
        while out.len() < MOST_STEPS {
            occt_parallel::tick();
            let Some(rate) = self.ders(&now.x).and_then(|g| Self::rates(&g, now.t)) else { return (out, End::Lost) };
            let widest = (0..4).filter(|&i| rate[i].abs() > 1e-15).map(|i| self.step[i] / rate[i].abs()).fold(1e100, f64::min);
            let mut h = widest.min(wish);
            // (Beside a pole an angle turns within less than the tolerance.)
            let short = (0.5 * self.tol).min(0.1 * widest);
            let next = loop {
                occt_parallel::tick();
                if h < short {
                    break None;
                }
                match self.step_on(&now, &rate, h) {
                    Some(next) => break Some(next),
                    None => h *= 0.5,
                }
            };
            let Some(next) = next else {
                if let Some(end) = self.end_at_fold(&now, &rate) {
                    out.push(end);
                    return (out, End::Border);
                }
                return self.end_at_touch(out, &now, 100.0 * self.tol);
            };
            // Back at the start: it lies between here and the next point.
            let to = sub(from.p, now.p);
            let ahead = dot(to, now.t);
            let near = |i: usize| (from.x[i] - now.x[i] - rate[i] * ahead).abs() <= 0.5 * self.step[i];
            if out.len() > 2 && ahead > 0.0 && ahead <= h * 1.000001 && dot(now.t, from.t) > 0.5 && (0..4).all(near) {
                let aside = norm(along(to, now.t, -ahead));
                if aside < 0.2 * ahead + self.tol {
                    out.push(from.x);
                    return (out, End::Closed);
                }
            }
            // The first border on the way.
            let over = |x: &Uv| (0..4).any(|i| x[i] < self.lo[i] || x[i] > self.hi[i]);
            if over(&next.x) {
                if let Some(end) = self.at_border(&now, &next) {
                    out.extend(end);
                    return (out, End::Border);
                }
                // It may pass a hair beside the pole of a ball, which a long step jumps over.
                if h > 2.0 * short {
                    wish = 0.5 * h;
                    continue;
                }
                return self.end_at_touch(out, &now, 2.0 * norm(sub(next.p, now.p)));
            }
            // It may go over a border and come back within the step.
            if h > 2.0 * short && self.peeks_out(&now, &rate, &next, h) {
                wish = 0.5 * h;
                continue;
            }
            if next.sign != now.sign {
                // The step went to the other side of a place where the surfaces touch. If they do so but for a hair, two lines
                // pass each other there, a thousand hairs apart: this one turns off, which shorter steps see.
                let touches = self.touch(now.x).is_some_and(|(_, _, gap)| gap < 0.01 * self.tol);
                if !touches && h > 2.0 * short {
                    wish = 0.5 * h;
                    continue;
                }
                return self.end_at_touch(out, &now, 2.0 * h);
            }
            wish = if dot(now.t, next.t) > (0.4 * TURN).cos() { 1.7 * h } else { h };
            out.push(next.x);
            now = next;
        }
        (out, End::Lost)
    }

    /// Whether a parameter that turns back between two points is beyond its range there by more than the tolerance.
    fn peeks_out(&self, now: &Stand, rate: &Uv, next: &Stand, h: f64) -> bool {
        let (Some(g), Some(d)) = (self.ders(&next.x).and_then(|g| Self::rates(&g, next.t)), self.ders(&now.x)) else { return false };
        (0..4).any(|i| {
            if rate[i] * g[i] >= 0.0 {
                return false;
            }
            // The parabola with these two slopes.
            let most = now.x[i] + 0.5 * rate[i] * h * rate[i] / (rate[i] - g[i]);
            let beyond = (most - self.hi[i]).max(self.lo[i] - most);
            beyond * norm(d.d[i]) > self.tol
        })
    }

    fn step_on(&self, now: &Stand, rate: &Uv, h: f64) -> Option<Stand> {
        let x = self.solve(std::array::from_fn(|c| now.x[c] + rate[c] * h), &Fix::Ahead(now.p, now.t, h))?;
        let next = self.stand(x, Some(now.t))?;
        let way = sub(next.p, now.p);
        let aside = norm(along(way, now.t, -h));
        // Its parameters go about as fast as the line says: elsewhere another line runs beside this one.
        let steady = (0..4).all(|i| (x[i] - now.x[i] - rate[i] * h).abs() <= 0.3 * (rate[i] * h).abs() + 0.2 * self.step[i]);
        (steady && aside < TURN * h && dot(now.t, next.t) > TURN.cos()).then_some(next)
    }

    /// The last points of a line that goes over a border between these two.
    fn at_border(&self, now: &Stand, next: &Stand) -> Option<Vec<Uv>> {
        // The part of the step up to each border that is crossed, the nearest first.
        let mut cuts: Vec<(f64, usize, f64)> = Vec::new();
        for i in 0..4 {
            for (value, beyond) in [(self.lo[i], next.x[i] < self.lo[i]), (self.hi[i], next.x[i] > self.hi[i])] {
                if beyond {
                    let way = next.x[i] - now.x[i];
                    cuts.push((if way == 0.0 { 0.0 } else { ((value - now.x[i]) / way).clamp(0.0, 1.0) }, i, value));
                }
            }
        }
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        for &(part, i, value) in &cuts {
            let guess: Uv = std::array::from_fn(|c| now.x[c] + (next.x[c] - now.x[c]) * part);
            let on = self.solve(guess, &Fix::Param(i, value)).or_else(|| self.at_pole(guess, i, value));
            let Some(mut x) = on else { continue };
            x[i] = value;
            let slack = |c: usize| 1e-9 * self.width(c);
            if (0..4).any(|c| x[c] < self.lo[c] - slack(c) || x[c] > self.hi[c] + slack(c)) {
                continue;
            }
            let x = std::array::from_fn(|c| x[c].clamp(self.lo[c], self.hi[c]));
            // (A line of two points is no line.)
            let Some(g) = self.ders(&x) else { continue };
            let far = norm(sub(g.p, now.p));
            let mut out = Vec::new();
            if far > 4.0 * self.tol {
                out.extend(self.solve(std::array::from_fn(|c| 0.5 * (now.x[c] + x[c])), &Fix::Ahead(now.p, now.t, 0.5 * far)));
            }
            if far > 0.0 {
                out.push(x);
            }
            return Some(out);
        }
        None
    }

    /// Where the line goes through the pole of a surface, at which the parameter `i` has this value and the other one may
    /// be any: it stays what it is in `x`.
    fn at_pole(&self, mut x: Uv, i: usize, value: f64) -> Option<Uv> {
        x[i] = value;
        let (free, other) = (i ^ 1, if i < 2 { 2 } else { 0 });
        let g = self.ders(&x)?;
        if norm(g.d[free]) * self.width(free) > self.tol {
            return None;
        }
        let pole = if i < 2 { g.p } else { g.q };
        for _ in 0..20 {
            let g = self.ders(&x)?;
            let (a, b, at) = (g.d[other], g.d[other + 1], if other == 0 { g.p } else { g.q });
            let miss = sub(pole, at);
            let (aa, bb, ab) = (dot(a, a), dot(b, b), dot(a, b));
            let det = aa * bb - ab * ab;
            let step = [(dot(miss, a) * bb - dot(miss, b) * ab) / det, (dot(miss, b) * aa - dot(miss, a) * ab) / det];
            for k in 0..2 {
                if !step[k].is_finite() || step[k].abs() > 0.1 * self.width(other + k) {
                    return None;
                }
                x[other + k] += step[k];
            }
        }
        let g = self.ders(&x)?;
        (norm(sub(g.p, g.q)) < self.tol).then_some(x)
    }

    /// The end on a border that is no farther than the tolerance. Where a surface folds along its border, a parameter runs
    /// there ever faster, and no step gets there.
    fn end_at_fold(&self, now: &Stand, rate: &Uv) -> Option<Uv> {
        (0..4).filter(|&i| rate[i] != 0.0).find_map(|i| {
            let x = self.solve(now.x, &Fix::Param(i, if rate[i] > 0.0 { self.hi[i] } else { self.lo[i] }))?;
            (norm(sub(self.ders(&x)?.p, now.p)) < self.tol).then_some(x)
        })
    }

    /// The point where the surfaces touch, no farther than `reach` from here.
    fn end_at_touch(&self, mut out: Vec<Uv>, now: &Stand, reach: f64) -> (Vec<Uv>, End) {
        let Some((x, p, gap)) = self.touch(now.x) else { return (out, End::Lost) };
        if gap > 20.0 * self.tol || norm(sub(p, now.p)) > reach.max(100.0 * self.tol) {
            return (out, End::Lost);
        }
        let slack = |c: usize| 1e-5 * self.width(c);
        if (0..4).any(|c| x[c] < self.lo[c] - slack(c) || x[c] > self.hi[c] + slack(c)) {
            return (out, End::Lost);
        }
        out.push(std::array::from_fn(|c| x[c].clamp(self.lo[c], self.hi[c])));
        (out, End::Touch)
    }

    /// The nearest place where the surfaces are side by side: their distance along the normal goes neither up nor down there.
    /// The parameters, the point and how far apart they are.
    pub fn touch(&self, mut x: Uv) -> Option<(Uv, V, f64)> {
        let miss = |x: &Uv| -> Option<Uv> {
            let g = self.ders(x)?;
            let (a, b) = (unit(g.d[2], 1e-300)?, unit(g.d[3], 1e-300)?);
            let n = unit(cross(g.d[0], g.d[1]), 1e-300)?;
            let to = sub(g.p, g.q);
            Some([dot(to, a), dot(to, b), dot(n, a), dot(n, b)])
        };
        for _ in 0..25 {
            let f = miss(&x)?;
            let mut m = [[0.0; 5]; 4];
            for c in 0..4 {
                let e = 1e-6 * self.width(c);
                let (mut lo, mut hi) = (x, x);
                (lo[c], hi[c]) = (x[c] - e, x[c] + e);
                let (l, r) = (miss(&lo)?, miss(&hi)?);
                for k in 0..4 {
                    m[k][c] = (r[k] - l[k]) / (2.0 * e);
                }
            }
            for k in 0..4 {
                m[k][4] = -f[k];
            }
            let s = super::two::gauss(m)?;
            let mut most = 0.0f64;
            for c in 0..4 {
                if !s[c].is_finite() || s[c].abs() > 0.2 * self.width(c) {
                    return None;
                }
                x[c] += s[c];
                most = most.max(s[c].abs() / self.width(c));
            }
            if most < 1e-13 {
                break;
            }
        }
        let g = self.ders(&x)?;
        Some((x, g.p, norm(sub(g.p, g.q))))
    }
}
