// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What two pieces of two surfaces can have in common: nothing, a contact, or one stretch of a crossing line.

use occt_classify::pieces::vec3::{along, cross, dot, length, sub, times, V};
use occt_classify::pieces::{Node, Piece};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Verdict {
    /// No point of the one lies on the other.
    Apart,
    /// One of them stays on one side of the other, but for the tolerance: they touch, or lie in one place.
    Contact,
    /// They cross in one line at most, which begins and ends at the borders of the pieces.
    Single(Option<Cut>),
    /// Not known: cut the pieces.
    Open(Option<Cut>),
}

/// Which cut says the most, if that can be told: whether of the first piece, and across which parameter.
pub(super) type Cut = (bool, usize);

/// How far the second derivatives of a piece are off those of its middle: for the piece, and for its first derivatives.
struct Rest {
    all: f64,
    slope: [f64; 2],
}

impl Rest {
    fn of(piece: &Piece) -> Rest {
        let [uu, uv, vv] = piece.bend.change;
        Rest { all: 0.5 * uu + uv + 0.5 * vv, slope: [uu + uv, uv + vv] }
    }
}

/// The normal of the middle, and the sine of the widest angle to it that the normal of any point has. None if that says
/// nothing.
fn normals(node: &Node, piece: &Piece) -> Option<(V, f64)> {
    let [a, b, _] = node.axes;
    let n = cross(a, b);
    let size = length(n);
    let [ta, tb] = [piece.bend.turn(0), piece.bend.turn(1)];
    let off = length(a) * tb + length(b) * ta + ta * tb;
    (off < size).then(|| (times(n, 1.0 / size), off / size))
}

/// Whether a plane square to `d` lies between the two nodes.
fn plane_between(a: &Node, b: &Node, d: V) -> bool {
    let size = length(d);
    if size < 1e-300 {
        return false;
    }
    let wide = |n: &Node| n.axes[..n.count].iter().map(|x| dot(*x, d).abs()).sum::<f64>() + n.off * size;
    dot(sub(a.centre, b.centre), d).abs() > wide(a) + wide(b)
}

pub(super) fn apart(a: &Node, b: &Node) -> bool {
    let to = sub(b.centre, a.centre);
    if length(to) > a.reach + b.reach || plane_between(a, b, to) {
        return true;
    }
    // The faces of the two boxes; those of flat pieces are their planes.
    let faces = |n: &Node| match n.count {
        2 => [cross(n.axes[0], n.axes[1]), [0.0; 3], [0.0; 3]],
        _ => n.axes,
    };
    if faces(a).into_iter().chain(faces(b)).any(|d| plane_between(a, b, d)) {
        return true;
    }
    a.count == 2 && b.count == 2 && a.axes[..2].iter().any(|x| b.axes[..2].iter().any(|y| plane_between(a, b, cross(*x, *y))))
}

/// The least and the largest value of `q + g s + s h s / 2` for `s` from -1 to 1 both ways.
fn range_of(q: f64, g: [f64; 2], h: [f64; 3]) -> (f64, f64) {
    let at = |x: f64, y: f64| q + g[0] * x + g[1] * y + 0.5 * h[0] * x * x + h[1] * x * y + 0.5 * h[2] * y * y;
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut see = |x: f64, y: f64| {
        if x.abs() <= 1.0 && y.abs() <= 1.0 {
            let value = at(x, y);
            (low, high) = (low.min(value), high.max(value));
        }
    };
    for x in [-1.0, 1.0] {
        see(x, -1.0);
        see(x, 1.0);
        // The flat places of the sides; no number where there is none.
        see(x, -(g[1] + h[1] * x) / h[2]);
        see(-(g[0] + h[1] * x) / h[0], x);
    }
    let det = h[0] * h[2] - h[1] * h[1];
    see((h[1] * g[1] - h[2] * g[0]) / det, (h[1] * g[0] - h[0] * g[1]) / det);
    (low, high)
}

/// Whether a piece has no width: a surface that is drawn along its own straight edge is a line. What crosses it there
/// crosses its edges.
fn is_thread(n: &Node, tol: f64) -> bool {
    let [a, b, _] = n.axes;
    length(cross(a, b)) + n.off * n.reach < 1e-3 * tol * length(a).max(length(b))
}

/// Where a surface is drawn nearly along its own border it folds there: its normal turns, and only thin pieces show what it is.
/// `b` is such a piece. Contact if both are one line but for the tolerance.
fn at_fold(a: (&Node, &Piece), b: (&Node, &Piece), tol: f64) -> Verdict {
    let [u, v, _] = b.0.axes;
    let (long, wide) = if dot(u, u) > dot(v, v) { (u, v) } else { (v, u) };
    let size = length(long);
    let aside = |d: V| length(cross(d, long)) / size;
    let width = a.0.axes[..a.0.count].iter().map(|d| aside(*d)).sum::<f64>() + a.0.off;
    if aside(sub(a.0.centre, b.0.centre)) + width + aside(wide) + b.0.off < tol {
        return Verdict::Contact;
    }
    // (Beside the pole of a ball the normal turns too, but the two ways are square to each other.)
    if length(cross(u, v)) > 0.1 * length(u) * length(v) {
        return Verdict::Open(None);
    }
    // Across the way that is bent, of the one that is farther from a line.
    let first = a.0.count > 1 && width > aside(wide) + b.0.off;
    let [uu, _, vv] = if first { a.1 } else { b.1 }.bend.most;
    Verdict::Open((uu.max(vv) > 0.0).then_some((first, usize::from(vv > uu))))
}

pub(super) fn judge(a: (&Node, &Piece), b: (&Node, &Piece), tol: f64) -> Verdict {
    if apart(a.0, b.0) {
        return Verdict::Apart;
    }
    if is_thread(a.0, tol) || is_thread(b.0, tol) {
        return Verdict::Contact;
    }
    let flipped = |verdict: Verdict| {
        let flip = |cut: Option<Cut>| cut.map(|(first, across)| (!first, across));
        match verdict {
            Verdict::Open(cut) => Verdict::Open(flip(cut)),
            Verdict::Single(cut) => Verdict::Single(flip(cut)),
            verdict => verdict,
        }
    };
    let (m, n) = (normals(a.0, a.1), normals(b.0, b.1));
    let folds = [m, n].map(|n| n.is_none_or(|(_, wide)| wide > 0.7));
    let (Some((m, wide_m)), Some((n, wide_n)), false) = (m, n, folds[0] || folds[1]) else {
        // (A normal that turns says nothing of the other one's.)
        return match folds {
            [true, false] => side_by_side(a, b, tol),
            [false, true] => flipped(side_by_side(b, a, tol)),
            _ => at_fold(a, b, tol),
        };
    };
    let sine = length(cross(m, n));
    // sin(x + y) for the two cones.
    let cones = wide_m * (1.0 - wide_n * wide_n).sqrt() + wide_n * (1.0 - wide_m * wide_m).sqrt();
    let narrow = wide_m * wide_m + wide_n * wide_n < 1.0;
    let once = narrow && sine > cones;
    if sine > 0.7 {
        return if once { Verdict::Single(None) } else { Verdict::Open(None) };
    }
    let verdict = if a.0.reach <= b.0.reach {
        side_by_side(a, b, tol)
    } else {
        flipped(side_by_side(b, a, tol))
    };
    // (Two neighbours on two surfaces that lie nearly in one place have their common border alone.)
    match verdict {
        Verdict::Open(cut) if once => Verdict::Single(cut),
        Verdict::Contact if once => Verdict::Single(None),
        verdict => verdict,
    }
}

/// The same for a piece of an edge and one of a face: single is a crossing point.
pub(super) fn judge_edge(a: (&Node, &Piece), b: (&Node, &Piece), tol: f64) -> Verdict {
    if apart(a.0, b.0) {
        return Verdict::Apart;
    }
    if is_thread(b.0, tol) {
        return Verdict::Contact;
    }
    let along = a.0.axes[0];
    let (size, turn) = (length(along), a.1.bend.turn(0));
    if turn >= 0.7 * size {
        return Verdict::Open(Some((true, 0)));
    }
    let Some((n, wide_n)) = normals(b.0, b.1) else { return at_fold(a, b, tol) };
    let (sine, wide) = (dot(along, n).abs() / size, turn / size);
    let cones = wide * (1.0 - wide_n * wide_n).sqrt() + wide_n * (1.0 - wide * wide).sqrt();
    if wide * wide + wide_n * wide_n < 1.0 && sine > cones {
        return Verdict::Single(None);
    }
    if wide_n > 0.7 {
        return at_fold(a, b, tol);
    }
    if sine > 0.7 {
        return Verdict::Open(None);
    }
    if a.0.reach > b.0.reach {
        return Verdict::Open(Some((true, 0)));
    }
    side_by_side(a, b, tol)
}

/// The largest of the parts of `a` and `b` by their parameters: which to cut.
fn largest(a: [f64; 2], b: [f64; 2]) -> Option<Cut> {
    let all = [(a[0], (true, 0)), (a[1], (true, 1)), (b[0], (false, 0)), (b[1], (false, 1))];
    all.into_iter().filter(|x| x.0 > 0.0).max_by(|x, y| x.0.total_cmp(&y.0)).map(|x| x.1)
}

/// Whether a distance with the slope `g` in the middle, `h` as its second derivatives and `wrong` as the error of its slope
/// goes one way everywhere along `g`.
fn falls_one_way(g: [f64; 2], h: [f64; 3], wrong: [f64; 2]) -> bool {
    let falls = (h[0] * g[0] + h[1] * g[1]).abs() + (h[1] * g[0] + h[2] * g[1]).abs();
    g[0] * g[0] + g[1] * g[1] > falls + g[0].abs() * wrong[0] + g[1].abs() * wrong[1]
}

/// How far a point is from a surface, over a rectangle of its two parameters, which run from -1 to 1.
pub(super) struct Gap {
    /// Value, slopes and second derivatives in the middle.
    pub q: f64,
    pub g: [f64; 2],
    pub h: [f64; 3],
    /// How far the value and the slopes may be off anywhere. No slopes: they say nothing.
    pub error: f64,
    pub wrong: Option<[f64; 2]>,
}

impl Gap {
    fn range(&self) -> (f64, f64) {
        let (low, high) = range_of(self.q, self.g, self.h);
        (low - self.error, high + self.error)
    }

    /// What the gap says, if it says enough.
    pub fn told(&self, tol: f64) -> Option<Verdict> {
        let (low, high) = self.range();
        if low > 0.0 || high < 0.0 {
            return Some(Verdict::Apart);
        }
        // (Where one lies in the other, which of them is above is but rounding.)
        if (-low).max(high) < 1e-3 * tol {
            return Some(Verdict::Contact);
        }
        if self.wrong.is_some_and(|wrong| falls_one_way(self.g, self.h, wrong)) {
            return Some(Verdict::Single(None));
        }
        (low > -tol || high < tol).then_some(Verdict::Contact)
    }
}

/// The sums of the rows of three second derivatives: how much the slopes change with each parameter.
fn rows(k: [f64; 3]) -> [f64; 2] {
    [k[0].abs() + k[1].abs(), k[1].abs() + k[2].abs()]
}

/// Two pieces that run nearly side by side: how far the points of `a` are from `b`, along the normal of the middle of `b`,
/// is a function of the parameters of `a`, known up to its second derivatives and with a bound for the rest. So are the
/// parameters of `b` where a point of `a` lies on it.
fn side_by_side(a: (&Node, &Piece), b: (&Node, &Piece), tol: f64) -> Verdict {
    let ([a0, a1, _], [b0, b1, _]) = (a.0.axes, b.0.axes);
    let n = cross(b0, b1);
    let n = times(n, 1.0 / length(n));
    let (bb0, bb1, b01) = (dot(b0, b0), dot(b1, b1), dot(b0, b1));
    let det = bb0 * bb1 - b01 * b01;
    let dual = [times(along(times(b0, bb1), -b01, b1), 1.0 / det), times(along(times(b1, bb0), -b01, b0), 1.0 / det)];
    let to = sub(a.0.centre, b.0.centre);
    let (rest_a, rest_b) = (Rest::of(a.1), Rest::of(b.1));
    // Where on `b` a point of `a` lies: `t = at + turn s`, give or take `shift`.
    let at = dual.map(|d| dot(d, to));
    let turn = dual.map(|d| [dot(d, a0), dot(d, a1)]);
    let sizes = dual.map(length);
    let seen = |d: V| [a.1.second.map(|x| dot(d, x)), b.1.second.map(|x| dot(d, x))];
    let (rest, tangent) = (rest_a.all + rest_b.all, dual.map(seen));
    // What each parameter does to how far a piece is from flat.
    let by = |[uu, uv, vv]: [f64; 3]| [0.5 * (uu.abs() + uv.abs()), 0.5 * (vv.abs() + uv.abs())];
    let shift = [0, 1].map(|k| tangent[k].iter().flat_map(|x| by(*x)).sum::<f64>() + sizes[k] * rest);
    if shift.iter().any(|s| *s > 1.0) {
        return Verdict::Open(largest(by(a.1.bend.most), by(b.1.bend.most)));
    }
    // (Between where it is and where it is taken to be: at most half of that beyond the border.)
    let loose = shift.map(|s| s * (1.0 + 0.5 * shift[0].max(shift[1])));
    // The part of the distance that lies along `d`, for the points of `a` over `b`.
    let part = |[ka, kb]: [[f64; 3]; 2], size: f64, q: f64, g: [f64; 2]| {
        let slope = [kb[0] * at[0] + kb[1] * at[1], kb[1] * at[0] + kb[2] * at[1]];
        let back = |i: usize, k: usize| {
            kb[0] * turn[0][i] * turn[0][k] + kb[1] * (turn[0][i] * turn[1][k] + turn[1][i] * turn[0][k]) + kb[2] * turn[1][i] * turn[1][k]
        };
        let steep = rows(kb);
        Gap {
            q: q - 0.5 * (slope[0] * at[0] + slope[1] * at[1]),
            g: [0, 1].map(|i| g[i] - slope[0] * turn[0][i] - slope[1] * turn[1][i]),
            h: [ka[0] - back(0, 0), ka[1] - back(0, 1), ka[2] - back(1, 1)],
            error: size * rest + steep[0] * loose[0] + steep[1] * loose[1],
            wrong: None,
        }
    };
    let normal = seen(n);
    let mut gap = part(normal, 1.0, dot(n, to), [dot(n, a0), dot(n, a1)]);
    let (low, high) = gap.range();
    if low > 0.0 || high < 0.0 {
        return Verdict::Apart;
    }
    // How far the way of `t` with `s` is from straight: `astray = own + others (turn + astray)`.
    let steep = rows(normal[1]);
    let own = [0, 1].map(|k| { let r = rows(tangent[k][0]); [0, 1].map(|i| r[i] + sizes[k] * rest_a.slope[i]) });
    let others = [0, 1].map(|k| { let r = rows(tangent[k][1]); [0, 1].map(|j| r[j] + sizes[k] * rest_b.slope[j]) });
    let swing = others.iter().map(|x| x[0] + x[1]).fold(0.0, f64::max);
    gap.wrong = (swing < 0.5).then(|| {
        [0, 1].map(|i| {
            let first = [0, 1].map(|k| own[k][i] + others[k][0] * turn[0][i].abs() + others[k][1] * turn[1][i].abs());
            let most = first[0].max(first[1]) / (1.0 - swing);
            let mut e = rest_a.slope[i];
            for k in 0..2 {
                let astray = first[k] + (others[k][0] + others[k][1]) * most;
                let drift = normal[1][k].abs() * shift[0] + normal[1][k + 1].abs() * shift[1];
                e += rest_b.slope[k] * (turn[k][i].abs() + astray) + steep[k] * astray + drift * turn[k][i].abs();
            }
            e
        })
    });
    // What is not known of the distance, by what each cut would make smaller.
    let unknown = |rest: [f64; 3], which: usize| {
        let (rest, bent) = (by(rest), [0, 1].map(|k| by(tangent[k][which])));
        [0, 1].map(|i| 4.0 * (rest[i] + steep[0] * bent[0][i] + steep[1] * bent[1][i]))
    };
    let (mut own, others) = (unknown(a.1.bend.change, 0), unknown(b.1.bend.change, 1));
    let told = gap.told(tol);
    if let Some(verdict @ (Verdict::Apart | Verdict::Contact)) = told {
        return verdict;
    }
    let on_b = [0, 1].map(|k| part(tangent[k], sizes[k], at[k], turn[k]).range());
    if let Some(Verdict::Single(_)) = told {
        // It may cross what `b` would be beyond its border. A piece that is flat but unevenly drawn (a trapezoid) says that
        // only when it is cut itself.
        let [mut mine, mut its] = [[0.0f64; 2]; 2];
        for k in (0..2).filter(|k| on_b[*k].0 < -1.0 || on_b[*k].1 > 1.0) {
            if on_b[k].0.max(-on_b[k].1) > 1.0 {
                return Verdict::Apart;
            }
            let bent = [0, 1].map(|which| by(tangent[k][which]));
            (0..2).for_each(|i| (mine[i], its[i]) = (mine[i].max(bent[0][i]), its[i].max(bent[1][i])));
        }
        let is_uneven = its[0].max(its[1]) > mine[0].max(mine[1]) && a.0.reach < 0.25 * b.0.reach;
        return Verdict::Single(if is_uneven { largest(mine, its) } else { largest(own, others) });
    }
    // Two neighbours that go over into each other touch along their common border, and their angle there is nothing or
    // nearly so. What tells them is on which side of the border each lies.
    for (k, (low, high)) in on_b.into_iter().enumerate() {
        let beyond = low.max(-high) - 1.0;
        if beyond > -tol * sizes[k] {
            return if beyond > 0.0 { Verdict::Apart } else { Verdict::Contact };
        }
    }
    // If each way to cut `a` settles one half, it is cut across its longer side. Else a line that runs along one parameter
    // from a place where the surfaces touch stays in strips that get thinner and thinner, until they are nothing but tolerance.
    let Gap { q, g, h, error, wrong } = gap;
    if let Some(wrong) = wrong {
        let settled = |i: usize| {
            [-1.0, 1.0].into_iter().any(|s: f64| {
                let mut half = g;
                half[i] = 0.5 * g[i] + 0.25 * s * h[2 * i];
                half[1 - i] += 0.5 * s * h[1];
                let mut bend = [h[0], 0.5 * h[1], h[2]];
                bend[2 * i] *= 0.25;
                let (low, high) = range_of(q + 0.5 * s * g[i] + 0.125 * h[2 * i], half, bend);
                low - error > 0.0 || high + error < 0.0 || falls_one_way(half, bend, wrong)
            })
        };
        if settled(0) && settled(1) {
            return Verdict::Open(Some((true, usize::from(length(a1) > length(a0)))));
        }
    }
    // Or how it changes along `a` is more than that.
    for i in 0..2 {
        own[i] = own[i].max(g[i].abs() + 0.5 * h[2 * i].abs() + 0.5 * h[1].abs());
    }
    Verdict::Open(largest(own, others))
}
