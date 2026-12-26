// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Two surfaces that touch along a line, or lie in one place all over: a ball in its seat, a pipe in a wider one.
//!
//! The bounds of [`super::pair`] add up how much each of the two pieces is bent. Where the surfaces touch, that is far more
//! than they are apart, so the pieces have to be tiny along the whole line before anything is known. But how far a point of
//! the one is from the other is itself a smooth function of its parameters, and it hardly changes along the line. Here that
//! function is looked at itself: its value and its slopes at nine places of the piece, with the same room for what lies
//! between them as the bends of free surfaces have ([`UNSEEN`]).

use occt_classify::pieces::vec3::dot;
use occt_classify::pieces::{Node, Part, Piece, Seen, UNSEEN};

use super::pair::{Gap, Verdict};

/// A piece no larger than this part of what the other surface is bent by has one side of it.
const FLAT: f64 = 0.35;
/// So many halves of the second piece from its middle the nearest places may lie.
const AROUND: f64 = 4.0;

/// What the distance of the points of one piece from the surface of the other one says of the two. None if they are too much
/// bent for that, or do not lie side by side.
pub(super) fn judge(a: (&Part, &Node, &Piece), b: (&Part, &Node, &Piece), tol: f64) -> Option<Verdict> {
    let (verdict, first) = match over(a, b, tol) {
        Some(verdict) => (verdict, true),
        None => (over(b, a, tol)?, false),
    };
    Some(match verdict {
        Verdict::Open(Some((_, across))) => Verdict::Open(Some((first, across))),
        verdict => verdict,
    })
}

/// The distance of `on` from the surface of `to`.
fn over(on: (&Part, &Node, &Piece), to: (&Part, &Node, &Piece), tol: f64) -> Option<Verdict> {
    let (sheet, other) = (on.0.sheet(on.2)?, to.0.sheet(to.2)?);
    let p = on.2;
    let round = match to.0.carrier {
        Some(_) => None,
        None => Seen::round_a_pole(other, to.2, AROUND).ok()?,
    };
    // Value and slopes, by the parameters of the piece in halves of it.
    let look = |x: f64, y: f64| -> Option<[f64; 3]> {
        let j = sheet.geometry.jet([p.middle[0] + x * p.half[0], p.middle[1] + y * p.half[1]]).ok()?;
        let seen = match (&to.0.carrier, round) {
            (Some(carrier), _) => carrier.seen(j.p),
            (None, Some(round)) => Seen::around_pole(other, to.2, round, AROUND, j.p).ok()?,
            (None, None) => Seen::around(other, to.2, AROUND, j.p).ok()?,
        }?;
        if on.1.reach > FLAT * seen.scale() {
            return None;
        }
        let (distance, way) = seen.distance();
        Some([distance, dot(j.d[0], way) * p.half[0], dot(j.d[1], way) * p.half[1]])
    };
    let mut seen = [[[0.0; 3]; 3]; 3];
    for (i, row) in seen.iter_mut().enumerate() {
        for (k, seen) in row.iter_mut().enumerate() {
            *seen = look(i as f64 - 1.0, k as f64 - 1.0)?;
        }
    }
    let half = |k: usize, from: [f64; 3], to: [f64; 3]| 0.5 * (to[k] - from[k]);
    let (left, right, low, high) = (seen[0][1], seen[2][1], seen[1][0], seen[1][2]);
    let h = [half(1, left, right), 0.5 * (half(1, low, high) + half(2, left, right)), half(2, low, high)];
    let [q, g @ ..] = seen[1][1];
    let (mut error, mut wrong) = (0.0f64, [0.0f64; 2]);
    for (i, k) in (0..9).map(|n| (n / 3, n % 3)) {
        let (x, y) = (i as f64 - 1.0, k as f64 - 1.0);
        let slopes = [g[0] + h[0] * x + h[1] * y, g[1] + h[1] * x + h[2] * y];
        error = error.max((seen[i][k][0] - (q + 0.5 * ((g[0] + slopes[0]) * x + (g[1] + slopes[1]) * y))).abs());
        for w in 0..2 {
            wrong[w] = wrong[w].max((seen[i][k][1 + w] - slopes[w]).abs());
        }
    }
    let (error, wrong) = (UNSEEN * error.max(wrong[0] + wrong[1]), wrong.map(|w| UNSEEN * w));
    let gap = Gap { q, g, h, error, wrong: Some(wrong) };
    Some(gap.told(tol).unwrap_or_else(|| {
        let part = [0, 1].map(|i| g[i].abs() + 0.5 * h[2 * i].abs() + 0.5 * h[1].abs() + wrong[i]);
        Verdict::Open(Some((true, usize::from(part[1] > part[0]))))
    }))
}
