// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Whether two surfaces cross in a line that lies on both, or only touch there.

use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_classify::pieces::vec3::{cross, dot, length, sub, times, V};
use occt_intss::intpatch::intersection::two::{Two, Uv};

/// Whether the first surface is above the second one on either side of the line that both have in `x`, where they first come
/// farther apart than the tolerance. A side where they do not is told by None.
pub(super) fn sides(two: &Two, tol: f64, x: &Uv) -> Option<[Option<bool>; 2]> {
    let g = two.ders(x)?;
    let unit = |v: V| times(v, 1.0 / length(v));
    let (m, n) = (unit(cross(g.d[0], g.d[1])), unit(cross(g.d[2], g.d[3])));
    let line = cross(m, n);
    // (At a larger angle they are apart by the tolerance at once.)
    if length(line).is_nan() || length(line) > 0.01 {
        return Some([Some(false), Some(true)]);
    }
    if length(line) == 0.0 {
        return Some([None; 2]);
    }
    let across = unit(cross(line, m));
    // The parameters of the first surface along that way, and of the second one below a point.
    let on = |a: V, b: V, v: V| {
        let (aa, bb, ab) = (dot(a, a), dot(b, b), dot(a, b));
        let det = aa * bb - ab * ab;
        [(dot(v, a) * bb - dot(v, b) * ab) / det, (dot(v, b) * aa - dot(v, a) * ab) / det]
    };
    let way = on(g.d[0], g.d[1], across);
    // (The curves that a line has on the surfaces are off by a part of its own tolerance.)
    let room = tol + 2.0 * gap_at(two, [x[0], x[1]], &mut [x[2], x[3]], on)?.abs();
    let mut above = [None; 2];
    for (above, side) in above.iter_mut().zip([-1.0, 1.0]) {
        let (mut far, mut below) = (1e-5, [x[2], x[3]]);
        while far < 1e4 {
            let at = [x[0] + side * far * way[0], x[1] + side * far * way[1]];
            let gap = gap_at(two, at, &mut below, on)?;
            if gap.abs() > room {
                *above = Some(gap > 0.0);
                break;
            }
            let at = [at[0], at[1], below[0], below[1]];
            if (0..4).any(|i| !two.closed[i] && (at[i] < two.lo[i] || at[i] > two.hi[i])) {
                break;
            }
            far *= 1.5;
        }
    }
    Some(above)
}

/// How far the first surface at `at` is above the second one, whose nearest point is sought from `below` on.
fn gap_at(two: &Two, at: [f64; 2], below: &mut [f64; 2], on: impl Fn(V, V, V) -> [f64; 2]) -> Option<f64> {
    for _ in 0..20 {
        let g = two.ders(&[at[0], at[1], below[0], below[1]])?;
        let step = on(g.d[2], g.d[3], sub(g.p, g.q));
        if !step.iter().all(|s| s.is_finite()) {
            return None;
        }
        *below = [below[0] + step[0], below[1] + step[1]];
        if length(times(g.d[2], step[0])) + length(times(g.d[3], step[1])) < 1e-9 {
            let normal = cross(g.d[2], g.d[3]);
            return Some(dot(sub(g.p, g.q), normal) / length(normal));
        }
    }
    None
}

/// Whether two faces cross (yes) or only touch (no) in the line that both have in `x`, the parameters on the first and on
/// the second. None where they do not come apart by the tolerance on both sides.
pub fn cross_at(faces: [&BRepAdaptorSurface; 2], x: &Uv, tol: f64) -> Option<bool> {
    let [a, b] = faces.map(|f| SurfaceAdaptor::from((**f).clone()));
    let two = Two::new(&a, &b, tol).ok()?;
    match sides(&two, tol, x)? {
        [Some(a), Some(b)] => Some(a != b),
        _ => None,
    }
}
