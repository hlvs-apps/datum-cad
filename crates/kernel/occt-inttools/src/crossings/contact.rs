// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Whether two surfaces cross in a line that lies on both, or only touch there.

use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_classify::pieces::vec3::{cross, dot, length, sub, times, V};
use occt_intss::intpatch::intersection::two::{Two, Uv};

/// Whether the first surface is above the second one on either side of the line that both have in `x`, where they first come
/// farther apart than the tolerance. A side where they do not is told by None.
pub(super) fn sides(two: &Two, tol: f64, x: &Uv) -> Option<[Option<bool>; 2]> {
    sides_within(two, tol, x, 1e4)
}

/// The same no farther than `most` from the line.
pub(super) fn sides_within(two: &Two, tol: f64, x: &Uv, most: f64) -> Option<[Option<bool>; 2]> {
    parting(two, tol, x, most).map(|sides| sides.map(|side| side.map(|(above, _)| above)))
}

/// The same, with how far from the line that is.
pub(super) fn parting(two: &Two, tol: f64, x: &Uv, most: f64) -> Option<[Option<(bool, f64)>; 2]> {
    let g = two.ders(x)?;
    let unit = |v: V| times(v, 1.0 / length(v));
    let (m, n) = (unit(cross(g.d[0], g.d[1])), unit(cross(g.d[2], g.d[3])));
    let line = cross(m, n);
    // (At a larger angle they are apart by the tolerance at once.)
    if length(line).is_nan() || length(line) > 0.01 {
        return Some([Some((false, 0.0)), Some((true, 0.0))]);
    }
    if length(line) == 0.0 {
        return Some([None; 2]);
    }
    let across = unit(cross(line, m));
    let way = on(g.d[0], g.d[1], across);
    // (The curves that a line has on the surfaces are off by a part of its own tolerance.)
    let room = tol + 2.0 * gap_at(two, [x[0], x[1]], &mut [x[2], x[3]])?.abs();
    let mut above = [None; 2];
    for (above, side) in above.iter_mut().zip([-1.0, 1.0]) {
        let (mut far, mut below) = (1e-5, [x[2], x[3]]);
        while far < most {
            occt_parallel::tick();
            let at = [x[0] + side * far * way[0], x[1] + side * far * way[1]];
            let gap = gap_at(two, at, &mut below)?;
            if gap.abs() > room {
                *above = Some((gap > 0.0, far));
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

/// The parameters of a surface along the way `v`, where `a` and `b` are its derivatives.
fn on(a: V, b: V, v: V) -> [f64; 2] {
    let (aa, bb, ab) = (dot(a, a), dot(b, b), dot(a, b));
    let det = aa * bb - ab * ab;
    [(dot(v, a) * bb - dot(v, b) * ab) / det, (dot(v, b) * aa - dot(v, a) * ab) / det]
}

/// So many ways are tried around a place where the surfaces touch.
const WAYS: usize = 32;

/// Where two lines cross each other the surfaces touch, and four lines begin there. A point of each, a little beside `x`,
/// which is at that place or near it. Nothing where the surfaces only touch, or cross in one line.
pub(super) fn branches(two: &Two, tol: f64, x: &Uv) -> Option<Vec<Uv>> {
    let was = two.ders(x)?.p;
    let (x, p, apart) = two.touch(*x)?;
    if apart > 20.0 * tol || length(sub(p, was)) > 100.0 * tol {
        return None;
    }
    let g = two.ders(&x)?;
    let unit = |v: V| times(v, 1.0 / length(v));
    let e = unit(g.d[0]);
    let f = unit(cross(cross(g.d[0], g.d[1]), e));
    let place = |far: f64, angle: f64| {
        let (sin, cos) = angle.sin_cos();
        let way = on(g.d[0], g.d[1], std::array::from_fn(|i| far * (cos * e[i] + sin * f[i])));
        let mut below = [x[2], x[3]];
        let at = [x[0] + way[0], x[1] + way[1]];
        gap_at(two, at, &mut below).map(|gap| (gap, [at[0], at[1], below[0], below[1]]))
    };
    let turn = std::f64::consts::TAU / WAYS as f64;
    // (As near as rounding lets see which one is above.)
    let clear = (30.0 * apart).max(1e-9);
    let mut far = 1e-4;
    let gaps = loop {
        occt_parallel::tick();
        let gaps: Vec<f64> = (0..WAYS).map(|i| place(far, turn * i as f64).map(|p| p.0)).collect::<Option<_>>()?;
        if gaps.iter().any(|g| *g > clear) && gaps.iter().any(|g| *g < -clear) {
            break gaps;
        }
        far *= 2.0;
        if far > 1.0 {
            return None;
        }
    };
    let mut out = Vec::new();
    for i in 0..WAYS {
        let above = gaps[i] > 0.0;
        if above == (gaps[(i + 1) % WAYS] > 0.0) {
            continue;
        }
        let (mut low, mut high) = (turn * i as f64, turn * (i + 1) as f64);
        for _ in 0..40 {
            let middle = 0.5 * (low + high);
            *(if (place(far, middle)?.0 > 0.0) == above { &mut low } else { &mut high }) = middle;
        }
        out.push(place(far, low)?.1);
    }
    (out.len() == 4).then_some(out)
}

/// How far the first surface at `at` is above the second one, whose nearest point is sought from `below` on.
fn gap_at(two: &Two, at: [f64; 2], below: &mut [f64; 2]) -> Option<f64> {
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
