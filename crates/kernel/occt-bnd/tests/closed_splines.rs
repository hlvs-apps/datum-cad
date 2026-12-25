// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Boxes of parts of closed splines, wherever the part begins and however long it is: points on the part are in the box,
//! and the box reaches no farther than the poles do. No answers of OCCT: its boxes are too small here (DEPARTURES.md).

use occt_bnd::geom_bnd_lib::add_curve_range;
use occt_bnd::geom_bnd_surface::add_surface_range;
use occt_bnd::BndBox;
use occt_geom::{
    BSplineCurve, BSplineSurface, Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, OffsetSurface,
    RectangularTrimmedSurface, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_gp::{Ax1, Dir, Pnt, XYZ};
use std::sync::Arc;

/// Numbers from 0 to 1, the same in every run.
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() * n as f64) as usize
    }
}

/// Knots, multiplicities and the number of poles of one parameter.
fn knots(r: &mut Random, degree: i32, periodic: bool) -> (Vec<f64>, Vec<i32>, usize) {
    let spans = degree as usize + 1 + r.below(5);
    let mut at = r.within(-5.0, 5.0);
    let mut knots = vec![at];
    for _ in 0..spans {
        at += r.within(0.05, 2.0);
        knots.push(at);
    }
    let mut mults: Vec<i32> = knots.iter().map(|_| if r.next() < 0.7 { 1 } else { 1 + r.below(degree as usize) as i32 }).collect();
    if periodic {
        mults[spans] = mults[0];
    } else {
        (mults[0], mults[spans]) = (degree + 1, degree + 1);
    }
    let sum: i32 = mults[..spans].iter().sum();
    (knots, mults, sum as usize)
}

/// A part of the range from `a` to `b`: within it, over an end, some periods away, all of it, longer, or tiny.
fn part(r: &mut Random, a: f64, b: f64, periodic: bool) -> (f64, f64) {
    let period = b - a;
    if !periodic {
        let (p, q) = (r.within(a, b), r.within(a, b));
        return if r.next() < 0.5 || (p - q).abs() < 1e-3 { (a, b) } else { (p.min(q), p.max(q)) };
    }
    let long = match r.below(6) {
        0 => period,
        1 => period * r.within(1.0, 2.5),
        2 => period + 1e-7,
        3 => period * 1e-3,
        _ => period * r.within(0.05, 1.0),
    };
    let from = match r.below(5) {
        0 => a,
        1 => b - long / 2.0,
        2 => a + period * f64::from(r.below(7) as i32 - 3),
        _ => r.within(a - 3.0 * period, b + 3.0 * period),
    };
    (from, from + long)
}

fn point(r: &mut Random, size: f64) -> Pnt {
    Pnt::new(r.within(-size, size), r.within(-size, size), r.within(-size, size))
}

fn steps((a, b): (f64, f64), n: i32) -> impl Iterator<Item = f64> {
    (0..=n).map(move |i| a + (b - a) * f64::from(i) / f64::from(n))
}

/// How far a point lies outside of the box.
fn outside(b: &BndBox, p: &Pnt) -> f64 {
    let (x0, y0, z0, x1, y1, z1) = b.get().expect("a box");
    [x0 - p.x(), y0 - p.y(), z0 - p.z(), p.x() - x1, p.y() - y1, p.z() - z1].into_iter().fold(f64::MIN, f64::max)
}

fn whole(poles: &[Pnt], wider: f64) -> BndBox {
    let mut b = BndBox::new();
    poles.iter().for_each(|p| b.add_pnt(p));
    b.enlarge(wider);
    b
}

fn corners(b: &BndBox) -> [Pnt; 2] {
    let (x0, y0, z0, x1, y1, z1) = b.get().expect("a box");
    [Pnt::new(x0, y0, z0), Pnt::new(x1, y1, z1)]
}

#[test]
fn a_part_of_a_closed_spline_surface_is_in_its_box() {
    let mut r = Random(20261225);
    let mut bad = vec![];
    for case in 0..1500 {
        let (udeg, vdeg) = (1 + r.below(5) as i32, 1 + r.below(4) as i32);
        let (uper, vper) = [(true, false), (false, true), (true, true)][r.below(3)];
        let ((uk, um, nu), (vk, vm, nv)) = (knots(&mut r, udeg, uper), knots(&mut r, vdeg, vper));
        let size = [0.01, 1.0, 30.0, 4000.0][r.below(4)];
        let poles: Vec<Pnt> = (0..nu * nv).map(|_| point(&mut r, size)).collect();
        let weights: Vec<f64> = poles.iter().map(|_| r.within(0.2, 5.0)).collect();
        let s = if r.next() < 0.5 {
            BSplineSurface::new(&poles, nv, &uk, &vk, &um, &vm, udeg, vdeg, uper, vper)
        } else {
            BSplineSurface::new_rational(&poles, &weights, nv, &uk, &vk, &um, &vm, udeg, vdeg, uper, vper)
        };
        let Ok(s) = s else { continue };
        let (u, v) = (part(&mut r, uk[0], uk[uk.len() - 1], uper), part(&mut r, vk[0], vk[vk.len() - 1], vper));
        let mut b = BndBox::new();
        let s = Arc::new(Surface::BSpline(s));
        let a = GeomAdaptorSurface::new(&s).unwrap();
        add_surface_range(&a, u.0, u.1, v.0, v.1, 0.0, &mut b).unwrap();
        let far = steps(u, 40)
            .flat_map(|x| steps(v, 40).map(move |y| (x, y)))
            .map(|(x, y)| outside(&b, &s.d0(x, y).unwrap()))
            .fold(f64::MIN, f64::max);
        let all = whole(&poles, 1e-9 * size);
        let too_large = corners(&b).iter().any(|p| all.is_out_pnt(p));
        if far > 1e-9 * size || too_large {
            bad.push(format!("case {case}: u {u:?} of {:?}, v {v:?} of {:?}: {far:.3e} outside, too large {too_large}", (uk[0], uk.last()), (vk[0], vk.last())));
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}

/// Drawn, turned, offset and trimmed: what lies on a closed curve or surface.
#[test]
fn a_part_of_what_is_made_from_a_closed_spline_is_in_its_box() {
    let mut r = Random(4711);
    let mut bad = vec![];
    for case in 0..1500 {
        let degree = 2 + r.below(4) as i32;
        let (k, m, n) = knots(&mut r, degree, true);
        let poles: Vec<Pnt> = (0..n).map(|_| point(&mut r, 20.0)).collect();
        let Ok(c) = BSplineCurve::new(poles, k.clone(), m, degree, true) else { continue };
        let range = part(&mut r, k[0], k[k.len() - 1], true);
        let c = Arc::new(Curve::BSpline(c));
        let across = Dir::new(r.within(-1.0, 1.0), r.within(-1.0, 1.0), 1.0).unwrap();
        let (s, u, v, kind) = match r.below(4) {
            0 => {
                let mut b = BndBox::new();
                let a = GeomAdaptorCurve::new(&c).unwrap();
                add_curve_range(&a, range.0, range.1, 0.0, &mut b).unwrap();
                let far = steps(range, 700).map(|t| outside(&b, &c.d0(t).unwrap())).fold(f64::MIN, f64::max);
                if far > 1e-9 {
                    bad.push(format!("case {case} curve {range:?} of {:?}: {far:.3e} outside", (k[0], k.last())));
                }
                continue;
            }
            1 => (Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, across)), range, (-3.0, 7.0), "drawn"),
            2 => {
                let axis = Ax1::new(Pnt::from_xyz(XYZ::new(50.0, 3.0, 0.0)), across);
                let turn = (r.within(-4.0, 4.0), r.within(4.5, 9.0));
                (Surface::Revolution(SurfaceOfRevolution::new(c, &axis)), turn, range, "turned")
            }
            _ => {
                let drawn = Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, across)));
                match OffsetSurface::new(drawn, r.within(-2.0, 2.0), true) {
                    Ok(o) => (Surface::Offset(o), range, (-3.0, 7.0), "offset of drawn"),
                    Err(_) => continue,
                }
            }
        };
        let s = Arc::new(s);
        let a = GeomAdaptorSurface::new(&s).unwrap();
        let mut b = BndBox::new();
        add_surface_range(&a, u.0, u.1, v.0, v.1, 0.0, &mut b).unwrap();
        let far = steps(u, 200)
            .flat_map(|x| steps(v, 60).map(move |y| (x, y)))
            .filter_map(|(x, y)| s.d0(x, y).ok())
            .map(|p| outside(&b, &p))
            .fold(f64::MIN, f64::max);
        if far > 1e-9 {
            bad.push(format!("case {case} {kind} u {u:?} v {v:?} of {:?}: {far:.3e} outside", (k[0], k.last())));
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}

/// The offset of a closed spline surface, and a trim of it that goes over the end of the period.
#[test]
fn a_part_of_the_offset_of_a_closed_spline_surface_is_in_its_box() {
    let mut r = Random(99);
    let mut bad = vec![];
    for case in 0..400 {
        let (uk, um, nu) = knots(&mut r, 3, true);
        let um: Vec<i32> = um.iter().map(|_| 1).collect();
        let nu = nu.min(uk.len() - 1);
        let rings = 5;
        // A bulging tube, so that the normals are what they are for a wall.
        let poles: Vec<Pnt> = (0..nu)
            .flat_map(|i| (0..rings).map(move |j| (i, j)))
            .map(|(i, j)| {
                let (a, wide) = (std::f64::consts::TAU * i as f64 / nu as f64, r.within(15.0, 30.0));
                Pnt::new(wide * a.cos(), wide * a.sin(), 6.0 * j as f64 + r.within(-2.0, 2.0))
            })
            .collect();
        let Ok(s) = BSplineSurface::new(&poles, rings, &uk, &[0.0, 1.0], &um, &[5, 5], 3, 4, true, false) else { continue };
        let u = part(&mut r, uk[0], uk[uk.len() - 1], true);
        let v = part(&mut r, 0.0, 1.0, false);
        let Ok(o) = OffsetSurface::new(Arc::new(Surface::BSpline(s)), r.within(-5.0, 5.0), true) else { continue };
        let o = Arc::new(Surface::Offset(o));
        let trimmed = RectangularTrimmedSurface::with_bounds(o.clone(), u.0, u.1, v.0, v.1).ok().map(|t| Arc::new(Surface::RectangularTrimmed(t)));
        for (s, kind) in [(Some(o), "offset"), (trimmed, "trimmed offset")] {
            let Some(s) = s else { continue };
            let a = GeomAdaptorSurface::new(&s).unwrap();
            let mut b = BndBox::new();
            add_surface_range(&a, u.0, u.1, v.0, v.1, 0.0, &mut b).unwrap();
            let far = steps(u, 80)
                .flat_map(|x| steps(v, 30).map(move |y| (x, y)))
                .filter_map(|(x, y)| s.d0(x, y).ok())
                .map(|p| outside(&b, &p))
                .fold(f64::MIN, f64::max);
            if far > 1e-9 {
                bad.push(format!("case {case} {kind} u {u:?} of {:?} v {v:?}: {far:.3e} outside", (uk[0], uk.last())));
            }
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}

/// A closed spline curve, and a range once round it that begins at a knot, now and then some periods away. The ends of
/// the range are off by their last digits, or by about the distance at which two knots are one.
fn once_round(r: &mut Random) -> (Arc<Curve>, (f64, f64), (f64, f64)) {
    let degree = 1 + r.below(6) as i32;
    let (k, m, n) = knots(r, degree, true);
    let poles = (0..n).map(|_| point(r, 20.0)).collect();
    let c = BSplineCurve::new(poles, k.clone(), m, degree, true).unwrap();
    let (first, last) = (k[0], k[k.len() - 1]);
    let from = k[r.below(4) % k.len()] + (last - first) * f64::from(r.below(5) as i32 - 2);
    let mut off = || match r.below(4) {
        0 | 1 => 0.0,
        2 => r.within(-9e-15, 9e-15),
        _ => r.within(-5e-9, 5e-9),
    };
    (Arc::new(Curve::BSpline(c)), (first, last), (from + off(), from + (last - first) + off()))
}

/// OCCT writes past its arrays here, or boxes a part of the curve only.
#[test]
fn a_whole_round_beside_the_knots_is_all_of_the_curve() {
    let mut r = Random(991);
    let mut bad = vec![];
    for case in 0..20000 {
        let (c, knots, range) = once_round(&mut r);
        let mut b = BndBox::new();
        add_curve_range(&GeomAdaptorCurve::new(&c).unwrap(), range.0, range.1, [0.0, 1e-7][case % 2], &mut b).unwrap();
        let far = steps(knots, 200).map(|t| outside(&b, &c.d0(t).unwrap())).fold(f64::MIN, f64::max);
        if far > 1e-6 {
            bad.push(format!("case {case}: {range:?} of {knots:?}: {far:.3} outside"));
        }
    }
    assert!(bad.is_empty(), "{} boxes too small\n{}", bad.len(), bad.join("\n"));
}

/// The curve that BSplineCurve::segment makes of a whole round is the same curve, but for the tolerance along it.
#[test]
fn a_whole_round_cut_out_is_the_same_curve() {
    let mut r = Random(77);
    let mut bad = vec![];
    for case in 0..20000 {
        let (c, knots, range) = once_round(&mut r);
        let Curve::BSpline(spline) = &*c else { unreachable!() };
        let mut cut = spline.clone();
        let range = (range.0, range.1.min(range.0 + knots.1 - knots.0));
        cut.segment(range.0, range.1, 1e-9).unwrap();
        let far = steps(range, 60).map(|t| t.min(range.1)).map(|t| cut.d0(t).unwrap().distance(&c.d0(t).unwrap())).fold(0.0, f64::max);
        if far > 1e-5 {
            bad.push(format!("case {case}: {range:?} of {knots:?}: {far:.3e} apart"));
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}

/// An adaptor gives the points of its curve and surface, also at a parameter that is the end of the period but for its
/// last digits, some periods away. OCCT now and then gives a point far off the curve there (DEPARTURES.md).
#[test]
fn an_adaptor_stays_on_a_closed_spline() {
    let mut r = Random(4);
    let mut bad = vec![];
    for case in 0..4000 {
        let degree = 1 + r.below(6) as i32;
        let (k, m, n) = knots(&mut r, degree, true);
        let period = k[k.len() - 1] - k[0];
        let c = Arc::new(Curve::BSpline(BSplineCurve::new((0..n).map(|_| point(&mut r, 20.0)).collect(), k.clone(), m.clone(), degree, true).unwrap()));
        let poles: Vec<Pnt> = (0..3 * n).map(|_| point(&mut r, 20.0)).collect();
        let s = Arc::new(Surface::BSpline(BSplineSurface::new(&poles, 3, &k, &[0.0, 1.0], &m, &[3, 3], degree, 2, true, false).unwrap()));
        let (curve, surface) = (GeomAdaptorCurve::new(&c).unwrap(), GeomAdaptorSurface::new(&s).unwrap());
        for _ in 0..30 {
            let end = k[[0, k.len() - 1][r.below(2)]] + period * f64::from(r.below(9) as i32 - 4);
            let u = f64::from_bits((end.to_bits() as i64 + r.below(9) as i64 - 4) as u64);
            let off = curve.value(u).unwrap().distance(&c.d0(u).unwrap()).max(surface.value(u, 0.3).unwrap().distance(&s.d0(u, 0.3).unwrap()));
            if off > 1e-9 {
                bad.push(format!("case {case}: {off:.3e} at {u} of {:?}", (k[0], k.last())));
            }
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}
