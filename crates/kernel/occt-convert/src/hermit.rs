// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Hermit` (ModelingData/TKGeomBase/Hermit/Hermit.cxx) for plane curves: the spline a(u) with which a rational curve is
//! multiplied, above and below, so that its weights are 1 with a derivative of 0 at both ends. The twins of these
//! functions for curves in space do the same and are not here.

use occt_bspl::bsplclib;
use occt_geom::geom2d::{BSplineCurve2d, GeomCurve2d};
use occt_geom::{Error, Result};
use occt_gp::{precision, Pnt2d};

const IMPOSSIBLE: Error = Error::Dimension("Hermit Impossible Tolerance");

/// `HermiteCoeff`: value and derivative of 1 / w(u) at both ends, u from 0 to 1.
fn hermite_coeff(bs: &BSplineCurve2d) -> Result<[f64; 4]> {
    let mut knots = bs.knots().to_vec();
    bsplclib::reparametrize(0.0, 1.0, &mut knots);
    let weights: Vec<[f64; 1]> = bs.weights().iter().map(|&w| [w]).collect();
    let at = |u: f64, index: i32| {
        bsplclib::d1::<[f64; 1], 1>(u, index, bs.degree(), bs.is_periodic(), &weights, None, &knots, Some(bs.multiplicities()))
    };
    let ([denom0], [deriv0]) = at(0.0, bs.first_u_knot_index())?;
    let ([denom1], [deriv1]) = at(1.0, bs.last_u_knot_index() - 1)?;
    Ok([1.0 / denom0, -deriv0 / (denom0 * denom0), -deriv1 / (denom1 * denom1), 1.0 / denom1])
}

/// The heights of the poles of the cubic with these ends.
fn cubic(herm: &[f64; 4]) -> [f64; 4] {
    [herm[0], herm[0] + herm[1] / 3.0, herm[3] - herm[2] / 3.0, herm[3]]
}

/// `PolyTest`: the knots (u4, u5) to insert into a(u), 0 and 1 for none. `round` is counted up when two rounds are needed.
fn poly_test(herm: &[f64; 4], bs: &BSplineCurve2d, round: &mut i32, tol_poles: f64, ux: f64, uy: f64) -> Result<(f64, f64)> {
    let (mut u4, mut u5) = (0.0, 1.0);
    let (mut i1, mut i2, mut i3, mut i4) = (0, 0, 0, 0);
    if ux != 1.0 {
        (i1, i2) = bs.locate_u(ux, 0.0, false);
        if uy != 0.0 {
            (i3, i4) = bs.locate_u(uy, 0.0, false);
        }
    }
    let mut knots = bs.knots().to_vec();
    if i1 != i2 {
        knots.push(ux);
    }
    if i3 != i4 && i3 != 0 {
        knots.push(uy);
    }
    knots.sort_by(f64::total_cmp);
    let n = knots.len() as i32;
    let knot = |i: i32| knots[(i - 1) as usize];
    let locate = |u: f64| bsplclib::locate_parameter_knots(&knots, u, false, 1, n);

    let mut p = cubic(herm);
    let mut lower = |by: f64| p.iter_mut().for_each(|y| *y -= by);
    let mut last_round = false;
    if tol_poles != 0.0 {
        let q = cubic(herm);
        let (mut min, mut max) = (0, 0);
        for i in 1..4 {
            if q[i] < q[min] {
                min = i;
            }
            if q[i] > q[max] {
                max = i;
            }
        }
        let (pole_min, pole_max) = (q[min], q[max]);
        if pole_max >= (1.0 / tol_poles) * pole_min || (pole_min == 0.0 && pole_max >= 1.0 / tol_poles) {
            if q[0] >= (1.0 / tol_poles) * q[3] || q[0] <= tol_poles * q[3] {
                return Err(IMPOSSIBLE);
            }
            let inner = |i: usize| i == 1 || i == 2;
            if !inner(max) {
                lower(tol_poles * pole_max);
            } else if !inner(min) {
                lower((1.0 / tol_poles) * pole_min);
            } else if tol_poles * pole_max < q[0] && tol_poles * pole_max < q[3] {
                lower(tol_poles * pole_max);
            } else if 1.0 / tol_poles * pole_min > q[0] && 1.0 / tol_poles * pole_min > q[3] {
                lower(1.0 / tol_poles * pole_min);
            } else if q[0] != q[3] {
                let (small, large) = if q[0] < q[3] { (q[0], q[3]) } else { (q[3], q[0]) };
                let a = (large / small).log10();
                if *round == 2 {
                    lower(large * 10f64.powf(-0.5 * tol_poles.log10() - a / 2.0));
                } else if *round == 1 {
                    lower(small * 10f64.powf(a / 2.0 + 0.5 * tol_poles.log10()));
                    last_round = true;
                }
            }
        }
    }
    if p[0] < 0.0 || p[0].is_nan() {
        p.iter_mut().for_each(|y| *y = -*y);
    }

    // Where the polygon goes below the axis, a knot is needed.
    if p[1] < 0.0 && p[2] >= 0.0 {
        let mut us1 = p[0] / (p[0] - p[1]);
        if *round == 2 {
            us1 *= knot(2);
        }
        if *round == 1 && ux != 0.0 {
            us1 *= ux;
        }
        let (i, us1) = locate(us1);
        u4 = if i < 2 { us1 } else { knot(i) };
    }
    if p[1] >= 0.0 && p[2] < 0.0 {
        let mut us2 = p[2] / (p[2] - p[3]);
        if *round == 2 {
            us2 = knot(n - 1) + us2 * (1.0 - knot(n - 1));
        }
        if *round == 1 && ux != 0.0 {
            us2 = uy + us2 * (1.0 - uy);
        }
        let (i, us2) = locate(us2);
        u5 = if i >= n - 1 { us2 } else { knot(i + 1) };
    }
    if last_round {
        *round += 1;
    }
    if p[1] < 0.0 && p[2] < 0.0 {
        let mut us1 = p[0] / (p[0] - p[1]);
        let mut us2 = p[2] / (p[2] - p[3]);
        if *round != 0 && ux != 0.0 {
            us1 *= ux;
            us2 = uy + us2 * (1.0 - uy);
        }
        let (i, us1) = locate(us1);
        if us2 <= us1 {
            if knot(i) >= us2 {
                // One knot for both poles.
                u4 = knot(i);
            } else {
                let mut on_both_sides = false;
                if i >= 2 {
                    u4 = knot(i);
                    let (k, moved) = locate(us2);
                    us2 = moved;
                    if k < bs.nb_knots() - 1 {
                        u5 = knot(k + 1);
                        on_both_sides = true;
                    }
                }
                if !on_both_sides {
                    u4 = (us1 + us2) / 2.0;
                }
            }
        } else {
            u4 = if i >= 2 { knot(i) } else { us1 };
            let (k, us2) = locate(us2);
            u5 = if k < bs.nb_knots() - 1 { knot(k + 1) } else { us2 };
        }
    }
    Ok((u4, u5))
}

/// `InsertKnots`: none for 0 and 1, one when both are equal.
fn insert_knots(bs: &mut BSplineCurve2d, u4: f64, u5: f64) -> Result<()> {
    if u4 != 0.0 {
        bs.insert_knot(u4, 1, 0.0)?;
    }
    if u5 != 1.0 && u5 != u4 {
        bs.insert_knot(u5, 1, 0.0)?;
    }
    Ok(())
}

/// What `HermiteCoeff` would give for the cubic spline itself.
fn ends(bs: &BSplineCurve2d) -> Result<[f64; 4]> {
    let n = bs.nb_poles();
    let y = |i: i32| bs.pole(i).map(|p| p.y());
    Ok([y(1)?, 3.0 * (y(2)? - y(1)?), 3.0 * (y(n)? - y(n - 1)?), y(n)?])
}

/// `Hermit::Solution`. C++ defaults: `tol_poles` = `tol_knots` = 0.000001.
pub fn solution(bs: &BSplineCurve2d, tol_poles: f64, tol_knots: f64) -> Result<BSplineCurve2d> {
    let herm = hermite_coeff(bs)?;
    let poles: Vec<Pnt2d> = cubic(&herm).iter().map(|&y| Pnt2d::new(0.0, y)).collect();
    let mut bs1 = BSplineCurve2d::new(poles, vec![0.0, 1.0], vec![4, 4], 3, false)?;
    let mut bs2 = bs1.clone();

    // Knots that keep a(u) positive.
    let (upos1, upos2) = poly_test(&herm, bs, &mut 0, precision::confusion(), 1.0, 0.0)?;
    insert_knots(&mut bs2, upos1, upos2)?;
    let (ux, uy) = if upos1 == 0.0 {
        (upos2, upos2)
    } else if upos2 != 1.0 {
        (upos1.min(upos2), upos1.max(upos2))
    } else {
        (upos1, upos1)
    };

    // Knots that keep it within the tolerance.
    let mut round = 1;
    let (mut utol1, mut utol2) = poly_test(&ends(&bs2)?, bs, &mut round, tol_poles, ux, uy)?;
    insert_knots(&mut bs2, utol1, utol2)?;
    let (mut uint1, mut uint2) = (0.0, 1.0);
    if round == 2 {
        let between = if utol1 == 0.0 {
            uint2 = utol2;
            uint2
        } else {
            uint1 = utol1;
            uint1
        };
        (utol1, utol2) = poly_test(&ends(&bs2)?, bs, &mut round, tol_poles, between, 0.0)?;
        insert_knots(&mut bs2, utol1, utol2)?;
    }

    let (second, last_but_one) = (bs2.knot(2)?, bs2.knot(bs2.nb_knots() - 1)?);
    if second < tol_knots || last_but_one > 1.0 - tol_knots {
        return Err(IMPOSSIBLE);
    }
    if upos2 == 1.0 && utol2 == 1.0 && uint2 == 1.0 {
        insert_knots(&mut bs1, second, 1.0)?;
    } else if upos1 == 0.0 && utol1 == 0.0 && uint1 == 0.0 {
        insert_knots(&mut bs1, last_but_one, 1.0)?;
    } else {
        insert_knots(&mut bs1, last_but_one, second)?;
    }
    // `MovePoles`: the poles that nothing holds go to the height of the first one.
    let y = bs1.pole(1)?.y();
    for i in 3..=bs1.nb_poles() - 2 {
        let x = bs1.pole(i)?.x();
        bs1.set_pole(i, Pnt2d::new(x, y))?;
    }
    Ok(bs1)
}
