// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Hermit (ModelingData/TKGeomBase/Hermit): a function a(u) such that a(u) times the denominator of a rational B-spline
//! is one at the ends, with a zero derivative there.

use occt_bspl::bsplclib;
use occt_geom::geom2d::BSplineCurve2d;
use occt_gp::{precision, Pnt2d};

use crate::concat::Spline;
use crate::{Error, Result};

/// HermiteCoeff: value and derivative of one over the denominator, at the two ends.
fn hermite_coeff<S: Spline>(bs: &S) -> Result<[f64; 4]> {
    let mut knots = bs.knots().to_vec();
    let w = bs.weights();
    bsplclib::reparametrize(0., 1., &mut knots);
    let at = |u: f64, index: i32| -> Result<(f64, f64)> {
        let (v, d) = bsplclib::d1::<f64, 1>(u, index, bs.degree(), bs.is_periodic(), &w, None, &knots, Some(bs.mults()))?;
        Ok((v[0], d[0]))
    };
    let (denom0, deriv0) = at(0., bs.first_u_knot_index())?;
    let (denom1, deriv1) = at(1., bs.last_u_knot_index() - 1)?;
    Ok([1. / denom0, -deriv0 / (denom0 * denom0), -deriv1 / (denom1 * denom1), 1. / denom1])
}

/// PolyTest: the knots (u4, u5) that must be put in to keep the polynomial within the tolerance of the poles.
fn poly_test<S: Spline>(herm: &[f64; 4], bs: &S, boucle: &mut i32, tol_poles: f64, ux: f64, uy: f64) -> Result<(f64, f64)> {
    let (mut u4, mut u5) = (0., 1.);
    let (mut i1, mut i2, mut i3, mut i4) = (0, 0, 0, 0);
    if ux != 1. {
        (i1, i2) = bs.locate_u(ux, 0.);
        if uy != 0. {
            (i3, i4) = bs.locate_u(uy, 0.);
        }
    }
    let mut knots = bs.knots().to_vec();
    if i1 != i2 {
        knots.push(ux);
    }
    if !(i3 == i4 || i3 == 0) {
        knots.push(uy);
    }
    knots.sort_by(f64::total_cmp);
    let nk = knots.len() as i32;
    let knot = |i: i32| knots[(i - 1) as usize];

    let mut p = [herm[0], herm[0] + herm[1] / 3., herm[3] - herm[2] / 3., herm[3]];
    let mut dercas = false;
    if tol_poles != 0. {
        // Polemax: the first of the smallest and of the largest.
        let (mut min, mut max) = (0, 0);
        for i in 1..4 {
            if p[i] < p[min] {
                min = i;
            }
            if p[i] > p[max] {
                max = i;
            }
        }
        let (pole_min, pole_max) = (p[min], p[max]);
        if pole_max >= (1. / tol_poles) * pole_min || (pole_min == 0. && pole_max >= 1. / tol_poles) {
            if p[0] >= (1. / tol_poles) * p[3] || p[0] <= tol_poles * p[3] {
                return Err(Error::Construction("Hermit Impossible Tolerance"));
            }
            let mut shift = |by: &dyn Fn(f64) -> f64| p.iter_mut().for_each(|x| *x = by(*x));
            if max == 0 || max == 3 {
                shift(&|y| y - tol_poles * pole_max);
            } else if min == 0 || min == 3 {
                shift(&|y| y - (1. / tol_poles) * pole_min);
            } else {
                let (p0, p3) = (herm[0], herm[3]);
                if tol_poles * pole_max < p0 && tol_poles * pole_max < p3 {
                    shift(&|y| y - tol_poles * pole_max);
                } else if 1. / tol_poles * pole_min > p0 && 1. / tol_poles * pole_min > p3 {
                    shift(&|y| y - 1. / tol_poles * pole_min);
                } else if p0 != p3 {
                    let (small, large) = if p0 < p3 { (p0, p3) } else { (p3, p0) };
                    let a = (large / small).log10();
                    if *boucle == 2 {
                        shift(&|y| y - (large * 10f64.powf(-0.5 * tol_poles.log10() - a / 2.)));
                    } else if *boucle == 1 {
                        shift(&|y| y - (small * 10f64.powf(a / 2. + 0.5 * tol_poles.log10())));
                        dercas = true;
                    }
                }
            }
        }
    }
    if !(p[0] >= 0.) {
        p.iter_mut().for_each(|x| *x = -*x);
    }

    let locate = |u: f64| bsplclib::locate_parameter_flat(3, &knots, u, false, 1, nk);
    if p[1] < 0. && p[2] >= 0. {
        let mut us1 = p[0] / (p[0] - p[1]);
        if *boucle == 2 {
            us1 *= knot(2);
        }
        if *boucle == 1 && ux != 0. {
            us1 *= ux;
        }
        let (i, u) = locate(us1);
        u4 = if i < 2 { u } else { knot(i) };
    }
    if p[1] >= 0. && p[2] < 0. {
        let mut us2 = p[2] / (p[2] - p[3]);
        if *boucle == 2 {
            us2 = knot(nk - 1) + us2 * (1. - knot(nk - 1));
        }
        if *boucle == 1 && ux != 0. {
            us2 = uy + us2 * (1. - uy);
        }
        let (i, u) = locate(us2);
        u5 = if i >= nk - 1 { u } else { knot(i + 1) };
    }
    if dercas {
        *boucle += 1;
    }
    if p[1] < 0. && p[2] < 0. {
        let mut us1 = p[0] / (p[0] - p[1]);
        let mut us2 = p[2] / (p[2] - p[3]);
        if *boucle != 0 && ux != 0. {
            us1 *= ux;
            us2 = uy + us2 * (1. - uy);
        }
        // The C++ compares with the knots of the curve here, not with those that were added.
        let nb = bs.knots().len() as i32;
        let (i1, us1n) = locate(us1);
        if us2 <= us1 {
            if knot(i1) >= us2 {
                u4 = knot(i1);
            } else {
                let mut found = false;
                if i1 >= 2 {
                    u4 = knot(i1);
                    let (i3, us2n) = locate(us2);
                    us2 = us2n;
                    if i3 < nb - 1 {
                        u5 = knot(i3 + 1);
                        found = true;
                    }
                }
                if !found {
                    u4 = (us1n + us2) / 2.;
                }
            }
        } else {
            u4 = if i1 >= 2 { knot(i1) } else { us1n };
            let (i3, us2n) = locate(us2);
            u5 = if i3 < nb - 1 { knot(i3 + 1) } else { us2n };
        }
    }
    Ok((u4, u5))
}

fn insert_knots(bs: &mut BSplineCurve2d, u4: f64, u5: f64) -> Result<()> {
    if u4 != 0. {
        bs.insert_knot(u4, 1, 0.)?;
    }
    if u5 != 1. && u5 != u4 {
        bs.insert_knot(u5, 1, 0.)?;
    }
    Ok(())
}

/// Hermit::Solution: the function as the Y of a curve over 0..1.
pub fn solution<S: Spline>(bs: &S) -> Result<BSplineCurve2d> {
    const TOL_POLES: f64 = 0.000001;
    const TOL_KNOTS: f64 = 0.000001;
    let (mut uint1, mut uint2) = (0., 1.);
    let mut boucle = 1;
    let mut herm = hermite_coeff(bs)?;
    let poles = [herm[0], herm[0] + herm[1] / 3., herm[3] - herm[2] / 3., herm[3]].map(|y| Pnt2d::new(0., y));
    let mut bs1 = BSplineCurve2d::new(poles.to_vec(), vec![0., 1.], vec![4, 4], 3, false)?;
    let mut bs2 = bs1.clone();
    let conf = precision::confusion();
    let (upos1, upos2) = poly_test(&herm, bs, &mut 0, conf, 1., 0.)?;
    insert_knots(&mut bs2, upos1, upos2)?;
    let (ux, uy) = if upos1 != 0. {
        if upos2 != 1. {
            (if upos2 < upos1 { upos2 } else { upos1 }, if upos1 < upos2 { upos2 } else { upos1 })
        } else {
            (upos1, upos1)
        }
    } else {
        (upos2, upos2)
    };
    let ends = |c: &BSplineCurve2d| -> Result<[f64; 4]> {
        let n = c.nb_poles();
        let y = |i: i32| -> Result<f64> { Ok(c.pole(i)?.y()) };
        Ok([y(1)?, 3. * (y(2)? - y(1)?), 3. * (y(n)? - y(n - 1)?), y(n)?])
    };
    herm = ends(&bs2)?;
    let (mut utol1, mut utol2) = poly_test(&herm, bs, &mut boucle, TOL_POLES, ux, uy)?;
    insert_knots(&mut bs2, utol1, utol2)?;
    if boucle == 2 {
        herm = ends(&bs2)?;
        let ux = if utol1 == 0. {
            uint2 = utol2;
            uint2
        } else {
            uint1 = utol1;
            uint1
        };
        (utol1, utol2) = poly_test(&herm, bs, &mut boucle, TOL_POLES, ux, 0.)?;
        insert_knots(&mut bs2, utol1, utol2)?;
    }
    let (second, last_but_one) = (bs2.knot(2)?, bs2.knot(bs2.nb_knots() - 1)?);
    if second < TOL_KNOTS || last_but_one > 1. - TOL_KNOTS {
        return Err(Error::Construction("Hermit Impossible Tolerance"));
    }
    if upos2 == 1. && utol2 == 1. && uint2 == 1. {
        insert_knots(&mut bs1, second, 1.)?;
    } else if upos1 == 0. && utol1 == 0. && uint1 == 0. {
        insert_knots(&mut bs1, last_but_one, 1.)?;
    } else {
        insert_knots(&mut bs1, last_but_one, second)?;
    }
    // MovePoles
    let y = bs1.pole(1)?.y();
    for i in 3..=bs1.nb_poles() - 2 {
        let x = bs1.pole(i)?.x();
        bs1.set_pole(i, Pnt2d::new(x, y))?;
    }
    Ok(bs1)
}
