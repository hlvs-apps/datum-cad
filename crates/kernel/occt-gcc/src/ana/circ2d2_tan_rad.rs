// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2d2TanRad.

use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, cmax, cmin, dir2d, dir2d_xy, Arr1};
use occt_gp::{elclib, precision, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, XY};
use occt_intana::ana2d::AnaIntersection;

#[derive(Clone, Debug)]
pub struct Circ2d2TanRad {
    well_done: bool,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
}

impl Circ2d2TanRad {
    fn empty(n: i32) -> Circ2d2TanRad {
        Circ2d2TanRad {
            well_done: false,
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
        }
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, double Radius, double Tolerance)
    pub fn circ_circ(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(8);

        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut invers = false;
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut r2 = c2.radius();
        let mut rbid = 0.0;
        let mut signe = 0;
        let mut r3: f64;
        let mut dist: f64;
        let mut c: Arr1<Circ2d> = Arr1::new(8);
        c.set(1, c1)?;
        c.set(2, c2)?;
        let mut nbsol = 0;
        let mut center1 = *c1.location();
        let mut center2 = *c2.location();
        let mut center3: Pnt2d;
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else if c
            .at(2)?
            .location()
            .is_equal(c.at(1)?.location(), precision::confusion())
        {
            s.well_done = true;
        } else {
            let mut dir1 = dir2d_xy(c.at(2)?.location().xy() - c.at(1)?.location().xy());
            dist = center2.distance(&center1);
            if qualified1.is_enclosed() && qualified2.is_enclosed() {
                if radius * 2.0 - (r1 + r2 - dist).abs() > tol {
                    s.well_done = true;
                } else {
                    if dist - r1 - r2 > tol || tol < cmax(r1, r2) - dist - cmin(r1, r2) {
                        s.well_done = true;
                    } else if (dist - r1 - r2).abs() <= tol || (cmax(r1, r2) - dist - cmin(r1, r2)).abs() <= tol {
                        if (dist - r1 - r2).abs() <= tol {
                            rbid = r2 + (dist - r1 - r2) / 2.0;
                            signe = -1;
                        } else if (cmax(r1, r2) - dist - cmin(r1, r2)).abs() <= tol {
                            if r1 > r2 {
                                r3 = r2;
                            } else {
                                c2 = c1;
                                r3 = r1;
                            }
                            rbid = -r3 + (cmin(r1, r2) + dist - cmax(r1, r2)) / 2.0;
                            signe = 1;
                        }
                        let mut axe = Ax2d::new(Pnt2d::from_xy(center2.xy() - rbid * dir1.xy()), dirx);
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol
                            .set(1, Pnt2d::from_xy(center2.xy() + signe as f64 * r2 * dir1.xy()))?;
                        s.pnttg2sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                        s.well_done = true;
                        s.nbr_sol = 1;
                    } else {
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), (radius - r2).abs()))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosed() && qualified2.is_enclosing()
                || qualified1.is_enclosing() && qualified2.is_enclosed()
            {
                if qualified1.is_enclosing() {
                    r3 = r1;
                    c.set(1, c2)?;
                    r1 = r2;
                    c.set(2, c1)?;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    dir1.reverse();
                    // It is necessary to swap the resulting tangency points
                    invers = true;
                }
                if r2 - radius > tol
                    || tol < radius - r1
                    || tol > r1 - dist - r2
                    || (tol < radius * 2.0 - r1 - dist - r2 || tol < r1 + r2 - dist - radius * 2.0)
                {
                    s.well_done = true;
                } else if (r2 - radius).abs() <= tol || (r1 - radius).abs() <= tol {
                    if (r2 - radius).abs() <= tol {
                        c.set(2, c2)?;
                        r3 = r2;
                        s.the_same2.set(1, 1)?;
                        s.the_same1.set(1, 0)?;
                        s.pnttg1sol
                            .set(1, Pnt2d::from_xy(c.at(2)?.location().xy() + r3 * dir1.xy()))?;
                    } else if (radius - r1).abs() <= tol {
                        c.set(2, c1)?;
                        r3 = r1;
                        s.the_same1.set(1, 1)?;
                        s.the_same2.set(1, 0)?;
                        s.pnttg2sol
                            .set(1, Pnt2d::from_xy(c.at(2)?.location().xy() + r3 * dir1.xy()))?;
                    }
                    s.well_done = true;
                    s.nbr_sol = 1;
                    let mut axe = Ax2d::new(*c.at(2)?.location(), dirx);
                    s.cirsol.set(1, circ2d(&axe, radius))?;
                    s.qualifier1.set(1, qualified1.qualifier())?;
                    s.qualifier2.set(1, qualified2.qualifier())?;
                } else {
                    if (r2 + dist - r1).abs() <= tol || (radius * 2.0 - r1 - dist - r2).abs() < tol {
                        if (r2 + dist - r1).abs() <= tol {
                            signe = 1;
                        } else if (radius * 2.0 - r1 - dist - r2).abs() < tol {
                            signe = -1;
                        }
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut axe = Ax2d::new(
                            Pnt2d::from_xy(center1.xy() + signe as f64 * (r1 - radius) * dir1.xy()),
                            dirx,
                        );
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol
                            .set(1, Pnt2d::from_xy(center1.xy() + signe as f64 * r1 * dir1.xy()))?;
                        s.pnttg2sol.set(1, Pnt2d::from_xy(center2.xy() + r2 * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else {
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), (radius - r2).abs()))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosed() && qualified2.is_outside()
                || qualified1.is_outside() && qualified2.is_enclosed()
            {
                if qualified1.is_outside() {
                    c.set(2, c1)?;
                    c.set(1, c2)?;
                    r3 = r1;
                    r1 = r2;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    dir1.reverse();
                    // It is necessary to swap the resulting tangency points
                    invers = true;
                }
                if radius - r1 > tol
                    || dist - r2 - r1 > tol
                    || (r2 - dist - r1 + radius * 2.0 > tol || r1 - r2 - dist - radius * 2.0 > tol)
                {
                    s.well_done = true;
                } else {
                    if radius - r1 > 0.0 && (dist - r1 - r2).abs() <= tol
                        || (r1 - r2 + dist - radius * 2.0).abs() <= tol
                        || (r1 - r2 - dist - radius * 2.0).abs() <= tol
                        || (dist - r1 - r2).abs() <= tol
                    {
                        if (r1 - r2 + dist - radius * 2.0).abs() <= tol {
                            signe = -1;
                        } else {
                            signe = 1;
                            if radius - r1 > 0.0 && (dist - r1 - r2).abs() <= tol {
                                r2 = r1;
                            } else if (dist - r1 - r2).abs() <= tol {
                                r2 = r1;
                                if (r1 - radius).abs() <= tol {
                                    s.the_same1.set(1, 1)?;
                                }
                            }
                        }
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut axe = Ax2d::new(
                            Pnt2d::from_xy(center1.xy() + signe as f64 * (r1 - radius) * dir1.xy()),
                            dirx,
                        );
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol
                            .set(1, Pnt2d::from_xy(center1.xy() + signe as f64 * r1 * dir1.xy()))?;
                        s.pnttg2sol
                            .set(1, Pnt2d::from_xy(center2.xy() + signe as f64 * r2 * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else {
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosed() && qualified2.is_unqualified()
                || qualified1.is_unqualified() && qualified2.is_enclosed()
            {
                if qualified1.is_unqualified() {
                    c.set(1, c2)?;
                    c.set(2, c1)?;
                    r3 = r1;
                    r1 = r2;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    dir1.reverse();
                    // It is necessary to swap the resulting tangency points
                    invers = true;
                }
                if radius - r1 > tol || dist - r2 - r1 > tol {
                    s.well_done = true;
                } else {
                    if (dist - r2 - r1).abs() <= tol || (radius - r1).abs() <= tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut ax = Ax2d::new(Pnt2d::from_xy(center1.xy() + (r1 - radius) * dir1.xy()), dirx);
                        s.cirsol.set(1, circ2d(&ax, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg2sol
                            .set(1, Pnt2d::from_xy(center1.xy() + (dist - r2) * dir1.xy()))?;
                        s.the_same2.set(1, 0)?;
                        if (radius - r1).abs() > 0.0 {
                            s.the_same1.set(1, 1)?;
                        } else {
                            s.the_same1.set(1, 0)?;
                            s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                        }
                    } else {
                        c.set(3, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(4, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), (radius - r2).abs()))?;
                        nbsol = 2;
                    }
                }
            } else if qualified1.is_enclosing() && qualified2.is_enclosing() {
                if tol < cmax(r1, r2) - radius
                    || tol < cmax(r1, r2) - dist - cmin(r1, r2)
                    || dist + r1 + r2 - radius * 2.0 > tol
                {
                    s.well_done = true;
                } else {
                    if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() <= tol || (r1 + r2 + dist - 2.0 * radius).abs() <= tol
                    {
                        if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() <= tol {
                            signe = 1;
                        } else {
                            signe = -1;
                        }
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut axe = Ax2d::new(
                            Pnt2d::from_xy(center1.xy() + signe as f64 * (r1 - radius) * dir1.xy()),
                            dirx,
                        );
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                        s.pnttg2sol
                            .set(1, Pnt2d::from_xy(center2.xy() + signe as f64 * r2 * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else if (radius - cmax(r1, r2)).abs() <= tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        if r1 > r2 {
                            c.set(1, c1)?;
                            c.set(2, c2)?;
                            s.the_same1.set(1, 1)?;
                            s.the_same2.set(1, 0)?;
                            s.pnttg2sol
                                .set(1, Pnt2d::from_xy(center1.xy() + (dist + r2) * dir1.xy()))?;
                        } else {
                            c.set(1, c2)?;
                            c.set(2, c1)?;
                            s.the_same1.set(1, 0)?;
                            s.the_same2.set(1, 1)?;
                            s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() - r1 * dir1.xy()))?;
                        }
                        let mut axe = Ax2d::new(*c.at(1)?.location(), dirx);
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                    } else {
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), (radius - r2).abs()))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosing() && qualified2.is_outside()
                || qualified1.is_outside() && qualified2.is_enclosing()
            {
                if qualified1.is_outside() {
                    c.set(1, c2)?;
                    c.set(2, c1)?;
                    r3 = r1;
                    r1 = r2;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    dir1.reverse();
                    // It is necessary to swap the resulting tangency points
                    invers = true;
                }
                if r1 - radius > tol || tol < r1 + r2 - dist || dist - r2 + r1 - radius * 2.0 > tol {
                    s.well_done = true;
                } else if (r1 - radius).abs() <= tol
                    || (r1 + r2 - dist).abs() <= tol
                    || (dist - r2 + r1 - radius * 2.0).abs() <= tol
                {
                    s.well_done = true;
                    s.nbr_sol = 1;
                    if (r1 - radius).abs() <= tol || (r1 + r2 - dist).abs() <= tol {
                        s.the_same1.set(1, 1)?;
                    } else {
                        s.the_same1.set(1, 0)?;
                    }
                    s.the_same2.set(1, 0)?;
                    let mut axe = Ax2d::new(Pnt2d::from_xy(center1.xy() + (r1 - radius) * dir1.xy()), dirx);
                    s.cirsol.set(1, circ2d(&axe, radius))?;
                    s.qualifier1.set(1, qualified1.qualifier())?;
                    s.qualifier2.set(1, qualified2.qualifier())?;
                    s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() - r1 * dir1.xy()))?;
                    s.pnttg2sol
                        .set(1, Pnt2d::from_xy(center1.xy() + (dist - r2) * dir1.xy()))?;
                } else {
                    c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                    c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                    nbsol = 1;
                }
            } else if qualified1.is_enclosing() && qualified2.is_unqualified()
                || qualified1.is_unqualified() && qualified2.is_enclosing()
            {
                if qualified1.is_unqualified() {
                    c.set(1, c2)?;
                    c.set(2, c1)?;
                    r3 = r1;
                    r1 = r2;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    invers = true;
                    dir1.reverse();
                }
                if tol < r1 - dist - r2 || r1 - radius > tol {
                    s.well_done = true;
                } else if (r1 - radius).abs() <= tol || (r1 - dist - r2).abs() > 0.0 {
                    if (r1 - radius).abs() <= tol {
                        s.the_same1.set(1, 1)?;
                        if (radius - r2).abs() <= tol && center1.distance(&center2) <= tol {
                            s.the_same2.set(1, 1)?;
                        }
                    } else if (r1 - dist - r2).abs() > 0.0 {
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    }
                    s.well_done = true;
                    s.nbr_sol = 1;
                    let mut axe = Ax2d::new(Pnt2d::from_xy(center1.xy() + (radius - r1) * dir1.xy()), dirx);
                    s.cirsol.set(1, circ2d(&axe, radius))?;
                    s.qualifier1.set(1, qualified1.qualifier())?;
                    s.qualifier2.set(1, qualified2.qualifier())?;
                    s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                    s.pnttg2sol
                        .set(1, Pnt2d::from_xy(center1.xy() + (dist + r2) * dir1.xy()))?;
                } else {
                    c.set(3, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                    c.set(4, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                    c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r1).abs()))?;
                    c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), (radius - r2).abs()))?;
                    nbsol = 2;
                }
            } else if qualified1.is_outside() && qualified2.is_outside() {
                if tol < cmax(r1, r2) - dist - cmin(r1, r2) {
                    s.well_done = true;
                } else if dist - r1 - r2 - radius * 2.0 > tol {
                    s.well_done = true;
                } else {
                    if (dist + cmin(r1, r2) - cmax(r1, r2)).abs() <= tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        if r1 < r2 {
                            signe = -1;
                        } else {
                            signe = 1;
                        }
                        let mut axe = Ax2d::new(
                            Pnt2d::from_xy(center1.xy() + signe as f64 * (radius + r1) * dir1.xy()),
                            dirx,
                        );
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol
                            .set(1, Pnt2d::from_xy(center1.xy() + signe as f64 * r1 * dir1.xy()))?;
                        s.pnttg2sol.set(1, s.pnttg1sol.at(1)?)?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else if (dist - r1 - r2 - radius * 2.0).abs() <= tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut ax = Ax2d::new(Pnt2d::from_xy(center1.xy() + (r1 + radius) * dir1.xy()), dirx);
                        s.cirsol.set(1, circ2d(&ax, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                        s.pnttg2sol.set(1, Pnt2d::from_xy(center2.xy() - r2 * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else {
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), radius + r1))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_outside() && qualified2.is_unqualified()
                || qualified1.is_unqualified() && qualified2.is_outside()
            {
                if qualified1.is_unqualified() {
                    c.set(1, c2)?;
                    r3 = r1;
                    r1 = r2;
                    c.set(2, c1)?;
                    r2 = r3;
                    center3 = center1;
                    center1 = center2;
                    center2 = center3;
                    dir1.reverse();
                    // It is necessary to swap the resulting tangency points
                    invers = true;
                }
                if tol < r1 - dist - r2 {
                    s.well_done = true;
                } else if tol < r2 - dist - r1 && tol < radius * 2.0 - r2 - dist + r1 {
                    s.well_done = true;
                } else if dist - r1 - r2 > tol && tol < dist - r1 - r2 - radius * 2.0 {
                    s.well_done = true;
                } else {
                    if (r1 - r2 - dist).abs() <= tol
                        || (dist - r1 - r2).abs() <= tol && (radius * 2.0 - dist + r1 + r2).abs() <= tol
                        || (dist + r1 - r2).abs() <= tol && (r2 + dist - r1 - radius * 2.0).abs() <= tol
                    {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        let mut axe = Ax2d::new(Pnt2d::from_xy(center1.xy() + (radius + r1) * dir1.xy()), dirx);
                        s.cirsol.set(1, circ2d(&axe, radius))?;
                        s.qualifier1.set(1, qualified1.qualifier())?;
                        s.qualifier2.set(1, qualified2.qualifier())?;
                        s.pnttg1sol.set(1, Pnt2d::from_xy(center1.xy() + r1 * dir1.xy()))?;
                        s.pnttg2sol
                            .set(1, Pnt2d::from_xy(center1.xy() + (dist + r2) * dir1.xy()))?;
                        s.the_same1.set(1, 0)?;
                        s.the_same2.set(1, 0)?;
                    } else {
                        c.set(3, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), radius + r1))?;
                        c.set(4, circ2d(&Ax2d::new(*c.at(2)?.location(), dirx), radius + r2))?;
                        c.set(1, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), radius + r1))?;
                        c.set(2, circ2d(&Ax2d::new(*c.at(1)?.location(), dirx), (radius - r2).abs()))?;
                        nbsol = 2;
                    }
                }
            } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                if dist - r1 - r2 > tol && tol < dist - r1 - r2 - radius * 2.0 {
                    s.well_done = true;
                } else if cmax(r1, r2) - dist - cmin(r1, r2) > tol
                    && cmax(r1, r2) - dist - cmin(r1, r2) - radius * 2.0 > tol
                {
                    s.well_done = true;
                } else {
                    let mut p3 = cmax(r1, r2) - cmin(r1, r2) - dist - radius * 2.0;
                    let mut p4 = dist - r1 - r2;
                    let mut p5 = radius * 2.0 - dist + r1 + r2;
                    if p3 > 0.0 {
                        dist = cmax(r1, r2) - cmin(r1, r2) - radius * 2.0;
                    } else if p4 > 0.0 && p5 < 0.0 {
                        r1 = dist - r2 - radius * 2.0;
                    }
                    c.set(1, circ2d(&Ax2d::new(center1, dirx), (radius - r1).abs()))?;
                    c.set(2, circ2d(&Ax2d::new(center2, dirx), (radius - r2).abs()))?;
                    c.set(3, circ2d(&Ax2d::new(center1, dirx), (radius - r1).abs()))?;
                    c.set(4, circ2d(&Ax2d::new(center2, dirx), radius + r2))?;
                    c.set(5, circ2d(&Ax2d::new(center1, dirx), radius + r1))?;
                    c.set(6, circ2d(&Ax2d::new(center2, dirx), (radius - r2).abs()))?;
                    c.set(7, circ2d(&Ax2d::new(center1, dirx), radius + r1))?;
                    c.set(8, circ2d(&Ax2d::new(center2, dirx), radius + r2))?;
                    nbsol = 4;
                }
            }
            if nbsol > 0 {
                for j in 1..=nbsol {
                    let mut intp = AnaIntersection::circ_circ(&c.at(2 * j - 1)?, &c.at(2 * j)?);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for i in 1..=intp.nb_points()? {
                                s.nbr_sol += 1;
                                let mut center = *intp.point(i)?.value();
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                dir1 = dir2d_xy(center.xy() - center1.xy());
                                let mut dir2 = dir2d_xy(center.xy() - center2.xy());
                                let mut distcc1 = center.distance(&center1);
                                let mut distcc2 = center.distance(&center2);
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if (distcc1 + radius - r1).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc1 - r1 - radius).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                if !qualified2.is_unqualified() {
                                    s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                } else if (distcc2 + radius - r2).abs() < tol {
                                    s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc2 - r2 - radius).abs() < tol {
                                    s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                if center.distance(&center1) > r1 && radius < center.distance(&center1) + r1 {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir1.xy()))?;
                                } else if center.distance(&center1) < r1 && radius < r1 {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dir1.xy()))?;
                                } else {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir1.xy()))?;
                                }
                                if center.distance(&center2) > r2 && radius < center.distance(&center2) + r2 {
                                    s.pnttg2sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir2.xy()))?;
                                } else if center.distance(&center2) < r2 && radius < r2 {
                                    s.pnttg2sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dir2.xy()))?;
                                } else {
                                    s.pnttg2sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir2.xy()))?;
                                }
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        // Swapping of resulting tangency points if necessary
        if invers {
            let mut psav: Pnt2d;
            for i in 1..=s.nbr_sol {
                psav = s.pnttg1sol.at(i)?;
                s.pnttg1sol.set(i, s.pnttg2sol.at(i)?)?;
                s.pnttg2sol.set(i, psav)?;
            }
        }
        // Calculation of parameters of tangency points
        for i in 1..=s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            if s.the_same1.at(i)? == 0 {
                s.pararg1.set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(i)?))?;
            }
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            if s.the_same2.at(i)? == 0 {
                s.pararg2.set(i, elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(i)?))?;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, double Radius, double Tolerance)
    pub fn circ_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(8);

        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        s.nbr_sol = 0;
        s.well_done = false;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut i: i32;
        i = 1;
        while i <= 8 {
            s.the_same2.set(i, 0)?;
            i += 1;
        }
        let mut ncote1 = 0;
        let mut ncote2 = 0;
        let mut nbsol = 0;
        let mut cote = 0.0;
        let mut ccote = 0.0;
        let mut cote1: Arr1<f64> = Arr1::new(3);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut xdir = l2.direction().x();
        let mut ydir = l2.direction().y();
        let mut norm_l2 = dir2d(-ydir, xdir);
        let mut lxloc = l2.location().x();
        let mut lyloc = l2.location().y();
        let mut cxloc = c1.location().x();
        let mut cyloc = c1.location().y();
        let mut r1 = c1.radius();
        let mut center1 = Pnt2d::new(cxloc, cyloc);
        let mut origin2 = Pnt2d::new(lxloc, lyloc);
        let mut dist = radius * 2.0 + r1;
        let mut distance = l2.distance(&center1);
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if distance - dist > tol {
                s.well_done = true;
            } else if qualified1.is_enclosed() {
                if qualified2.is_enclosed() {
                    if distance - r1 > tol {
                        s.well_done = true;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0
                        && radius * 2.0 - r1 + distance > tol
                        || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && radius * 2.0 - r1 - distance > tol
                        || radius - r1 > tol
                    {
                        s.well_done = true;
                    } else {
                        if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && radius * 2.0 > r1 - distance
                            || (distance - r1).abs() < tol
                            || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0
                                && radius * 2.0 > r1 + distance + tol
                        {
                            cote = 1.0;
                            nbsol = 3;
                            ccote = 1.0;
                        } else {
                            ncote1 = 1;
                            ncote2 = 1;
                            cote1.set(1, r1 - radius)?;
                            cote2.set(1, 1.0)?;
                            nbsol = 1;
                        }
                    }
                } else if qualified2.is_outside() {
                    if distance > r1 + tol {
                        s.well_done = true;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0
                        && radius * 2.0 - r1 + distance > tol
                        || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && radius * 2.0 - r1 - distance > tol
                        || radius - r1 > tol
                    {
                        s.well_done = true;
                    } else {
                        if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && radius * 2.0 > r1 - distance
                            || (r1 - radius).abs() < tol
                            || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && radius * 2.0 > r1 + distance
                            || (distance - r1).abs() < tol
                        {
                            cote = -1.0;
                            nbsol = 3;
                            ccote = 1.0;
                        } else {
                            ncote1 = 1;
                            ncote2 = 1;
                            cote1.set(1, r1 - radius)?;
                            cote2.set(1, -1.0)?;
                            nbsol = 1;
                        }
                    }
                } else if qualified2.is_unqualified() {
                    if distance - r1 > tol || radius * 2.0 - r1 - distance > tol || radius - r1 > tol {
                        s.well_done = true;
                    } else if distance > r1 {
                        if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                            cote = 1.0;
                        } else {
                            cote = -1.0;
                            nbsol = 3;
                        }
                        nbsol = 3;
                        ccote = 1.0;
                    } else {
                        ncote1 = 1;
                        ncote2 = 2;
                        cote1.set(1, r1 - radius)?;
                        cote2.set(1, 1.0)?;
                        cote2.set(2, -1.0)?;
                        nbsol = 1;
                    }
                }
                if nbsol == 3 {}
            } else if qualified1.is_enclosing() {
                if qualified2.is_enclosed() {
                    if distance < r1 - tol
                        || radius < r1 - tol
                        || radius * 2.0 < distance + r1 - tol
                        || tol < r1 - radius
                        || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0
                    {
                        s.well_done = true;
                    } else if distance < r1 || radius < r1 || radius * 2.0 < distance + r1 {
                        cote = 1.0;
                        ccote = 1.0;
                        nbsol = 3;
                    } else {
                        ncote1 = 1;
                        ncote2 = 1;
                        cote1.set(1, radius - r1)?;
                        cote2.set(1, 1.0)?;
                        nbsol = 1;
                    }
                } else if qualified2.is_outside() {
                    if tol < r1 - distance
                        || tol < distance + r1 - radius * 2.0
                        || tol < r1 - radius
                        || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0
                    {
                        s.well_done = true;
                    } else if distance < r1 || radius * 2.0 < distance + r1 || radius < r1 {
                        cote = -1.0;
                        ccote = -1.0;
                        nbsol = 3;
                    } else {
                        ncote1 = 1;
                        ncote2 = 1;
                        cote1.set(1, radius - r1)?;
                        cote2.set(1, -1.0)?;
                        nbsol = 1;
                    }
                } else if qualified2.is_unqualified() {
                    if distance < r1 - tol || radius * 2.0 < distance + r1 - tol || radius < r1 - tol {
                        s.well_done = true;
                    } else if distance < r1 || radius * 2.0 < distance + r1 {
                        if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                            cote = 1.0;
                            ccote = 1.0;
                            nbsol = 3;
                        } else {
                            ccote = -1.0;
                            cote = -1.0;
                            nbsol = 3;
                        }
                    } else {
                        ncote1 = 1;
                        ncote2 = 2;
                        cote1.set(1, radius - r1)?;
                        cote2.set(1, 1.0)?;
                        cote2.set(2, -1.0)?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_outside() && qualified2.is_enclosed() {
                if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 + tol
                    || distance > r1 + radius * 2.0 + tol
                {
                    s.well_done = true;
                } else {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 {
                        cote = 1.0;
                        nbsol = 2;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 + 2.0 * radius {
                        cote = -1.0;
                        nbsol = 2;
                    } else {
                        ncote1 = 1;
                        ncote2 = 1;
                        cote1.set(1, radius + r1)?;
                        cote2.set(1, 1.0)?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_outside() && qualified2.is_outside() {
                if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 + tol
                    || distance > r1 + radius * 2.0 + tol
                {
                    s.well_done = true;
                } else {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 {
                        cote = -1.0;
                        nbsol = 2;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 + 2.0 * radius {
                        cote = 1.0;
                        nbsol = 2;
                    } else {
                        ncote1 = 1;
                        ncote2 = 1;
                        cote1.set(1, radius + r1)?;
                        cote2.set(1, -1.0)?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_outside() && qualified2.is_unqualified() {
                if distance > radius * 2.0 + r1 + tol {
                    s.well_done = true;
                } else if distance > radius * 2.0 + r1 {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                        cote = 1.0;
                    } else {
                        cote = -1.0;
                    }
                    nbsol = 4;
                } else {
                    ncote1 = 1;
                    ncote2 = 2;
                    cote1.set(1, radius + r1)?;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                    nbsol = 1;
                }
            } else if qualified1.is_unqualified() && qualified2.is_enclosed() {
                if distance > r1 + radius * 2.0 + tol
                    || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 + tol
                {
                    s.well_done = true;
                } else {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 {
                        cote = 1.0;
                        nbsol = 2;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 + 2.0 * radius {
                        cote = -1.0;
                        nbsol = 2;
                    } else {
                        ncote1 = 2;
                        ncote2 = 1;
                        cote1.set(1, (radius - r1).abs())?;
                        cote1.set(2, radius + r1)?;
                        cote2.set(1, 1.0)?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_unqualified() && qualified2.is_outside() {
                if distance > r1 + radius * 2.0 + tol
                    || -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 + tol
                {
                    s.well_done = true;
                } else {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 && distance > r1 {
                        cote = -1.0;
                        nbsol = 2;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 && distance > r1 + 2.0 * radius {
                        cote = 1.0;
                        nbsol = 2;
                    } else {
                        ncote1 = 2;
                        ncote2 = 1;
                        cote1.set(1, (radius - r1).abs())?;
                        cote1.set(2, radius + r1)?;
                        cote2.set(1, -1.0)?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                if distance > r1 + radius * 2.0 + tol {
                    s.well_done = true;
                } else if distance > r1 + radius * 2.0 {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                        cote = -1.0;
                    } else {
                        cote = 1.0;
                    }
                    nbsol = 4;
                } else {
                    ncote1 = 2;
                    ncote2 = 2;
                    cote1.set(1, (radius - r1).abs())?;
                    cote1.set(2, radius + r1)?;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                    nbsol = 1;
                }
            }
            if nbsol == 1 {
                for jcote1 in 1..=ncote1 {
                    for jcote2 in 1..=ncote2 {
                        if cote1.at(jcote1)? < tol {
                            continue;
                        }
                        let mut cirint = circ2d(&Ax2d::new(center1, dirx), cote1.at(jcote1)?);
                        let mut linint = Lin2d::new(
                            Pnt2d::new(
                                lxloc - cote2.at(jcote2)? * ydir * radius,
                                lyloc + cote2.at(jcote2)? * xdir * radius,
                            ),
                            *l2.direction(),
                        );
                        let mut intp = AnaIntersection::lin_circ(&linint, &cirint);
                        if intp.is_done() {
                            if !intp.is_empty()? {
                                i = 1;
                                while i <= intp.nb_points()? {
                                    s.nbr_sol += 1;
                                    let mut center = *intp.point(i)?.value();
                                    let mut axe = Ax2d::new(center, dirx);
                                    s.cirsol.set(s.nbr_sol, circ2d(&axe, radius))?;
                                    let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                    let mut distcc1 = center.distance(&center1);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if dc2.dot(&norm_l2) > 0.0 {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    if radius < r1 && center.distance(&center1) <= r1 {
                                        s.pnttg1sol.set(
                                            s.nbr_sol,
                                            Pnt2d::from_xy(
                                                center.xy() + radius * dir2d_xy(center.xy() - center1.xy()).xy(),
                                            ),
                                        )?;
                                    } else {
                                        s.pnttg1sol.set(
                                            s.nbr_sol,
                                            Pnt2d::from_xy(
                                                center.xy() - radius * dir2d_xy(center.xy() - center1.xy()).xy(),
                                            ),
                                        )?;
                                    }
                                    s.pnttg2sol.set(
                                        s.nbr_sol,
                                        Pnt2d::from_xy(center.xy() + cote2.at(jcote2)? * radius * XY::new(ydir, -xdir)),
                                    )?;
                                    i += 1;
                                }
                            }
                            s.well_done = true;
                        }
                    }
                }
            } else if nbsol == 2 {
                let mut cen = Pnt2d::from_xy(center1.xy() + cote * (r1 + radius) * XY::new(-ydir, xdir));
                let mut axe = Ax2d::new(cen, dirx);
                s.cirsol.set(1, circ2d(&axe, radius))?;
                s.well_done = true;
                s.nbr_sol = 1;
                s.the_same1.set(1, 0)?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                s.qualifier2.set(1, qualified2.qualifier())?;
                s.pnttg1sol
                    .set(1, Pnt2d::from_xy(cen.xy() + cote * radius * XY::new(ydir, -xdir)))?;
                s.pnttg2sol
                    .set(1, Pnt2d::from_xy(cen.xy() + radius * XY::new(ydir, -xdir)))?;
            } else if nbsol == 3 {
                s.well_done = true;
                s.nbr_sol = 1;
                let mut cen = Pnt2d::from_xy(center1.xy() + cote * (r1 - radius) * XY::new(ydir, -xdir));
                let mut axe = Ax2d::new(cen, dirx);
                s.cirsol.set(1, circ2d(&axe, radius))?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                s.qualifier2.set(1, qualified2.qualifier())?;
                s.pnttg2sol
                    .set(1, Pnt2d::from_xy(cen.xy() + cote * radius * XY::new(ydir, -xdir)))?;
                if (r1 - radius).abs() > 0.0 {
                    s.pnttg1sol
                        .set(1, Pnt2d::from_xy(cen.xy() + ccote * radius * XY::new(ydir, -xdir)))?;
                } else {
                    s.the_same1.set(1, 1)?;
                }
            } else if nbsol == 4 {
                let mut cent = Pnt2d::from_xy(center1.xy() + cote * (r1 + radius) * XY::new(-ydir, xdir));
                let mut axe = Ax2d::new(cent, dirx);
                s.cirsol.set(1, circ2d(&axe, radius))?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                s.qualifier2.set(1, qualified2.qualifier())?;
                s.well_done = true;
                s.nbr_sol = 1;
                s.the_same1.set(1, 0)?;
                s.pnttg1sol
                    .set(1, Pnt2d::from_xy(cent.xy() + cote * radius * XY::new(ydir, -xdir)))?;
                s.pnttg2sol
                    .set(1, Pnt2d::from_xy(cent.xy() + cote * radius * XY::new(-ydir, xdir)))?;
            }
        }
        i = 1;
        while i <= s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            if s.the_same1.at(i)? == 0 {
                s.pararg1.set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(i)?))?;
            }
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg2.set(i, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(i)?))?;
            i += 1;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Point2, double Radius, double Tolerance)
    pub fn circ_pnt(qualified1: &QualifiedCirc, point2: &Pnt2d, radius: f64, tolerance: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(4);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        s.well_done = false;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut i: i32;
        i = 1;
        while i <= 4 {
            s.the_same1.set(i, 0)?;
            s.the_same2.set(i, 0)?;
            i += 1;
        }
        let mut deport = 0.0;
        let mut signe = 0;
        let mut nbsol = 0;
        let mut c1 = qualified1.qualified();
        let mut c: Arr1<Circ2d> = Arr1::new(4);
        let mut r1 = c1.radius();
        let mut distance = c1.location().distance(point2);
        let mut dispc1 = c1.distance(point2);
        let mut dir1 = dir2d_xy(point2.xy() - c1.location().xy());
        let mut center1 = *c1.location();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if dispc1 - radius * 2.0 > tol {
                s.well_done = true;
            } else if qualified1.is_enclosed() {
                if distance - r1 > tol || radius - r1 > tol {
                    s.well_done = true;
                } else {
                    if (distance - r1).abs() < tol {
                        nbsol = -1;
                        deport = r1 - radius;
                        signe = 1;
                    } else {
                        c.set(1, circ2d(&c1.x_axis(), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosing() {
                if tol < r1 - distance || tol < r1 - radius {
                    s.well_done = true;
                } else {
                    if (distance - r1).abs() < tol {
                        nbsol = -1;
                        deport = r1 - radius;
                        signe = 1;
                    } else {
                        c.set(1, circ2d(&c1.x_axis(), (radius - r1).abs()))?;
                        c.set(2, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_outside() {
                if tol < r1 - distance {
                    s.well_done = true;
                } else if (distance - r1).abs() < tol || (dispc1 - radius * 2.0).abs() < tol {
                    nbsol = -1;
                    deport = r1 + radius;
                    signe = -1;
                } else {
                    c.set(1, circ2d(&c1.x_axis(), radius + r1))?;
                    c.set(2, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                    nbsol = 1;
                }
            } else if qualified1.is_unqualified() {
                if (dispc1 - radius * 2.0).abs() < tol {
                    s.well_done = true;
                    let mut center = Pnt2d::from_xy(center1.xy() + (distance - radius) * dir1.xy());
                    s.cirsol.set(1, circ2d(&Ax2d::new(center, dirx), radius))?;
                    if (center.distance(&center1) - r1).abs() < tol {
                        s.qualifier1.set(1, Position::Enclosed)?;
                    } else {
                        s.qualifier1.set(1, Position::Outside)?;
                    }
                    s.qualifier2.set(1, Position::NoQualifier)?;
                    s.pnttg1sol.set(1, Pnt2d::from_xy(center.xy() - radius * dir1.xy()))?;
                    s.pnttg2sol.set(1, *point2)?;
                    s.well_done = true;
                    s.nbr_sol = 1;
                } else if (r1 - radius).abs() < tol && (distance - r1).abs() < tol {
                    s.cirsol.set(1, c1)?;
                    s.qualifier1.set(1, Position::Unqualified)?;
                    s.qualifier2.set(1, Position::NoQualifier)?;
                    s.the_same1.set(1, 1)?;
                    s.pnttg2sol.set(1, *point2)?;
                    s.well_done = true;
                    s.nbr_sol = 1;
                    c.set(1, circ2d(&c1.x_axis(), radius + r1))?;
                    c.set(2, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                    nbsol = 1;
                } else {
                    c.set(1, circ2d(&c1.x_axis(), (radius - r1).abs()))?;
                    c.set(2, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                    c.set(3, circ2d(&c1.x_axis(), radius + r1))?;
                    c.set(4, circ2d(&Ax2d::new(*point2, dirx), radius))?;
                    nbsol = 2;
                }
            }
            if nbsol > 0 {
                for j in 1..=nbsol {
                    let mut intp = AnaIntersection::circ_circ(&c.at(2 * j - 1)?, &c.at(2 * j)?);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            i = 1;
                            while i <= intp.nb_points()? {
                                s.nbr_sol += 1;
                                let mut center = *intp.point(i)?.value();
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut distcc1 = center1.distance(&center);
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if (distcc1 + radius - r1).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc1 - r1 - radius).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                dir1 = dir2d_xy(center.xy() - center1.xy());
                                if center.distance(&center1) > c1.radius()
                                    && radius < center.distance(&center1) + c1.radius()
                                {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir1.xy()))?;
                                } else if center.distance(&center1) < c1.radius() && radius < c1.radius() {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dir1.xy()))?;
                                } else {
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir1.xy()))?;
                                }
                                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                i += 1;
                            }
                        }
                        s.well_done = true;
                    }
                }
            } else if nbsol < 0 {
                let mut center = Pnt2d::from_xy(center1.xy() + deport * dir1.xy());
                s.cirsol.set(1, circ2d(&Ax2d::new(center, dirx), radius))?;
                s.qualifier1.set(1, qualified1.qualifier())?;
                s.qualifier2.set(1, Position::NoQualifier)?;
                if deport.abs() <= tol && (radius - r1).abs() <= tol {
                    s.the_same1.set(1, 1)?;
                } else {
                    s.pnttg1sol
                        .set(1, Pnt2d::from_xy(center.xy() + signe as f64 * radius * dir1.xy()))?;
                }
                s.pnttg2sol.set(1, *point2)?;
                s.well_done = true;
                s.nbr_sol = 1;
            }
        }
        i = 1;
        while i <= s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            if s.the_same1.at(i)? == 0 {
                s.pararg1.set(i, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(i)?))?;
            }
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg2.set(i, 0.0)?;
            i += 1;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(GccEnt_QualifiedLin Qualified1, gp_Pnt2d Point2, double Radius, double Tolerance)
    pub fn lin_pnt(qualified1: &QualifiedLin, point2: &Pnt2d, radius: f64, tolerance: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(2);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        s.well_done = false;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut nbsol = 0;
        let mut nbcote = 0;
        let mut cote: Arr1<f64> = Arr1::new(2);
        let mut l1 = qualified1.qualified();
        let mut displ1 = l1.distance(point2);
        let mut xdir = l1.direction().x();
        let mut ydir = l1.direction().y();
        let mut lxloc = l1.location().x();
        let mut lyloc = l1.location().y();
        let mut origin1 = Pnt2d::new(lxloc, lyloc);
        let mut norm_l1 = dir2d(-ydir, xdir);
        let mut cxloc = point2.x();
        let mut cyloc = point2.y();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if displ1 - radius * 2.0 > tol {
                s.well_done = true;
            } else if qualified1.is_enclosed() {
                if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 {
                    s.well_done = true;
                } else {
                    if displ1 - radius * 2.0 > 0.0 {
                        nbsol = 2;
                        s.nbr_sol = 1;
                        nbcote = 1;
                        cote.set(1, 1.0)?;
                    } else {
                        nbsol = 1;
                        nbcote = 1;
                        cote.set(1, 1.0)?;
                    }
                }
            } else if qualified1.is_outside() {
                if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                    s.well_done = true;
                } else {
                    if displ1 - radius * 2.0 > 0.0 {
                        nbsol = 2;
                        nbcote = 1;
                        cote.set(1, -1.0)?;
                    } else {
                        nbsol = 1;
                        nbcote = 1;
                        cote.set(1, -1.0)?;
                    }
                }
            } else if qualified1.is_unqualified() {
                if displ1 - radius * 2.0 > 0.0 {
                    if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) > 0.0 {
                        nbsol = 2;
                        nbcote = 1;
                        cote.set(1, 1.0)?;
                    } else if -ydir * (cxloc - lxloc) + xdir * (cyloc - lyloc) < 0.0 {
                        nbsol = 2;
                        nbcote = 1;
                        cote.set(1, -1.0)?;
                    }
                } else {
                    nbsol = 1;
                    nbcote = 2;
                    cote.set(1, 1.0)?;
                    cote.set(2, -1.0)?;
                }
            }
            if nbsol == 1 {
                if displ1 < 1e-10 {
                    // Particular case when Point2 is on the line
                    // Construct two solutions directly
                    for jcote in 1..=nbcote {
                        s.nbr_sol += 1;
                        let mut center = Pnt2d::new(
                            cxloc - cote.at(jcote)? * ydir * radius,
                            cyloc + cote.at(jcote)? * xdir * radius,
                        );
                        s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                        s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                        if !qualified1.is_unqualified() {
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                        } else if cote.at(jcote)? > 0.0 {
                            s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                        } else {
                            s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                        }
                        s.the_same1.set(s.nbr_sol, 0)?;
                        s.the_same2.set(s.nbr_sol, 0)?;
                        s.pnttg1sol.set(s.nbr_sol, *point2)?;
                        s.pnttg2sol.set(s.nbr_sol, *point2)?;
                    }
                    s.well_done = true;
                } else {
                    let mut cirint = circ2d(&Ax2d::new(*point2, dirx), radius);
                    for jcote in 1..=nbcote {
                        let mut linint = Lin2d::new(
                            Pnt2d::new(
                                lxloc - cote.at(jcote)? * ydir * radius,
                                lyloc + cote.at(jcote)? * xdir * radius,
                            ),
                            *l1.direction(),
                        );
                        let mut intp = AnaIntersection::lin_circ(&linint, &cirint);
                        if intp.is_done() {
                            if !intp.is_empty()? {
                                let mut i = 1;
                                while i <= intp.nb_points()? && s.nbr_sol < 2 {
                                    s.nbr_sol += 1;
                                    let mut center = *intp.point(i)?.value();
                                    s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                    let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                    s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if dc1.dot(&norm_l1) > 0.0 {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    s.pnttg1sol.set(
                                        s.nbr_sol,
                                        Pnt2d::from_xy(center.xy() + cote.at(jcote)? * radius * XY::new(ydir, -xdir)),
                                    )?;
                                    s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                    i += 1;
                                }
                            }
                            s.well_done = true;
                        }
                    }
                }
            } else if nbsol == 2 {
                let mut center = Pnt2d::from_xy(point2.xy() + cote.at(1)? * radius * XY::new(-ydir, xdir));
                s.well_done = true;
                s.nbr_sol = 1;
                s.cirsol.set(1, circ2d(&Ax2d::new(center, dirx), radius))?;
                s.qualifier2.set(1, Position::NoQualifier)?;
                s.the_same1.set(1, 0)?;
                s.the_same2.set(1, 0)?;
                s.pnttg1sol.set(
                    1,
                    Pnt2d::from_xy(center.xy() + cote.at(1)? * radius * XY::new(ydir, -xdir)),
                )?;
                s.pnttg2sol.set(1, *point2)?;
            }
        }
        for i in 1..=s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            s.pararg1.set(i, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg2.set(i, 0.0)?;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, double Radius, double)
    pub fn lin_lin(qualified1: &QualifiedLin, qualified2: &QualifiedLin, radius: f64, _: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(4);

        let mut dirx = Dir2d::DX;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut nbrcote1 = 0;
        let mut nbrcote2 = 0;
        s.nbr_sol = 0;
        s.well_done = false;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut x1dir = l1.direction().x();
        let mut y1dir = l1.direction().y();
        let mut lx1loc = l1.location().x();
        let mut ly1loc = l1.location().y();
        let mut x2dir = l2.direction().x();
        let mut y2dir = l2.direction().y();
        let mut lx2loc = l2.location().x();
        let mut ly2loc = l2.location().y();
        let mut origin1 = Pnt2d::new(lx1loc, ly1loc);
        let mut origin2 = Pnt2d::new(lx2loc, ly2loc);
        let mut norm_l1 = dir2d(x1dir, y1dir);
        let mut norm_l2 = dir2d(x2dir, y2dir);
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if l1.direction().is_parallel(l2.direction(), precision::angular()) {
                s.well_done = true;
            } else {
                if qualified1.is_enclosed() && qualified2.is_enclosed() {
                    nbrcote1 = 1;
                    nbrcote2 = 1;
                    cote1.set(1, 1.0)?;
                    cote2.set(1, 1.0)?;
                } else if qualified1.is_enclosed() && qualified2.is_outside() {
                    nbrcote1 = 1;
                    nbrcote2 = 1;
                    cote1.set(1, 1.0)?;
                    cote2.set(1, -1.0)?;
                } else if qualified1.is_outside() && qualified2.is_enclosed() {
                    nbrcote1 = 1;
                    nbrcote2 = 1;
                    cote1.set(1, -1.0)?;
                    cote2.set(1, 1.0)?;
                } else if qualified1.is_outside() && qualified2.is_outside() {
                    nbrcote1 = 1;
                    nbrcote2 = 1;
                    cote1.set(1, -1.0)?;
                    cote2.set(1, -1.0)?;
                }
                if qualified1.is_enclosed() && qualified2.is_unqualified() {
                    nbrcote1 = 1;
                    nbrcote2 = 2;
                    cote1.set(1, 1.0)?;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                }
                if qualified1.is_unqualified() && qualified2.is_enclosed() {
                    nbrcote1 = 2;
                    nbrcote2 = 1;
                    cote1.set(1, 1.0)?;
                    cote1.set(2, -1.0)?;
                    cote2.set(1, 1.0)?;
                } else if qualified1.is_outside() && qualified2.is_unqualified() {
                    nbrcote1 = 1;
                    nbrcote2 = 2;
                    cote1.set(1, -1.0)?;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                }
                if qualified1.is_unqualified() && qualified2.is_outside() {
                    nbrcote1 = 2;
                    nbrcote2 = 1;
                    cote1.set(1, 1.0)?;
                    cote1.set(2, -1.0)?;
                    cote2.set(1, -1.0)?;
                } else if qualified1.is_unqualified() && qualified2.is_unqualified() {
                    nbrcote1 = 2;
                    nbrcote2 = 2;
                    cote1.set(1, 1.0)?;
                    cote1.set(2, -1.0)?;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                }
                for jcote1 in 1..=nbrcote1 {
                    for jcote2 in 1..=nbrcote2 {
                        let mut linint1 = Lin2d::new(
                            Pnt2d::new(
                                lx1loc - cote1.at(jcote1)? * y1dir * radius,
                                ly1loc + cote1.at(jcote1)? * x1dir * radius,
                            ),
                            *l1.direction(),
                        );
                        let mut linint2 = Lin2d::new(
                            Pnt2d::new(
                                lx2loc - cote2.at(jcote2)? * y2dir * radius,
                                ly2loc + cote2.at(jcote2)? * x2dir * radius,
                            ),
                            *l2.direction(),
                        );
                        let mut intp = AnaIntersection::lin_lin(&linint1, &linint2);
                        if intp.is_done() {
                            if !intp.is_empty()? {
                                for i in 1..=intp.nb_points()? {
                                    s.nbr_sol += 1;
                                    let mut center = *intp.point(i)?.value();
                                    s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                    let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                    let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if dc1.dot(&norm_l1) > 0.0 {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if dc2.dot(&norm_l2) > 0.0 {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    s.pnttg1sol.set(
                                        s.nbr_sol,
                                        Pnt2d::from_xy(
                                            center.xy() + cote1.at(jcote1)? * radius * XY::new(y1dir, -x1dir),
                                        ),
                                    )?;
                                    s.pnttg2sol.set(
                                        s.nbr_sol,
                                        Pnt2d::from_xy(
                                            center.xy() + cote2.at(jcote2)? * radius * XY::new(y2dir, -x2dir),
                                        ),
                                    )?;
                                }
                            }
                            s.well_done = true;
                        }
                    }
                }
            }
        }
        for i in 1..=s.nbr_sol {
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            s.pararg1.set(i, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
            s.pararg2.set(i, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(i)?))?;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::GccAna_Circ2d2TanRad(gp_Pnt2d Point1, gp_Pnt2d Point2, double Radius, double Tolerance)
    pub fn pnt_pnt(point1: &Pnt2d, point2: &Pnt2d, radius: f64, tolerance: f64) -> Result<Circ2d2TanRad> {
        let mut s = Circ2d2TanRad::empty(2);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        s.well_done = false;
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if point1.distance(point2) - radius * 2.0 > tol {
                s.well_done = true;
            } else {
                if point1.distance(point2) - radius * 2.0 > 0.0 {
                    s.well_done = true;
                    s.nbr_sol = 1;
                    let mut axe = Ax2d::new(Pnt2d::from_xy(0.5 * (point1.xy() + point2.xy())), dirx);
                    s.cirsol.set(1, circ2d(&axe, radius))?;
                    s.qualifier1.set(1, Position::NoQualifier)?;
                    s.qualifier2.set(1, Position::NoQualifier)?;
                    s.the_same1.set(1, 0)?;
                    s.the_same2.set(1, 0)?;
                    s.pnttg1sol.set(1, *point1)?;
                    s.pnttg2sol.set(1, *point2)?;
                } else {
                    let mut c1 = circ2d(&Ax2d::new(*point1, dirx), radius);
                    let mut c2 = circ2d(&Ax2d::new(*point2, dirx), radius);
                    let mut intp = AnaIntersection::circ_circ(&c1, &c2);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for i in 1..=intp.nb_points()? {
                                s.nbr_sol += 1;
                                let mut center = *intp.point(i)?.value();
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                s.the_same1.set(s.nbr_sol, 0)?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pnttg1sol.set(s.nbr_sol, *point1)?;
                                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        for i in 1..=s.nbr_sol {
            s.pararg1.set(i, 0.0)?;
            s.pararg2.set(i, 0.0)?;
            s.par1sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg1sol.at(i)?))?;
            s.par2sol
                .set(i, elclib::parameter_circ2d(&s.cirsol.at(i)?, &s.pnttg2sol.at(i)?))?;
        }
        Ok(s)
    }

    /// GccAna_Circ2d2TanRad::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2d2TanRad::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Circ2d2TanRad::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// GccAna_Circ2d2TanRad::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2)
    pub fn which_qualifier(&self, index: i32) -> Result<(Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        qualif1 = self.qualifier1.at(index)?;
        qualif2 = self.qualifier2.at(index)?;
        Ok((qualif1, qualif2))
    }

    /// GccAna_Circ2d2TanRad::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same1.at(index)? == 0 {
                par_sol = self.par1sol.at(index)?;
                par_arg = self.pararg1.at(index)?;
                pnt_sol = self.pnttg1sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2d2TanRad::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same2.at(index)? == 0 {
                par_sol = self.par2sol.at(index)?;
                par_arg = self.pararg2.at(index)?;
                pnt_sol = self.pnttg2sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2d2TanRad::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same1.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// GccAna_Circ2d2TanRad::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same2.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}
