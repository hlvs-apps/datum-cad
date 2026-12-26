// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2dTanOnRad.

use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, dir2d_xy, Arr1, RESOLUTION};
use occt_gp::{elclib, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d, XY};
use occt_intana::ana2d::AnaIntersection;
use occt_math::DirectPolynomialRoots;

#[derive(Clone, Debug)]
pub struct Circ2dTanOnRad {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    the_same1: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pntcen3: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    parcen3: Arr1<f64>,
}

impl Circ2dTanOnRad {
    fn empty(n: i32) -> Circ2dTanOnRad {
        Circ2dTanOnRad {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            the_same1: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pntcen3: Arr1::new(n),
            par1sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            parcen3: Arr1::new(n),
        }
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(GccEnt_QualifiedCirc Qualified1, gp_Lin2d OnLine, double Radius, double Tolerance)
    pub fn circ_lin(
        qualified1: &QualifiedCirc,
        on_line: &Lin2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(4);

        s.the_same1.init(0);
        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut coef: Arr1<f64> = Arr1::new(2);
        let c1 = qualified1.qualified();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let mut nbsol = 0;
            let mut signe = 0;
            let mut center: Pnt2d = Pnt2d::default();
            let mut xc: f64;
            let mut yc: f64;
            let r1 = c1.radius();
            let dist = on_line.distance(c1.location());
            let xdir = on_line.direction().x();
            let ydir = on_line.direction().y();
            let lxloc = on_line.location().x();
            let lyloc = on_line.location().y();
            let center1 = *c1.location();
            let x1 = center1.x();
            let y1 = center1.y();
            if qualified1.is_enclosed() {
                if tol < radius - r1 + dist {
                    s.well_done = true;
                } else {
                    if (radius - r1 + dist).abs() < tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        if -ydir * (x1 - lxloc) + xdir * (y1 - lyloc) < 0.0 {
                            center = Pnt2d::new(x1 - ydir * dist, y1 + xdir * dist);
                        } else {
                            center = Pnt2d::new(x1 + ydir * dist, y1 - xdir * dist);
                        }
                        signe = 1;
                    } else {
                        coef.set(1, (r1 - radius) * (r1 - radius))?;
                        nbsol = 1;
                    }
                }
            } else if qualified1.is_enclosing() {
                if r1 + dist - radius > tol {
                    s.well_done = true;
                } else {
                    if r1 + dist - radius > 0.0 {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        if -ydir * (x1 - lxloc) + xdir * (y1 - lyloc) < 0.0 {
                            center = Pnt2d::new(x1 - ydir * dist, y1 + xdir * dist);
                        } else {
                            center = Pnt2d::new(x1 + ydir * dist, y1 - xdir * dist);
                        }
                        signe = -1;
                    } else {
                        coef.set(1, (radius - r1) * (radius - r1))?;
                        nbsol = 1;
                    }
                }
            } else {
                if dist - r1 - radius > tol {
                    s.well_done = false;
                } else {
                    if (dist - r1 - radius).abs() < tol {
                        s.well_done = true;
                        s.nbr_sol = 1;
                        if -ydir * (x1 - lxloc) + xdir * (y1 - lyloc) < 0.0 {
                            center = Pnt2d::new(x1 - ydir * dist, y1 + xdir * dist);
                        } else {
                            center = Pnt2d::new(x1 + ydir * dist, y1 - xdir * dist);
                        }
                        signe = -1;
                    } else {
                        if qualified1.is_outside() {
                            coef.set(1, (radius + r1) * (radius + r1))?;
                            nbsol = 1;
                        } else {
                            coef.set(1, (radius - r1) * (radius - r1))?;
                            coef.set(2, (radius + r1) * (radius + r1))?;
                            nbsol = 2;
                        }
                    }
                }
            }
            if signe != 0 {
                s.cirsol.set(1, circ2d(&Ax2d::new(center, dirx), radius))?;
                let distcc1 = center.distance(&center1);
                if !qualified1.is_unqualified() {
                    s.qualifier1.set(1, qualified1.qualifier())?;
                } else if (distcc1 + radius - r1).abs() < tol {
                    s.qualifier1.set(1, Position::Enclosed)?;
                } else if (distcc1 - r1 - radius).abs() < tol {
                    s.qualifier1.set(1, Position::Outside)?;
                } else {
                    s.qualifier1.set(1, Position::Enclosing)?;
                }
                if (radius - r1).abs() <= tol {
                    s.the_same1.set(1, 1)?;
                } else {
                    let dir1cen = dir2d(center.x() - x1, center.y() - y1);
                    s.pnttg1sol
                        .set(1, Pnt2d::from_xy(center.xy() + signe as f64 * radius * dir1cen.xy()))?;
                    s.par1sol
                        .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
                    s.pararg1.set(1, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(1)?))?;
                }
                s.pntcen3.set(1, *s.cirsol.at(s.nbr_sol)?.location())?;
                s.parcen3.set(1, elclib::parameter_lin2d(on_line, &s.pntcen3.at(1)?))?;
            } else if nbsol > 0 {
                for j in 1..=nbsol {
                    let mut a: f64;
                    let mut b: f64;
                    let c: f64;
                    (a, b, c) = on_line.coefficients();
                    let d = a;
                    let x0: f64;
                    let y0: f64;
                    if d.abs() <= tol {
                        a = b;
                        b = d;
                        x0 = y1;
                        y0 = x1;
                    } else {
                        x0 = x1;
                        y0 = y1;
                    }
                    let sol = DirectPolynomialRoots::quadratic(
                        (b * b + a * a) / (a * a),
                        2.0 * (b * c / (a * a) + b / a * x0 - y0),
                        x0 * x0 + y0 * y0 + c * c / (a * a) - coef.at(j)? + 2.0 * c * x0 / a,
                    );
                    if sol.is_done() {
                        for i in 1..=sol.nb_solutions() {
                            if d.abs() > tol {
                                yc = sol.value(i)?;
                                xc = -(b / a) * yc - c / a;
                            } else {
                                xc = sol.value(i)?;
                                yc = -(b / a) * xc - c / a;
                            }
                            center = Pnt2d::new(xc, yc);
                            if on_line.distance(&center) > tol {
                                continue;
                            }
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            let distcc1 = center.distance(&center1);
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if (distcc1 + radius - r1).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            } else if (distcc1 - r1 - radius).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                            }
                            let dir1cen = dir2d(center.x() - x1, center.y() - y1);
                            if radius > r1 || center.distance(&center1) > r1 {
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dir1cen.xy()))?;
                            } else {
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * dir1cen.xy()))?;
                            }
                            s.pntcen3.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen3.at(s.nbr_sol)?))?;
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(GccEnt_QualifiedLin Qualified1, gp_Lin2d OnLine, double Radius, double Tolerance)
    pub fn lin_lin(qualified1: &QualifiedLin, on_line: &Lin2d, radius: f64, tolerance: f64) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(2);

        let tol = tolerance.abs();
        let dirx = Dir2d::DX;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let nbsol: i32;
        let mut eps: Arr1<i32> = Arr1::new(2);
        let l1 = qualified1.qualified();
        let origin1 = *l1.location();
        let dir1 = *l1.direction();
        let norm_l1 = dir2d(-dir1.y(), dir1.x());
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else if on_line.direction().is_parallel(&dir1, tol) {
            s.well_done = true;
        } else {
            if qualified1.is_enclosed() {
                eps.set(1, -1)?;
                nbsol = 1;
            } else if qualified1.is_outside() {
                eps.set(1, 1)?;
                nbsol = 1;
            } else {
                eps.set(1, 1)?;
                eps.set(2, -1)?;
                nbsol = 2;
            }
            let dx1 = dir1.x();
            let dy1 = dir1.y();
            let lx1 = origin1.x();
            let ly1 = origin1.y();
            for j in 1..=nbsol {
                let l1para = Lin2d::new(
                    Pnt2d::new(
                        lx1 + eps.at(j)? as f64 * radius * dy1,
                        ly1 - eps.at(j)? as f64 * radius * dx1,
                    ),
                    dir1,
                );
                let intp = AnaIntersection::lin_lin(on_line, &l1para);
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            let dc1 = dir2d_xy(origin1.xy() - center.xy());
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if dc1.dot(&norm_l1) > 0.0 {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            }
                            s.the_same1.set(s.nbr_sol, 0)?;
                            if Vec2d::from_points(&center, &origin1).dot(&Vec2d::from_dir(&dir2d(-dy1, dx1))) > 0.0 {
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * XY::new(-dy1, dx1)))?;
                                s.pntcen3.set(s.nbr_sol, *s.cirsol.at(1)?.location())?;
                            } else {
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() - radius * XY::new(-dy1, dx1)))?;
                                s.pntcen3.set(s.nbr_sol, *s.cirsol.at(1)?.location())?;
                            }
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen3.at(s.nbr_sol)?))?;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(gp_Pnt2d Point1, gp_Lin2d OnLine, double Radius, double Tolerance)
    pub fn pnt_lin(point1: &Pnt2d, on_line: &Lin2d, radius: f64, tolerance: f64) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(2);

        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        let dp1lin = on_line.distance(point1);
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            if dp1lin > radius + tol {
                s.well_done = true;
            }
            let mut xc: f64;
            let mut yc: f64;
            let mut x1 = point1.x();
            let mut y1 = point1.y();
            let xbid: f64;
            let xdir = on_line.direction().x();
            let ydir = on_line.direction().y();
            let lxloc = on_line.location().x();
            let lyloc = on_line.location().y();
            if (dp1lin - radius).abs() < tol {
                s.well_done = true;
                s.nbr_sol = 1;
                if -ydir * (x1 - lxloc) + xdir * (y1 - lyloc) < 0.0 {
                    let axe = Ax2d::new(Pnt2d::new(x1 - ydir * dp1lin, y1 + xdir * dp1lin), dirx);
                    s.cirsol.set(s.nbr_sol, circ2d(&axe, radius))?;
                    s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                } else {
                    let axe = Ax2d::new(Pnt2d::new(x1 + ydir * dp1lin, y1 - xdir * dp1lin), dirx);
                    s.cirsol.set(s.nbr_sol, circ2d(&axe, radius))?;
                    s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                }
                s.the_same1.set(s.nbr_sol, 0)?;
                s.pnttg1sol.set(s.nbr_sol, *point1)?;
                s.pntcen3.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                s.pararg1.set(s.nbr_sol, 0.0)?;
                s.par1sol.set(
                    s.nbr_sol,
                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                )?;
                s.parcen3
                    .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen3.at(s.nbr_sol)?))?;
            } else if dp1lin < tol {
                s.pntcen3
                    .set(1, Pnt2d::new(point1.x() + radius * xdir, point1.y() + radius * ydir))?;
                s.pntcen3
                    .set(2, Pnt2d::new(point1.x() - radius * xdir, point1.y() - radius * ydir))?;
                s.pntcen3.set(
                    1,
                    elclib::value_lin2d(elclib::parameter_lin2d(on_line, &s.pntcen3.at(1)?), on_line),
                )?;
                s.pntcen3.set(
                    2,
                    elclib::value_lin2d(elclib::parameter_lin2d(on_line, &s.pntcen3.at(2)?), on_line),
                )?;
                let mut axe = Ax2d::new(s.pntcen3.at(1)?, *on_line.direction());
                s.cirsol.set(1, circ2d(&axe, radius))?;
                axe = Ax2d::new(s.pntcen3.at(2)?, *on_line.direction());
                s.cirsol.set(2, circ2d(&axe, radius))?;
                s.the_same1.set(1, 0)?;
                s.pnttg1sol.set(1, *point1)?;
                s.pararg1.set(1, 0.0)?;
                s.par1sol
                    .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
                s.parcen3.set(1, elclib::parameter_lin2d(on_line, &s.pntcen3.at(1)?))?;
                s.the_same1.set(2, 0)?;
                s.pnttg1sol.set(2, *point1)?;
                s.pararg1.set(2, 0.0)?;
                s.par1sol
                    .set(2, elclib::parameter_circ2d(&s.cirsol.at(2)?, &s.pnttg1sol.at(2)?))?;
                s.parcen3.set(2, elclib::parameter_lin2d(on_line, &s.pntcen3.at(2)?))?;
                s.nbr_sol = 2;
            } else {
                let mut a: f64;
                let mut b: f64;
                let c: f64;
                (a, b, c) = on_line.coefficients();
                let d = a;
                if a == 0.0 {
                    a = b;
                    b = d;
                    xbid = x1;
                    x1 = y1;
                    y1 = xbid;
                }
                if a != 0.0 {
                    let sol = DirectPolynomialRoots::quadratic(
                        (b * b + a * a) / (a * a),
                        2.0 * (b * c / (a * a) + b / a * x1 - y1),
                        x1 * x1 + y1 * y1 + c * c / (a * a) - radius * radius + 2.0 * c * x1 / a,
                    );
                    if sol.is_done() {
                        for i in 1..=sol.nb_solutions() {
                            if d != 0.0 {
                                yc = sol.value(i)?;
                                xc = -(b / a) * yc - c / a;
                            } else {
                                xc = sol.value(i)?;
                                yc = -(b / a) * xc - c / a;
                            }
                            s.nbr_sol += 1;
                            let center = Pnt2d::new(xc, yc);
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(s.nbr_sol, Position::NoQualifier)?;
                            s.the_same1.set(s.nbr_sol, 0)?;
                            s.pnttg1sol.set(s.nbr_sol, *point1)?;
                            s.pntcen3.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                            s.pararg1.set(s.nbr_sol, 0.0)?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_lin2d(on_line, &s.pntcen3.at(s.nbr_sol)?))?;
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(GccEnt_QualifiedCirc Qualified1, gp_Circ2d OnCirc, double Radius, double Tolerance)
    pub fn circ_circ(
        qualified1: &QualifiedCirc,
        on_circ: &Circ2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(4);

        s.the_same1.init(0);
        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        let mut signe = [i32::default(); 5];
        signe[0] = 0;
        signe[1] = 0;
        signe[2] = 0;
        signe[3] = 0;
        signe[4] = 0;
        let mut disparal = [f64::default(); 2];
        let mut nparal = 0;
        let mut sign = 0;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let c1 = qualified1.qualified();
        let mut center: Arr1<Pnt2d> = Arr1::new(4);
        let mut dir1on: Arr1<Dir2d> = Arr1::new(4);
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            let r1 = c1.radius();
            let r2 = on_circ.radius();
            let c1x = c1.location().x();
            let c1y = c1.location().y();
            let center1 = Pnt2d::new(c1x, c1y);
            let dist = on_circ.location().distance(&center1);
            let onx = on_circ.location().x();
            let ony = on_circ.location().y();
            if qualified1.is_enclosed() {
                if radius - r1 > tol || r1 - dist - r2 - radius > tol {
                    s.well_done = true;
                } else {
                    if (radius - r1).abs() < tol {
                        if on_circ.distance(&center1) < tol {
                            s.nbr_sol = 1;
                            s.cirsol.set(s.nbr_sol, c1)?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.the_same1.set(s.nbr_sol, 1)?;
                            s.pntcen3.set(s.nbr_sol, center1)?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(s.nbr_sol)?))?;
                            s.well_done = true;
                        } else {
                            s.well_done = false;
                        }
                    } else if (r1 - dist - r2 - radius).abs() <= tol {
                        dir1on.set(1, dir2d(c1x - onx, c1y - ony))?;
                        sign = -1;
                    } else {
                        nparal = 1;
                        disparal[0] = (r1 - radius).abs();
                    }
                }
            } else if qualified1.is_enclosing() {
                if tol < r1 - radius || tol < r1 + dist - r2 - radius || radius - r1 - dist - r2 > tol {
                    s.well_done = true;
                } else {
                    if (radius - r1).abs() < tol {
                        if on_circ.distance(&center1) < tol {
                            s.nbr_sol = 1;
                            s.cirsol.set(s.nbr_sol, c1)?;
                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            s.the_same1.set(s.nbr_sol, 1)?;
                            s.pntcen3.set(s.nbr_sol, center1)?;
                            s.parcen3
                                .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(s.nbr_sol)?))?;
                            s.well_done = true;
                        } else {
                            s.well_done = true;
                        }
                    } else if (r1 + dist - r2 - radius).abs() < tol || (radius - r1 - dist - r2).abs() < tol {
                        dir1on.set(1, dir2d(c1x - onx, c1y - ony))?;
                        if (r1 + dist - r2 - radius).abs() < tol {
                            sign = 1;
                        } else {
                            sign = -1;
                        }
                    } else {
                        nparal = 1;
                        disparal[0] = (r1 - radius).abs();
                    }
                }
            } else if qualified1.is_outside() {
                if dist - r2 - r1 - radius > tol || radius - dist - r2 + r1 > tol {
                    s.well_done = true;
                } else {
                    dir1on.set(1, dir2d(c1x - onx, c1y - ony))?;
                    if (r1 - dist - r2 + radius).abs() < tol {
                        sign = -1;
                    } else if (dist - r1 - r2 - radius).abs() < tol {
                        sign = 1;
                    } else {
                        nparal = 1;
                        disparal[0] = (r1 + radius).abs();
                    }
                }
            } else {
                if dist - r2 - r1 - radius > tol || radius - dist - r1 - r2 > tol {
                    s.well_done = true;
                } else if r1 - dist - r2 > tol && tol < r1 - r2 - dist - radius {
                    s.well_done = true;
                } else {
                    dir1on.set(1, dir2d(c1x - onx, c1y - ony))?;
                    if (dist - r1 - r2 - radius).abs() < tol {
                        sign = 1;
                    } else if dist + r1 + r2 - radius < 0.0 {
                        sign = -1;
                    } else if r1 - dist + r2 > 0.0 && r1 - r2 - dist - radius > 0.0 {
                        sign = -1;
                    } else {
                        nparal = 2;
                        disparal[0] = (r1 + radius).abs();
                        disparal[1] = (r1 - radius).abs();
                    }
                }
            }
            for jj in 0..nparal {
                let intp =
                    AnaIntersection::circ_circ(on_circ, &circ2d(&Ax2d::new(center1, dirx), disparal[jj as usize]));
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.nbr_sol += 1;
                            center.set(s.nbr_sol, *intp.point(i)?.value())?;
                            s.cirsol
                                .set(s.nbr_sol, circ2d(&Ax2d::new(center.at(s.nbr_sol)?, dirx), radius))?;
                            let distcc1 = center.at(s.nbr_sol)?.distance(&center1);
                            if !qualified1.is_unqualified() {
                                s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                            } else if (distcc1 + radius - r1).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                            } else if (distcc1 - r1 - radius).abs() < tol {
                                s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                            } else {
                                s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                            }
                            dir1on.set(
                                s.nbr_sol,
                                dir2d(c1x - center.at(s.nbr_sol)?.x(), c1y - center.at(s.nbr_sol)?.y()),
                            )?;
                            if r1 > radius && center.at(s.nbr_sol)?.distance(&center1) <= r1 {
                                signe[(s.nbr_sol - 1) as usize] = -1;
                            } else {
                                signe[(s.nbr_sol - 1) as usize] = 1;
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
            if sign != 0 {
                if dist <= RESOLUTION {
                    // Two circles with one centre: every point of the second one is a centre, and none is the first.
                    return Err(Error::Construction);
                }
                center.set(
                    1,
                    Pnt2d::from_xy(on_circ.location().xy() + sign as f64 * r2 * dir1on.at(1)?.xy()),
                )?;
                s.cirsol.set(1, circ2d(&Ax2d::new(center.at(1)?, dirx), radius))?;
                let distcc1 = center.at(1)?.distance(&center1);
                // OCCT counts the solution after it has written the qualifier, at the index 0, before its array.
                s.nbr_sol = 1;
                if !qualified1.is_unqualified() {
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                } else if (distcc1 + radius - r1).abs() < tol {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                } else if (distcc1 - r1 - radius).abs() < tol {
                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                }
                // OCCT has 1 here also for a circle inside the first one, whose point lies on the other side.
                let inside = r1 > radius && distcc1 <= r1;
                signe[0] = if inside { -1 } else { 1 };
                s.well_done = true;
            }
            let mut ii = 0;
            while signe[ii as usize] != 0 {
                occt_parallel::tick();
                s.pnttg1sol.set(
                    ii + 1,
                    Pnt2d::from_xy(
                        center.at(ii + 1)?.xy() + signe[ii as usize] as f64 * radius * dir1on.at(ii + 1)?.xy(),
                    ),
                )?;
                s.pntcen3.set(ii + 1, *s.cirsol.at(ii + 1)?.location())?;
                s.pararg1
                    .set(ii + 1, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(ii + 1)?))?;
                s.par1sol.set(
                    ii + 1,
                    elclib::parameter_circ2d(&s.cirsol.at(ii + 1)?, &s.pnttg1sol.at(ii + 1)?),
                )?;
                s.parcen3
                    .set(ii + 1, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(ii + 1)?))?;
                ii += 1;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(GccEnt_QualifiedLin Qualified1, gp_Circ2d OnCirc, double Radius, double Tolerance)
    pub fn lin_circ(
        qualified1: &QualifiedLin,
        on_circ: &Circ2d,
        radius: f64,
        tolerance: f64,
    ) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(4);

        s.the_same1.init(0);
        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let nbsol: i32;
        let mut sign: i32;
        let mut l1 = qualified1.qualified();
        let origin1 = *l1.location();
        let dir1 = *l1.direction();
        let norm_l1 = dir2d(-dir1.y(), dir1.x());
        let dist1 = l1.distance(on_circ.location()) - on_circ.radius();
        let dist2 = l1.distance(on_circ.location()) + on_circ.radius();
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else {
            l1 = qualified1.qualified();
            if dist1 - radius > tol || tol < radius - dist2 {
                s.well_done = true;
            } else {
                if qualified1.is_enclosed() {
                    nbsol = 1;
                    sign = -1;
                } else if qualified1.is_outside() {
                    nbsol = 1;
                    sign = 1;
                } else {
                    nbsol = 2;
                    sign = 1;
                }
                for _j in 1..=nbsol {
                    sign = -sign;
                    let l = Lin2d::new(
                        Pnt2d::new(
                            origin1.x() - sign as f64 * radius * dir1.y(),
                            origin1.y() + sign as f64 * radius * dir1.x(),
                        ),
                        dir1,
                    );
                    let intp = AnaIntersection::lin_circ(&l, on_circ);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for i in 1..=intp.nb_points()? {
                                s.nbr_sol += 1;
                                let center = *intp.point(i)?.value();
                                let axe = Ax2d::new(center, dirx);
                                s.cirsol.set(s.nbr_sol, circ2d(&axe, radius))?;
                                let dc1 = dir2d_xy(origin1.xy() - center.xy());
                                // As in OCCT the side of the next pass is lost here: below 1 this is 0, and the next
                                // centres lie on the line itself.
                                sign = dc1.dot(&norm_l1) as i32;
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if dc1.dot(&norm_l1) > 0.0 {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                s.pntcen3.set(s.nbr_sol, *s.cirsol.at(s.nbr_sol)?.location())?;
                                s.pnttg1sol.set(
                                    s.nbr_sol,
                                    Pnt2d::from_xy(
                                        s.pntcen3.at(s.nbr_sol)?.xy()
                                            + XY::new(
                                                sign as f64 * radius * dir1.y(),
                                                -sign as f64 * radius * dir1.x(),
                                            ),
                                    ),
                                )?;
                                s.pararg1
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.parcen3
                                    .set(s.nbr_sol, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(s.nbr_sol)?))?;
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::GccAna_Circ2dTanOnRad(gp_Pnt2d Point1, gp_Circ2d OnCirc, double Radius, double Tolerance)
    pub fn pnt_circ(point1: &Pnt2d, on_circ: &Circ2d, radius: f64, tolerance: f64) -> Result<Circ2dTanOnRad> {
        let mut s = Circ2dTanOnRad::empty(2);

        let dirx = Dir2d::DX;
        let tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        let roncirc = on_circ.radius();
        let dist1 = point1.distance(on_circ.location()) - roncirc;
        let dist2 = point1.distance(on_circ.location()) + roncirc;
        if radius < 0.0 {
            return Err(Error::NegativeValue);
        } else if dist1 - radius > tol || tol < radius - dist2 {
            s.well_done = true;
        } else {
            let mut signe = 0;
            if (dist1 - radius).abs() < tol {
                signe = 1;
            } else if (dist2 - radius).abs() < tol {
                signe = -1;
            }
            if signe != 0 {
                let axe = Ax2d::new(
                    Pnt2d::from_xy(
                        on_circ.location().xy()
                            - roncirc
                                * dir2d(
                                    on_circ.location().x() - signe as f64 * point1.x(),
                                    on_circ.location().y() - signe as f64 * point1.y(),
                                )
                                .xy(),
                    ),
                    dirx,
                );
                s.cirsol.set(1, circ2d(&axe, radius))?;
                s.qualifier1.set(1, Position::NoQualifier)?;
                s.the_same1.set(1, 0)?;
                s.pnttg1sol.set(1, *point1)?;
                s.pntcen3.set(1, *s.cirsol.at(1)?.location())?;
                s.pararg1.set(1, 0.0)?;
                s.par1sol
                    .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
                s.parcen3.set(1, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(1)?))?;
                s.well_done = true;
                s.nbr_sol = 1;
            } else {
                let intp = AnaIntersection::circ_circ(on_circ, &circ2d(&Ax2d::new(*point1, dirx), radius));
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for i in 1..=intp.nb_points()? {
                            s.nbr_sol += 1;
                            let center = *intp.point(i)?.value();
                            s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                            s.qualifier1.set(1, Position::NoQualifier)?;
                            s.the_same1.set(1, 0)?;
                            s.pnttg1sol.set(1, *point1)?;
                            s.pntcen3.set(1, *s.cirsol.at(1)?.location())?;
                            s.par1sol
                                .set(1, elclib::parameter_circ2d(&s.cirsol.at(1)?, &s.pnttg1sol.at(1)?))?;
                            s.parcen3.set(1, elclib::parameter_circ2d(on_circ, &s.pntcen3.at(1)?))?;
                            s.pararg1.set(1, 0.0)?;
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dTanOnRad::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2dTanOnRad::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Circ2dTanOnRad::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if index > self.nbr_sol || index <= 0 {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// GccAna_Circ2dTanOnRad::WhichQualifier(int Index, GccEnt_Position Qualif1)
    pub fn which_qualifier(&self, index: i32) -> Result<Position> {
        let qualif1: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
        }
        Ok(qualif1)
    }

    /// GccAna_Circ2dTanOnRad::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_sol = self.par1sol.at(index)?;
            par_arg = self.pararg1.at(index)?;
            pnt_sol = self.pnttg1sol.at(index)?;
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2dTanOnRad::CenterOn3(int Index, double ParArg, gp_Pnt2d PntSol)
    pub fn center_on3(&self, index: i32) -> Result<(f64, Pnt2d)> {
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            par_arg = self.parcen3.at(index)?;
            pnt_sol = self.pnttg1sol.at(index)?;
        }
        Ok((par_arg, pnt_sol))
    }

    /// GccAna_Circ2dTanOnRad::IsTheSame1(int Index)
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
}
