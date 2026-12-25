// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The analytic bisectors of TKGeomAlgo/GccAna (GccAna_Circ2dBisec, GccAna_CircLin2dBisec, GccAna_CircPnt2dBisec,
//! GccAna_LinPnt2dBisec, GccAna_Pnt2dBisec) and GccInt_Bisec with its kinds.

use occt_gp::{gp, precision, Ax2d, Circ2d, Dir2d, Elips2d, Hypr2d, Lin2d, Parab2d, Pnt2d, D2d, XY};

use crate::{Error, Result};

/// GccInt_Bisec: GccInt_BLine, GccInt_BCirc, GccInt_BElips, GccInt_BParab, GccInt_BHyper.
#[derive(Clone, Copy, Debug)]
pub enum Bisec {
    Lin(Lin2d),
    Cir(Circ2d),
    Ell(Elips2d),
    Par(Parab2d),
    Hpr(Hypr2d),
}

const BAD_INDEX: Error = Error::OutOfRange("GccAna: ThisSolution");

/// GccAna_Circ2dBisec: the bisectors of two circles.
#[derive(Clone, Copy, Debug)]
pub struct Circ2dBisec {
    nbr_sol: i32,
    /// The position of the circles: 0 one inside the other, 1 tangent inside, 2 crossing, 3 tangent outside, 4 apart.
    intersection: i32,
    same_radius: bool,
    circle1: Circ2d,
    circle2: Circ2d,
}

impl Circ2dBisec {
    pub fn new(circ1: &Circ2d, circ2: &Circ2d) -> Circ2dBisec {
        let tol = precision::confusion();
        let mut r1 = circ1.radius();
        let mut r2 = circ2.radius();
        let same_radius = (r1 - r2).abs() <= tol;
        let (circle1, circle2) = if r1 < r2 {
            (r1, r2) = (r2, r1);
            (*circ2, *circ1)
        } else {
            (*circ1, *circ2)
        };
        let dist = circle2.location().distance(circle1.location());
        let (intersection, nbr_sol) = if r1 - dist - r2 > tol {
            (0, 2)
        } else if (r1 - dist - r2).abs() <= tol {
            (1, if same_radius { 0 } else { 2 })
        } else if (dist + r2 - r1 > tol) && (r1 - dist + r2 > tol) {
            (2, if same_radius { 2 } else { 3 })
        } else if (r1 - dist + r2).abs() <= tol {
            (3, if same_radius { 2 } else { 3 })
        } else {
            (4, if same_radius { 3 } else { 4 })
        };
        Circ2dBisec { nbr_sol, intersection, same_radius, circle1, circle2 }
    }

    pub fn nb_solutions(&self) -> i32 {
        self.nbr_sol
    }

    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        const TOL: f64 = 1.0e-14;
        if index <= 0 || index > self.nbr_sol {
            return Err(BAD_INDEX);
        }
        let (c1, c2) = (*self.circle1.location(), *self.circle2.location());
        let (x1, y1) = c1.coord();
        let (x2, y2) = c2.coord();
        let dist = c1.distance(&c2);
        let pcen = Pnt2d::new((x1 + x2) / 2.0, (y1 + y2) / 2.0);
        let mut dircen = Dir2d::from_d(D2d::X);
        let mut medcen = Dir2d::from_d(D2d::X);
        if dist > TOL {
            dircen.set_coord(x2 - x1, y2 - y1)?;
            medcen.set_coord(y2 - y1, x1 - x2)?;
        }
        let acenx = Ax2d::new(pcen, Dir2d::from_d(D2d::X));
        let acencen = Ax2d::new(pcen, dircen);
        let r1 = self.circle1.radius();
        let r2 = self.circle2.radius();

        let line = |p: Pnt2d, d: Dir2d| Ok(Bisec::Lin(Lin2d::new(p, d)));
        // The ellipse of the points between the circles.
        let ellipse_sum = || -> Result<Bisec> {
            let b = ((r1 * r1 + r2 * r2 - dist * dist) / 4. + r1 * r2 / 2.).sqrt();
            Ok(Bisec::Ell(Elips2d::new_nc(&acencen, (r1 + r2) / 2.0, b, true)))
        };
        let hyper_diff = || -> Result<Hypr2d> {
            let b = (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0;
            Ok(Hypr2d::new(&acencen, (r1 - r2) / 2.0, b, true)?)
        };
        let hyper_sum = || -> Result<Hypr2d> {
            let b = (dist * dist - (r1 + r2) * (r1 + r2)).sqrt() / 2.0;
            Ok(Hypr2d::new(&acencen, (r1 + r2) / 2.0, b, true)?)
        };
        let hyper_same = || -> Result<Hypr2d> {
            Ok(Hypr2d::new(&acencen, r1, (dist * dist - 4. * r1 * r1).sqrt() / 2.0, true)?)
        };

        match (self.intersection, self.same_radius, index) {
            (1, _, 1) => ellipse_sum(),
            (1, _, _) => line(c1, dircen),
            (0, _, 1) => {
                if (x2 - x1).abs() < TOL && (y2 - y1).abs() < TOL {
                    Ok(Bisec::Cir(Circ2d::new(&acenx, (r1 + r2) / 2.0, true)?))
                } else {
                    ellipse_sum()
                }
            }
            (0, _, _) => {
                if (x2 - x1).abs() < TOL && (y2 - y1).abs() < TOL {
                    Ok(Bisec::Cir(Circ2d::new(&acencen, (r1 - r2) / 2., true)?))
                } else {
                    let b = ((r1 * r1 + r2 * r2 - dist * dist) / 4. - r1 * r2 / 2.).sqrt();
                    Ok(Bisec::Ell(Elips2d::new_nc(&acencen, (r1 - r2) / 2.0, b, true)))
                }
            }
            (2, true, 1) => line(pcen, medcen),
            (2, true, _) => Ok(Bisec::Ell(Elips2d::new_nc(&acencen, r1, (r1 * r1 - dist * dist / 4.0).sqrt(), true))),
            (2, false, 1) => Ok(Bisec::Hpr(hyper_diff()?)),
            (2, false, 2) => Ok(Bisec::Hpr(hyper_diff()?.other_branch())),
            (2, false, _) => ellipse_sum(),
            (3, true, 1) => line(pcen, dircen),
            (3, true, _) => line(pcen, medcen),
            (3, false, 1) => line(pcen, dircen),
            (3, false, 2) => Ok(Bisec::Hpr(hyper_diff()?)),
            (3, false, _) => Ok(Bisec::Hpr(hyper_diff()?.other_branch())),
            (_, true, 1) => line(pcen, medcen),
            (_, true, 2) => Ok(Bisec::Hpr(hyper_same()?)),
            (_, true, _) => Ok(Bisec::Hpr(hyper_same()?.other_branch())),
            (_, false, 1) => Ok(Bisec::Hpr(hyper_diff()?)),
            (_, false, 2) => Ok(Bisec::Hpr(hyper_diff()?.other_branch())),
            (_, false, 3) => Ok(Bisec::Hpr(hyper_sum()?)),
            (_, false, _) => Ok(Bisec::Hpr(hyper_sum()?.other_branch())),
        }
    }
}

/// GccAna_CircLin2dBisec: the bisectors of a circle and a line.
#[derive(Clone, Copy, Debug)]
pub struct CircLin2dBisec {
    circle: Circ2d,
    line: Lin2d,
}

impl CircLin2dBisec {
    pub fn new(circle: &Circ2d, line: &Lin2d) -> CircLin2dBisec {
        CircLin2dBisec { circle: *circle, line: *line }
    }

    pub fn nb_solutions(&self) -> i32 {
        2
    }

    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        if index <= 0 || index > 2 {
            return Err(BAD_INDEX);
        }
        let (xdir, ydir) = self.line.direction().coord();
        let (xloc, yloc) = self.line.location().coord();
        let (xcencir, ycencir) = self.circle.location().coord();
        let r1 = self.circle.radius();
        let dist = self.line.distance(self.circle.location());
        if (self.line.distance(self.circle.location()) - self.circle.radius()).abs() <= gp::resolution() && index == 1 {
            return Ok(Bisec::Lin(Lin2d::new(*self.circle.location(), Dir2d::new(-ydir, xdir)?)));
        }
        // The side of the line the centre lies on.
        let signe: f64 = if (-ydir * (xcencir - xloc) + xdir * (ycencir - yloc)) > 0.0 { 1. } else { -1. };
        let axis = |d: f64, vx: f64, vy: f64| -> Result<Ax2d> {
            Ok(Ax2d::new(
                Pnt2d::from_xy(XY::new(xcencir + signe * ydir * d / 2., ycencir - signe * xdir * d / 2.)),
                Dir2d::new(vx, vy)?,
            ))
        };
        let parabola = if dist != r1 {
            if index == 1 {
                let a = axis(dist + r1, -signe * ydir, signe * xdir)?;
                Parab2d::new(&a, (dist + r1) / 2.0, true)?
            } else {
                let a = if dist < r1 {
                    axis(dist - r1, signe * ydir, -signe * xdir)?
                } else {
                    axis(dist - r1, -signe * ydir, signe * xdir)?
                };
                Parab2d::new(&a, (dist - r1).abs() / 2.0, true)?
            }
        } else {
            let a = axis(dist + r1, signe * (-ydir), signe * xdir)?;
            Parab2d::new(&a, r1, true)?
        };
        Ok(Bisec::Par(parabola))
    }
}

/// GccAna_CircPnt2dBisec: the bisectors of a circle and a point.
#[derive(Clone, Copy, Debug)]
pub struct CircPnt2dBisec {
    nbr_sol: i32,
    circle: Circ2d,
    point: Pnt2d,
    /// -1 the point is inside, 0 on the circle, 1 outside.
    position: i32,
    tolerance: f64,
}

impl CircPnt2dBisec {
    pub fn new(circle: &Circ2d, point: &Pnt2d, tolerance: f64) -> CircPnt2dBisec {
        let mut tol = 1.0e-10;
        if tol < tolerance {
            tol = tolerance;
        }
        let dist = circle.radius() - point.distance(circle.location());
        let (position, nbr_sol) = if dist.abs() < tol {
            (0, 1)
        } else if dist > 0.0 {
            (-1, 1)
        } else {
            (1, 2)
        };
        CircPnt2dBisec { nbr_sol, circle: *circle, point: *point, position, tolerance: tol }
    }

    pub fn nb_solutions(&self) -> i32 {
        self.nbr_sol
    }

    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        if index <= 0 || index > self.nbr_sol {
            return Err(BAD_INDEX);
        }
        let (xpoint, ypoint) = self.point.coord();
        let (xcencir, ycencir) = self.circle.location().coord();
        let r1 = self.circle.radius();
        let dist = self.point.distance(self.circle.location());
        if dist < self.tolerance {
            return Ok(Bisec::Cir(Circ2d::new(&Ax2d::new(self.point, Dir2d::from_d(D2d::X)), r1 / 2., true)?));
        }
        let center = Pnt2d::new((xpoint + xcencir) / 2., (ypoint + ycencir) / 2.);
        let majax = Ax2d::new(center, Dir2d::new(xpoint - xcencir, ypoint - ycencir)?);
        match self.position {
            -1 => Ok(Bisec::Ell(Elips2d::new_nc(&majax, r1 / 2., (r1 * r1 - dist * dist).sqrt() / 2., true))),
            0 => {
                // The point is on the circle: the line through it and the centre.
                let dirsol = if self.circle.is_direct() {
                    Dir2d::new(xcencir - xpoint, ycencir - ypoint)?
                } else {
                    Dir2d::new(xpoint - xcencir, ypoint - ycencir)?
                };
                Ok(Bisec::Lin(Lin2d::new(self.point, dirsol)))
            }
            _ => {
                let d1 = (dist * dist - r1 * r1).sqrt() / 2.0;
                let d2 = r1 / 2.;
                let h = Hypr2d::new(&majax, d2, d1, true)?;
                Ok(Bisec::Hpr(if index == 1 { h } else { h.other_branch() }))
            }
        }
    }
}

/// GccAna_LinPnt2dBisec: the bisector of a line and a point.
pub fn lin_pnt_2d_bisec(line1: &Lin2d, point2: &Pnt2d) -> Result<Bisec> {
    let (xdir, ydir) = line1.direction().coord();
    let (xloc, yloc) = line1.location().coord();
    let dist = line1.distance(point2);
    if dist > 1.0e-10 {
        let (x, y) = point2.coord();
        let axe = if (-ydir * (x - xloc) + xdir * (y - yloc)) > 0.0 {
            Ax2d::new(Pnt2d::from_xy(point2.xy() - dist / 2. * XY::new(-ydir, xdir)), Dir2d::new(-ydir, xdir)?)
        } else {
            Ax2d::new(Pnt2d::from_xy(point2.xy() + dist / 2. * XY::new(-ydir, xdir)), Dir2d::new(ydir, -xdir)?)
        };
        Ok(Bisec::Par(Parab2d::new(&axe, dist / 2.0, true)?))
    } else {
        Ok(Bisec::Lin(Lin2d::new(*point2, Dir2d::new(-ydir, xdir)?)))
    }
}

/// GccAna_Pnt2dBisec: the bisector of two points.
pub fn pnt_2d_bisec(point1: &Pnt2d, point2: &Pnt2d) -> Result<Lin2d> {
    if point1.distance(point2) > 1.0e-10 {
        let dir1 = Dir2d::from_xy(point2.xy() - point1.xy())?;
        Ok(Lin2d::new(
            Pnt2d::new((point2.x() + point1.x()) / 2., (point2.y() + point1.y()) / 2.),
            Dir2d::new(-dir1.y(), dir1.x())?,
        ))
    } else {
        Err(Error::NoSuchObject("GccAna_NoSolution"))
    }
}
