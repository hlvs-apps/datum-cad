// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2dBisec.

use crate::bisec::Bisec;
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, elips2d, hypr2d};
use occt_gp::{precision, Ax2d, Circ2d, Dir2d, Hypr2d, Lin2d, Pnt2d};

#[derive(Clone, Debug)]
pub struct Circ2dBisec {
    well_done: bool,
    nbr_sol: i32,
    intersection: i32,
    sameradius: bool,
    circle1: Circ2d,
    circle2: Circ2d,
}

impl Circ2dBisec {
    fn empty() -> Circ2dBisec {
        Circ2dBisec {
            well_done: false,
            nbr_sol: 0,
            intersection: 0,
            sameradius: false,
            circle1: Circ2d::default(),
            circle2: Circ2d::default(),
        }
    }

    /// GccAna_Circ2dBisec::GccAna_Circ2dBisec(gp_Circ2d Circ1, gp_Circ2d Circ2)
    pub fn circ_circ(circ1: &Circ2d, circ2: &Circ2d) -> Result<Circ2dBisec> {
        let mut s = Circ2dBisec::empty();

        // Initialization of fields :
        // Circle1  (Circle : first argument)
        // Circle2  (Line   : second argument)
        // Intersection (Integer showing the smallest position of
        // Two circles correspondingly to each other)
        // Sameradius   (Boolean showing if the two circles have
        // The same radius or not)
        // NbrSol   (Integer showing the number of solutions)
        // WellDone (Boolean showing success or failure of the algo)
        s.well_done = false;
        let tol = precision::confusion();
        let mut r1 = circ1.radius();
        let mut r2 = circ2.radius();
        s.sameradius = (r1 - r2).abs() <= tol;
        if r1 < r2 {
            s.circle1 = *circ2;
            s.circle2 = *circ1;
            r1 = s.circle1.radius();
            r2 = s.circle2.radius();
        } else {
            s.circle1 = *circ1;
            s.circle2 = *circ2;
        }
        let mut dist = s.circle2.location().distance(s.circle1.location());
        if r1 - dist - r2 > tol {
            s.intersection = 0;
            s.nbr_sol = 2;
            s.well_done = true;
        } else if (r1 - dist - r2).abs() <= tol {
            s.intersection = 1;
            if s.sameradius {
                s.nbr_sol = 0;
                s.well_done = true;
            } else {
                s.nbr_sol = 2;
                s.well_done = true;
            }
        } else if dist + r2 - r1 > tol && r1 - dist + r2 > tol {
            s.intersection = 2;
            if s.sameradius {
                s.nbr_sol = 2;
                s.well_done = true;
            } else {
                s.nbr_sol = 3;
                s.well_done = true;
            }
        } else if (r1 - dist + r2).abs() <= tol {
            s.intersection = 3;
            if s.sameradius {
                s.nbr_sol = 2;
                s.well_done = true;
            } else {
                s.nbr_sol = 3;
                s.well_done = true;
            }
        } else {
            s.intersection = 4;
            if s.sameradius {
                s.nbr_sol = 3;
                s.well_done = true;
            } else {
                s.nbr_sol = 4;
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2dBisec::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        let mut tol = 1e-14;
        let mut bissol: Bisec = Bisec::default();
        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            let mut xcencir1 = self.circle1.location().x();
            let mut ycencir1 = self.circle1.location().y();
            let mut xcencir2 = self.circle2.location().x();
            let mut ycencir2 = self.circle2.location().y();
            let mut dist = self.circle1.location().distance(self.circle2.location());
            let mut pcen = Pnt2d::new((xcencir1 + xcencir2) / 2.0, (ycencir1 + ycencir2) / 2.0);
            let mut dircen: Dir2d = Dir2d::default();
            let mut medcen: Dir2d = Dir2d::default();
            if dist > tol {
                dircen = dir2d(xcencir2 - xcencir1, ycencir2 - ycencir1);
                medcen = dir2d(ycencir2 - ycencir1, xcencir1 - xcencir2);
            }
            let mut dirx = Dir2d::DX;
            let mut acenx = Ax2d::new(pcen, dirx);
            let mut acencen = Ax2d::new(pcen, dircen);
            let mut r1 = self.circle1.radius();
            let mut r2 = self.circle2.radius();
            if self.nbr_sol == 1 && self.intersection == 0 {
                let mut r: f64;
                if index == 1 {
                    r = (r1 + r2) / 2.0;
                } else {
                    r = (r1 - r2) / 2.0;
                }
                let mut c = circ2d(&acenx, r);
                bissol = Bisec::Circle(c);
            } else if self.nbr_sol == 2 && self.intersection == 1 {
                if index == 1 {
                    let mut e = elips2d(
                        &acencen,
                        (r1 + r2) / 2.0,
                        ((r1 * r1 + r2 * r2 - dist * dist) / 4.0 + r1 * r2 / 2.0).sqrt(),
                    );
                    bissol = Bisec::Ellipse(e);
                } else if index == 2 {
                    let mut l = Lin2d::new(*self.circle1.location(), dircen);
                    bissol = Bisec::Line(l);
                }
            } else if self.nbr_sol == 2 && self.intersection == 0 {
                if index == 1 {
                    if (xcencir2 - xcencir1).abs() < tol && (ycencir2 - ycencir1).abs() < tol {
                        let mut c = circ2d(&acenx, (r1 + r2) / 2.0);
                        bissol = Bisec::Circle(c);
                    } else {
                        let mut e = elips2d(
                            &acencen,
                            (r1 + r2) / 2.0,
                            ((r1 * r1 + r2 * r2 - dist * dist) / 4.0 + r1 * r2 / 2.0).sqrt(),
                        );
                        bissol = Bisec::Ellipse(e);
                    }
                } else if index == 2 {
                    if (xcencir2 - xcencir1).abs() < tol && (ycencir2 - ycencir1).abs() < tol {
                        let mut c = circ2d(&acencen, (r1 - r2) / 2.0);
                        bissol = Bisec::Circle(c);
                    } else {
                        let mut e = elips2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            ((r1 * r1 + r2 * r2 - dist * dist) / 4.0 - r1 * r2 / 2.0).sqrt(),
                        );
                        bissol = Bisec::Ellipse(e);
                    }
                }
            } else if self.intersection == 2 {
                if self.sameradius {
                    if index == 1 {
                        let mut l = Lin2d::new(pcen, medcen);
                        bissol = Bisec::Line(l);
                    } else if index == 2 {
                        let mut e = elips2d(&acencen, r1, (r1 * r1 - dist * dist / 4.0).sqrt());
                        bissol = Bisec::Ellipse(e);
                    }
                } else {
                    if index == 1 {
                        let mut h1: Hypr2d;
                        h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1);
                    } else if index == 2 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1.other_branch());
                    } else if index == 3 {
                        let mut e = elips2d(
                            &acencen,
                            (r1 + r2) / 2.0,
                            ((r1 * r1 + r2 * r2 - dist * dist) / 4.0 + r1 * r2 / 2.0).sqrt(),
                        );
                        bissol = Bisec::Ellipse(e);
                    }
                }
            } else if self.intersection == 3 {
                if self.sameradius {
                    if index == 1 {
                        let mut l = Lin2d::new(pcen, dircen);
                        bissol = Bisec::Line(l);
                    } else if index == 2 {
                        let mut l = Lin2d::new(pcen, medcen);
                        bissol = Bisec::Line(l);
                    }
                } else {
                    if index == 1 {
                        let mut l = Lin2d::new(pcen, dircen);
                        bissol = Bisec::Line(l);
                    } else if index == 2 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1);
                    } else if index == 3 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1.other_branch());
                    }
                }
            } else if self.intersection == 4 {
                if self.sameradius {
                    if index == 1 {
                        let mut l = Lin2d::new(pcen, medcen);
                        bissol = Bisec::Line(l);
                    } else if index == 2 {
                        let mut h1 = hypr2d(&acencen, r1, (dist * dist - 4.0 * r1 * r1).sqrt() / 2.0);
                        bissol = Bisec::Hyperbola(h1);
                    } else if index == 3 {
                        let mut h1 = hypr2d(&acencen, r1, (dist * dist - 4.0 * r1 * r1).sqrt() / 2.0);
                        bissol = Bisec::Hyperbola(h1.other_branch());
                    }
                } else {
                    if index == 1 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1);
                    } else if index == 2 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 - r2) / 2.0,
                            (dist * dist - (r1 - r2) * (r1 - r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1.other_branch());
                    } else if index == 3 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 + r2) / 2.0,
                            (dist * dist - (r1 + r2) * (r1 + r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1);
                    } else if index == 4 {
                        let mut h1 = hypr2d(
                            &acencen,
                            (r1 + r2) / 2.0,
                            (dist * dist - (r1 + r2) * (r1 + r2)).sqrt() / 2.0,
                        );
                        bissol = Bisec::Hyperbola(h1.other_branch());
                    }
                }
            }
        }
        Ok(bissol)
    }

    /// GccAna_Circ2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2dBisec::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.nbr_sol)
    }
}
