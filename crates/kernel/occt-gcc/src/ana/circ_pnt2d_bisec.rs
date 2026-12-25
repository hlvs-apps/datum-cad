// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_CircPnt2dBisec.

use crate::bisec::Bisec;
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, elips2d, hypr2d};
use occt_gp::{Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d};

#[derive(Clone, Debug)]
pub struct CircPnt2dBisec {
    well_done: bool,
    nbr_sol: i32,
    circle: Circ2d,
    point: Pnt2d,
    theposition: i32,
    my_tolerance: f64,
}

impl CircPnt2dBisec {
    fn empty() -> CircPnt2dBisec {
        CircPnt2dBisec {
            well_done: false,
            nbr_sol: 0,
            circle: Circ2d::default(),
            point: Pnt2d::default(),
            theposition: 0,
            my_tolerance: 0.0,
        }
    }

    /// GccAna_CircPnt2dBisec::GccAna_CircPnt2dBisec(gp_Circ2d Circle, gp_Pnt2d Point)
    pub fn circ_pnt(circle: &Circ2d, point: &Pnt2d) -> Result<CircPnt2dBisec> {
        let mut s = CircPnt2dBisec::empty();

        s.circle = *circle;
        s.point = *point;
        s.my_tolerance = 1e-10;
        s.define_solutions()?;
        Ok(s)
    }

    /// GccAna_CircPnt2dBisec::GccAna_CircPnt2dBisec(gp_Circ2d Circle, gp_Pnt2d Point, double Tolerance)
    pub fn circ_pnt_tol(circle: &Circ2d, point: &Pnt2d, tolerance: f64) -> Result<CircPnt2dBisec> {
        let mut s = CircPnt2dBisec::empty();

        s.circle = *circle;
        s.point = *point;
        s.my_tolerance = 1e-10;
        if s.my_tolerance < tolerance {
            s.my_tolerance = tolerance;
        }
        s.define_solutions()?;
        Ok(s)
    }

    /// GccAna_CircPnt2dBisec::DefineSolutions()
    pub fn define_solutions(&mut self) -> Result<()> {
        let mut dist = self.circle.radius() - self.point.distance(self.circle.location());
        if dist.abs() < self.my_tolerance {
            self.theposition = 0;
            self.nbr_sol = 1;
        } else if dist > 0.0 {
            self.theposition = -1;
            self.nbr_sol = 1;
        } else {
            self.theposition = 1;
            self.nbr_sol = 2;
        }
        self.well_done = true;
        Ok(())
    }

    /// GccAna_CircPnt2dBisec::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        let mut bissol: Bisec;
        let mut xpoint = self.point.x();
        let mut ypoint = self.point.y();
        let mut xcencir = self.circle.location().x();
        let mut ycencir = self.circle.location().y();
        let mut r1 = self.circle.radius();
        let mut dist = self.point.distance(self.circle.location());
        if dist < self.my_tolerance {
            let mut biscirpnt1 = circ2d(&Ax2d::new(self.point, Dir2d::DX), r1 / 2.0);
            bissol = Bisec::Circle(biscirpnt1);
        } else {
            let mut center = Pnt2d::new((xpoint + xcencir) / 2.0, (ypoint + ycencir) / 2.0);
            let mut majax = Ax2d::new(center, dir2d(xpoint - xcencir, ypoint - ycencir));
            // The point is inside the circle
            if self.theposition == -1 {
                let mut biscirpnt = elips2d(&majax, r1 / 2.0, (r1 * r1 - dist * dist).sqrt() / 2.0);
                bissol = Bisec::Ellipse(biscirpnt);
            } else if self.theposition == 0 {
                // The point is on the circle
                // There is only one solution : straight line passing through point and the center
                // Of the circle
                let mut dirsol: Dir2d;
                if self.circle.is_direct() {
                    dirsol = dir2d(xcencir - xpoint, ycencir - ypoint);
                } else {
                    dirsol = dir2d(xpoint - xcencir, ypoint - ycencir);
                }
                let mut biscirpnt = Lin2d::new(self.point, dirsol);
                bissol = Bisec::Line(biscirpnt);
            } else {
                // The point is outside of the circle
                // There are two solutions : two main branches of the hyperbola
                let mut d1 = (dist * dist - r1 * r1).sqrt() / 2.0;
                let mut d2 = r1 / 2.0;
                if index == 1 {
                    let mut biscirpnt1 = hypr2d(&majax, d2, d1);
                    bissol = Bisec::Hyperbola(biscirpnt1);
                } else {
                    let mut biscirpnt1 = hypr2d(&majax, d2, d1);
                    let mut biscirpnt2 = biscirpnt1.other_branch();
                    bissol = Bisec::Hyperbola(biscirpnt2);
                }
            }
        }
        Ok(bissol)
    }

    /// GccAna_CircPnt2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_CircPnt2dBisec::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }
}
