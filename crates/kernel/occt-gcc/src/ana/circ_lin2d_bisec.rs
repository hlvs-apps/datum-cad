// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_CircLin2dBisec.

use crate::bisec::Bisec;
use crate::error::{Error, Result};
use crate::util::{dir2d, parab2d, RESOLUTION};
use occt_gp::{Ax2d, Circ2d, Lin2d, Parab2d, Pnt2d, XY};

#[derive(Clone, Debug)]
pub struct CircLin2dBisec {
    well_done: bool,
    nbr_sol: i32,
    circle: Circ2d,
    line: Lin2d,
}

impl CircLin2dBisec {
    fn empty() -> CircLin2dBisec {
        CircLin2dBisec {
            well_done: false,
            nbr_sol: 0,
            circle: Circ2d::default(),
            line: Lin2d::default(),
        }
    }

    /// GccAna_CircLin2dBisec::GccAna_CircLin2dBisec(gp_Circ2d Circle, gp_Lin2d Line)
    pub fn circ_lin(circle: &Circ2d, line: &Lin2d) -> Result<CircLin2dBisec> {
        let mut s = CircLin2dBisec::empty();
        s.circle = *circle;
        s.line = *line;

        // Initialization of fields :
        // Line     (straight line.)
        // NbrSol   (number of solution.)
        // WellDone (Boolean showing success or failure of algorithm)
        s.nbr_sol = 2;
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_CircLin2dBisec::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Bisec> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        let mut bissol: Bisec;
        let mut xdir = self.line.direction().x();
        let mut ydir = self.line.direction().y();
        let mut xloc = self.line.location().x();
        let mut yloc = self.line.location().y();
        let mut xcencir = self.circle.location().x();
        let mut ycencir = self.circle.location().y();
        let mut r1 = self.circle.radius();
        let mut dist = self.line.distance(self.circle.location());
        if (self.line.distance(self.circle.location()) - self.circle.radius()).abs() <= RESOLUTION && index == 1 {
            let mut biscirlin1 = Lin2d::new(*self.circle.location(), dir2d(-ydir, xdir));
            bissol = Bisec::Line(biscirlin1);
        } else {
            let mut signe: i32;
            if -ydir * (xcencir - xloc) + xdir * (ycencir - yloc) > 0.0 {
                signe = 1;
            } else {
                signe = -1;
            }
            let mut axeparab1: Ax2d;
            let mut biscirlin: Parab2d;
            if dist != r1 {
                if index == 1 {
                    axeparab1 = Ax2d::new(
                        Pnt2d::from_xy(XY::new(
                            xcencir + signe as f64 * ydir * (dist + r1) / 2.0,
                            ycencir - signe as f64 * xdir * (dist + r1) / 2.0,
                        )),
                        dir2d(-signe as f64 * ydir, signe as f64 * xdir),
                    );
                    biscirlin = parab2d(&axeparab1, (dist + r1) / 2.0);
                } else {
                    if dist < r1 {
                        axeparab1 = Ax2d::new(
                            Pnt2d::from_xy(XY::new(
                                xcencir + signe as f64 * ydir * (dist - r1) / 2.0,
                                ycencir - signe as f64 * xdir * (dist - r1) / 2.0,
                            )),
                            dir2d(signe as f64 * ydir, -signe as f64 * xdir),
                        );
                    } else {
                        axeparab1 = Ax2d::new(
                            Pnt2d::from_xy(XY::new(
                                xcencir + signe as f64 * ydir * (dist - r1) / 2.0,
                                ycencir - signe as f64 * xdir * (dist - r1) / 2.0,
                            )),
                            dir2d(-signe as f64 * ydir, signe as f64 * xdir),
                        );
                    }
                    biscirlin = parab2d(&axeparab1, (dist - r1).abs() / 2.0);
                }
                bissol = Bisec::Parabola(biscirlin);
            } else {
                axeparab1 = Ax2d::new(
                    Pnt2d::from_xy(XY::new(
                        xcencir + signe as f64 * ydir * (dist + r1) / 2.0,
                        ycencir - signe as f64 * xdir * (dist + r1) / 2.0,
                    )),
                    dir2d(signe as f64 * -ydir, signe as f64 * xdir),
                );
                biscirlin = parab2d(&axeparab1, r1);
                bissol = Bisec::Parabola(biscirlin);
            }
        }
        Ok(bissol)
    }

    /// GccAna_CircLin2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_CircLin2dBisec::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }
}
