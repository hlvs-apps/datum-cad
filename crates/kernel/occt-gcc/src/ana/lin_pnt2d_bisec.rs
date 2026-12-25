// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_LinPnt2dBisec.

use crate::bisec::Bisec;
use crate::error::{Error, Result};
use crate::util::{dir2d, parab2d};
use occt_gp::{Ax2d, Lin2d, Pnt2d, XY};

#[derive(Clone, Debug)]
pub struct LinPnt2dBisec {
    well_done: bool,
    bissol: Bisec,
}

impl LinPnt2dBisec {
    fn empty() -> LinPnt2dBisec {
        LinPnt2dBisec {
            well_done: false,
            bissol: Bisec::default(),
        }
    }

    /// GccAna_LinPnt2dBisec::GccAna_LinPnt2dBisec(gp_Lin2d Line1, gp_Pnt2d Point2)
    pub fn lin_pnt(line1: &Lin2d, point2: &Pnt2d) -> Result<LinPnt2dBisec> {
        let mut s = LinPnt2dBisec::empty();

        s.well_done = false;
        let mut xdir = line1.direction().x();
        let mut ydir = line1.direction().y();
        let mut xloc = line1.location().x();
        let mut yloc = line1.location().y();
        let mut dist = line1.distance(point2);
        // If ( dist > gp::Resolution()) {
        if dist > 1e-10 {
            let mut xpoint2 = point2.x();
            let mut ypoint2 = point2.y();
            if -ydir * (xpoint2 - xloc) + xdir * (ypoint2 - yloc) > 0.0 {
                let mut axeparab = Ax2d::new(
                    Pnt2d::from_xy(point2.xy() - dist / 2.0 * XY::new(-ydir, xdir)),
                    dir2d(-ydir, xdir),
                );
                let mut bislinpnt = parab2d(&axeparab, dist / 2.0);
                s.bissol = Bisec::Parabola(bislinpnt);
            } else {
                let mut axeparab = Ax2d::new(
                    Pnt2d::from_xy(point2.xy() + dist / 2.0 * XY::new(-ydir, xdir)),
                    dir2d(ydir, -xdir),
                );
                let mut bislinpnt = parab2d(&axeparab, dist / 2.0);
                s.bissol = Bisec::Parabola(bislinpnt);
            }
            s.well_done = true;
        } else {
            let mut bislinpnt = Lin2d::new(*point2, dir2d(-ydir, xdir));
            s.bissol = Bisec::Line(bislinpnt);
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_LinPnt2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_LinPnt2dBisec::ThisSolution()
    pub fn this_solution(&self) -> Result<Bisec> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        Ok(self.bissol)
    }
}
