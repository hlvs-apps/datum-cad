// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Pnt2dBisec.

use crate::error::{Error, Result};
use crate::util::{dir2d, dir2d_xy};
use occt_gp::{Lin2d, Pnt2d};

#[derive(Clone, Debug)]
pub struct Pnt2dBisec {
    well_done: bool,
    has_sol: bool,
    linsol: Lin2d,
}

impl Pnt2dBisec {
    fn empty() -> Pnt2dBisec {
        Pnt2dBisec {
            well_done: false,
            has_sol: false,
            linsol: Lin2d::default(),
        }
    }

    /// GccAna_Pnt2dBisec::GccAna_Pnt2dBisec(gp_Pnt2d Point1, gp_Pnt2d Point2)
    pub fn pnt_pnt(point1: &Pnt2d, point2: &Pnt2d) -> Result<Pnt2dBisec> {
        let mut s = Pnt2dBisec::empty();

        s.well_done = false;
        // If (Point1.Distance(Point2) > gp::Resolution()) {
        if point1.distance(point2) > 1e-10 {
            let mut dir1 = dir2d_xy(point2.xy() - point1.xy());
            s.linsol = Lin2d::new(
                Pnt2d::new((point2.x() + point1.x()) / 2.0, (point2.y() + point1.y()) / 2.0),
                dir2d(-dir1.y(), dir1.x()),
            );
            s.has_sol = true;
            s.well_done = true;
        } else {
            s.has_sol = false;
            s.well_done = true;
        }
        Ok(s)
    }

    /// GccAna_Pnt2dBisec::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Pnt2dBisec::HasSolution()
    pub fn has_solution(&self) -> Result<bool> {
        Ok(self.has_sol)
    }

    /// GccAna_Pnt2dBisec::ThisSolution()
    pub fn this_solution(&self) -> Result<Lin2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        } else if !self.has_sol {
            return Err(Error::NoSolution);
        }
        Ok(self.linsol)
    }
}
