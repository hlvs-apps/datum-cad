// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc_Circ2d3Tan.

use super::curve_tool::QualifiedCurve;
use super::Circ2d3TanIter;
use crate::ana;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::Arr1;
use occt_geom::CurveType;
use occt_gp::{Circ2d, Pnt2d};

#[derive(Clone, Debug)]
pub struct Circ2d3Tan {
    cirsol: Arr1<Circ2d>,
    nbr_sol: f64,
    well_done: bool,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    qualifier3: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    the_same3: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    pnttg3sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    par3sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
    pararg3: Arr1<f64>,
}

impl Circ2d3Tan {
    fn empty(n: i32) -> Circ2d3Tan {
        Circ2d3Tan {
            cirsol: Arr1::new(n),
            nbr_sol: 0.0,
            well_done: false,
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            qualifier3: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            the_same3: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            pnttg3sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            par3sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
            pararg3: Arr1::new(n),
        }
    }

    /// Geom2dGcc_Circ2d3Tan::Geom2dGcc_Circ2d3Tan(Geom2dGcc_QualifiedCurve Qualified1, Geom2dGcc_QualifiedCurve Qualified2, Geom2dGcc_QualifiedCurve Qualified3, double Tolerance, double Param1, double Param2, double Param3)
    pub fn curve_curve_curve(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        qualified3: &QualifiedCurve,
        tolerance: f64,
        param1: f64,
        param2: f64,
        param3: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(16);

        let c1 = qualified1.qualified();
        let c2 = qualified2.qualified();
        let c3 = qualified3.qualified();
        let type1 = c1.get_type();
        let type2 = c2.get_type();
        let type3 = c3.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0.0;
        if (type1 == CurveType::Line || type1 == CurveType::Circle)
            && (type2 == CurveType::Line || type2 == CurveType::Circle)
            && (type3 == CurveType::Line || type3 == CurveType::Circle)
        {
            if type1 == CurveType::Circle {
                let ccc1 = c1.circle()?;
                let c1_2 = ccc1;
                let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                if type2 == CurveType::Circle {
                    let ccc2 = c2.circle()?;
                    let c2_2 = ccc2;
                    let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
                    if type3 == CurveType::Circle {
                        let ccc3 = c3.circle()?;
                        let c3_2 = ccc3;
                        let qc3 = QualifiedCirc::new(c3_2, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_circ_circ(&qc1, &qc2, &qc3, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                                s.qualifier3.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 1, 2, 3)?;
                    } else {
                        let ll3 = c3.line()?;
                        let l3 = ll3;
                        let ql3 = QualifiedLin::new(l3, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_circ_lin(&qc1, &qc2, &ql3, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                                s.qualifier3.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 1, 2, 3)?;
                    }
                } else {
                    let ll2 = c2.line()?;
                    let l2 = ll2;
                    let ql2 = QualifiedLin::new(l2, qualified2.qualifier());
                    if type3 == CurveType::Circle {
                        let ccc3 = c3.circle()?;
                        let c3_2 = ccc3;
                        let qc3 = QualifiedCirc::new(c3_2, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_circ_lin(&qc1, &qc3, &ql2, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier3.set(i, out2)?;
                                s.qualifier2.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 1, 3, 2)?;
                    } else {
                        let ll3 = c3.line()?;
                        let l3 = ll3;
                        let ql3 = QualifiedLin::new(l3, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_lin_lin(&qc1, &ql2, &ql3, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                                s.qualifier3.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 1, 2, 3)?;
                    }
                }
            } else {
                let ll1 = c1.line()?;
                let l1 = ll1;
                let ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                if type2 == CurveType::Circle {
                    let ccc2 = c2.circle()?;
                    let c2_2 = ccc2;
                    let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
                    if type3 == CurveType::Circle {
                        let ccc3 = c3.circle()?;
                        let c3_2 = ccc3;
                        let qc3 = QualifiedCirc::new(c3_2, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_circ_lin(&qc2, &qc3, &ql1, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier3.set(i, out1)?;
                                s.qualifier1.set(i, out2)?;
                                s.qualifier2.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 3, 1, 2)?;
                    } else {
                        let ll3 = c3.line()?;
                        let l3 = ll3;
                        let ql3 = QualifiedLin::new(l3, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_lin_lin(&qc2, &ql1, &ql3, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier2.set(i, out1)?;
                                s.qualifier1.set(i, out2)?;
                                s.qualifier3.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 2, 1, 3)?;
                    }
                } else {
                    let ll2 = c2.line()?;
                    let l2 = ll2;
                    let ql2 = QualifiedLin::new(l2, qualified2.qualifier());
                    if type3 == CurveType::Circle {
                        let ccc3 = c3.circle()?;
                        let c3_2 = ccc3;
                        let qc3 = QualifiedCirc::new(c3_2, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::circ_lin_lin(&qc3, &ql2, &ql1, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier3.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                                s.qualifier1.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 3, 2, 1)?;
                    } else {
                        let ll3 = c3.line()?;
                        let l3 = ll3;
                        let ql3 = QualifiedLin::new(l3, qualified3.qualifier());
                        let circ = ana::Circ2d3Tan::lin_lin_lin(&ql1, &ql2, &ql3, tolerance)?;
                        s.well_done = circ.is_done();
                        s.nbr_sol = circ.nb_solutions()? as f64;
                        let mut i = 1;
                        while i as f64 <= s.nbr_sol {
                            occt_parallel::tick();
                            {
                                let (out1, out2, out3) = circ.which_qualifier(i)?;
                                s.qualifier1.set(i, out1)?;
                                s.qualifier2.set(i, out2)?;
                                s.qualifier3.set(i, out3)?;
                            }
                            i += 1;
                        }
                        s.results_ana(&circ, 1, 2, 3)?;
                    }
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
            let qc3 = QualifiedCurve::new(c3, qualified3.qualifier());
            let circ = Circ2d3TanIter::curve_curve_curve(&qc1, &qc2, &qc3, param1, param2, param3, tolerance)?;
            s.well_done = circ.is_done();
            s.nbr_sol = 1.0;
            if s.well_done {
                s.cirsol.set(1, circ.this_solution()?)?;
                if circ.is_the_same1()? {
                    s.the_same1.set(1, 1)?;
                } else {
                    s.the_same1.set(1, 0)?;
                }
                if circ.is_the_same2()? {
                    s.the_same2.set(1, 1)?;
                } else {
                    s.the_same2.set(1, 0)?;
                }
                if circ.is_the_same3()? {
                    s.the_same3.set(1, 1)?;
                } else {
                    s.the_same3.set(1, 0)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pnttg2sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency3()?;
                    s.par3sol.set(1, out1)?;
                    s.pararg3.set(1, out2)?;
                    s.pnttg3sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                    s.qualifier2.set(1, out2)?;
                    s.qualifier3.set(1, out3)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3Tan::Geom2dGcc_Circ2d3Tan(Geom2dGcc_QualifiedCurve Qualified1, Geom2dGcc_QualifiedCurve Qualified2, occ::handle<Geom2d_Point> Point, double Tolerance, double Param1, double Param2)
    pub fn curve_curve_pnt(
        qualified1: &QualifiedCurve,
        qualified2: &QualifiedCurve,
        point: &Pnt2d,
        tolerance: f64,
        param1: f64,
        param2: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(20);

        let c1 = qualified1.qualified();
        let c2 = qualified2.qualified();
        let type1 = c1.get_type();
        let type2 = c2.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0.0;
        if (type1 == CurveType::Line || type1 == CurveType::Circle)
            && (type2 == CurveType::Line || type2 == CurveType::Circle)
        {
            if type1 == CurveType::Circle {
                let ccc1 = c1.circle()?;
                let c1_2 = ccc1;
                let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                if type2 == CurveType::Circle {
                    let ccc2 = c2.circle()?;
                    let c2_2 = ccc2;
                    let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
                    let circ = ana::Circ2d3Tan::circ_circ_pnt(&qc1, &qc2, point, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()? as f64;
                    let mut i = 1;
                    while i as f64 <= s.nbr_sol {
                        occt_parallel::tick();
                        {
                            let (out1, out2, out3) = circ.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                            s.qualifier3.set(i, out3)?;
                        }
                        i += 1;
                    }
                    s.results_ana(&circ, 1, 2, 3)?;
                } else {
                    let ll2 = c2.line()?;
                    let l2 = ll2;
                    let ql2 = QualifiedLin::new(l2, qualified2.qualifier());
                    let circ = ana::Circ2d3Tan::circ_lin_pnt(&qc1, &ql2, point, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()? as f64;
                    let mut i = 1;
                    while i as f64 <= s.nbr_sol {
                        occt_parallel::tick();
                        {
                            let (out1, out2, out3) = circ.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                            s.qualifier3.set(i, out3)?;
                        }
                        i += 1;
                    }
                    s.results_ana(&circ, 1, 2, 3)?;
                }
            } else {
                let ll1 = c1.line()?;
                let l1 = ll1;
                let ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                if type2 == CurveType::Circle {
                    let ccc2 = c2.circle()?;
                    let c2_2 = ccc2;
                    let qc2 = QualifiedCirc::new(c2_2, qualified2.qualifier());
                    let circ = ana::Circ2d3Tan::circ_lin_pnt(&qc2, &ql1, point, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()? as f64;
                    let mut i = 1;
                    while i as f64 <= s.nbr_sol {
                        occt_parallel::tick();
                        {
                            let (out1, out2, out3) = circ.which_qualifier(i)?;
                            s.qualifier2.set(i, out1)?;
                            s.qualifier1.set(i, out2)?;
                            s.qualifier3.set(i, out3)?;
                        }
                        i += 1;
                    }
                    s.results_ana(&circ, 2, 1, 3)?;
                } else {
                    let ll2 = c2.line()?;
                    let l2 = ll2;
                    let ql2 = QualifiedLin::new(l2, qualified2.qualifier());
                    let circ = ana::Circ2d3Tan::lin_lin_pnt(&ql1, &ql2, point, tolerance)?;
                    s.well_done = circ.is_done();
                    s.nbr_sol = circ.nb_solutions()? as f64;
                    let mut i = 1;
                    while i as f64 <= s.nbr_sol {
                        occt_parallel::tick();
                        {
                            let (out1, out2, out3) = circ.which_qualifier(i)?;
                            s.qualifier1.set(i, out1)?;
                            s.qualifier2.set(i, out2)?;
                            s.qualifier3.set(i, out3)?;
                        }
                        i += 1;
                    }
                    s.results_ana(&circ, 1, 2, 3)?;
                }
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let qc2 = QualifiedCurve::new(c2, qualified2.qualifier());
            let circ = Circ2d3TanIter::curve_curve_pnt(&qc1, &qc2, point, param1, param2, tolerance)?;
            s.well_done = circ.is_done();
            s.nbr_sol = 1.0;
            if s.well_done {
                s.cirsol.set(1, circ.this_solution()?)?;
                if circ.is_the_same1()? {
                    s.the_same1.set(1, 1)?;
                } else {
                    s.the_same1.set(1, 0)?;
                }
                if circ.is_the_same2()? {
                    s.the_same2.set(1, 1)?;
                } else {
                    s.the_same2.set(1, 0)?;
                }
                if circ.is_the_same3()? {
                    s.the_same3.set(1, 1)?;
                } else {
                    s.the_same3.set(1, 0)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pnttg2sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency3()?;
                    s.par3sol.set(1, out1)?;
                    s.pararg3.set(1, out2)?;
                    s.pnttg3sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                    s.qualifier2.set(1, out2)?;
                    s.qualifier3.set(1, out3)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3Tan::Geom2dGcc_Circ2d3Tan(Geom2dGcc_QualifiedCurve Qualified1, occ::handle<Geom2d_Point> Point1, occ::handle<Geom2d_Point> Point2, double Tolerance, double Param1)
    pub fn curve_pnt_pnt(
        qualified1: &QualifiedCurve,
        point1: &Pnt2d,
        point2: &Pnt2d,
        tolerance: f64,
        param1: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(16);

        let c1 = qualified1.qualified();
        let type1 = c1.get_type();
        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0.0;
        if type1 == CurveType::Line || type1 == CurveType::Circle {
            if type1 == CurveType::Circle {
                let ccc1 = c1.circle()?;
                let c1_2 = ccc1;
                let qc1 = QualifiedCirc::new(c1_2, qualified1.qualifier());
                let circ = ana::Circ2d3Tan::circ_pnt_pnt(&qc1, point1, point2, tolerance)?;
                s.well_done = circ.is_done();
                s.nbr_sol = circ.nb_solutions()? as f64;
                let mut i = 1;
                while i as f64 <= s.nbr_sol {
                    occt_parallel::tick();
                    {
                        let (out1, out2, out3) = circ.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                        s.qualifier3.set(i, out3)?;
                    }
                    i += 1;
                }
                s.results_ana(&circ, 1, 2, 3)?;
            } else {
                let ll1 = c1.line()?;
                let l1 = ll1;
                let ql1 = QualifiedLin::new(l1, qualified1.qualifier());
                let circ = ana::Circ2d3Tan::lin_pnt_pnt(&ql1, point1, point2, tolerance)?;
                s.well_done = circ.is_done();
                s.nbr_sol = circ.nb_solutions()? as f64;
                let mut i = 1;
                while i as f64 <= s.nbr_sol {
                    occt_parallel::tick();
                    {
                        let (out1, out2, out3) = circ.which_qualifier(i)?;
                        s.qualifier1.set(i, out1)?;
                        s.qualifier2.set(i, out2)?;
                        s.qualifier3.set(i, out3)?;
                    }
                    i += 1;
                }
                s.results_ana(&circ, 1, 2, 3)?;
            }
        } else {
            let qc1 = QualifiedCurve::new(c1, qualified1.qualifier());
            let circ = Circ2d3TanIter::curve_pnt_pnt(&qc1, point1, point2, param1, tolerance)?;
            s.well_done = circ.is_done();
            s.nbr_sol = 1.0;
            if s.well_done {
                s.cirsol.set(1, circ.this_solution()?)?;
                if circ.is_the_same1()? {
                    s.the_same1.set(1, 1)?;
                } else {
                    s.the_same1.set(1, 0)?;
                }
                if circ.is_the_same2()? {
                    s.the_same2.set(1, 1)?;
                } else {
                    s.the_same2.set(1, 0)?;
                }
                if circ.is_the_same3()? {
                    s.the_same3.set(1, 1)?;
                } else {
                    s.the_same3.set(1, 0)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency1()?;
                    s.par1sol.set(1, out1)?;
                    s.pararg1.set(1, out2)?;
                    s.pnttg1sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency2()?;
                    s.par2sol.set(1, out1)?;
                    s.pararg2.set(1, out2)?;
                    s.pnttg2sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.tangency3()?;
                    s.par3sol.set(1, out1)?;
                    s.pararg3.set(1, out2)?;
                    s.pnttg3sol.set(1, out3)?;
                }
                {
                    let (out1, out2, out3) = circ.which_qualifier()?;
                    s.qualifier1.set(1, out1)?;
                    s.qualifier2.set(1, out2)?;
                    s.qualifier3.set(1, out3)?;
                }
            }
        }
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3Tan::Geom2dGcc_Circ2d3Tan(occ::handle<Geom2d_Point> Point1, occ::handle<Geom2d_Point> Point2, occ::handle<Geom2d_Point> Point3, double Tolerance)
    pub fn pnt_pnt_pnt(point1: &Pnt2d, point2: &Pnt2d, point3: &Pnt2d, tolerance: f64) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(2);

        // Closed forms do for lines, circles and points.
        s.nbr_sol = 0.0;
        let circ = ana::Circ2d3Tan::pnt_pnt_pnt(point1, point2, point3, tolerance)?;
        s.well_done = circ.is_done();
        s.nbr_sol = circ.nb_solutions()? as f64;
        let mut i = 1;
        while i as f64 <= s.nbr_sol {
            occt_parallel::tick();
            {
                let (out1, out2, out3) = circ.which_qualifier(i)?;
                s.qualifier1.set(i, out1)?;
                s.qualifier2.set(i, out2)?;
                s.qualifier3.set(i, out3)?;
            }
            i += 1;
        }
        s.results_ana(&circ, 1, 2, 3)?;
        Ok(s)
    }

    /// Geom2dGcc_Circ2d3Tan::Results(GccAna_Circ2d3Tan Circ, int Rank1, int Rank2, int Rank3)
    pub fn results_ana(&mut self, circ: &ana::Circ2d3Tan, rank1: i32, rank2: i32, rank3: i32) -> Result<()> {
        let mut j = 1;
        while j as f64 <= self.nbr_sol {
            occt_parallel::tick();
            self.cirsol.set(j, circ.this_solution(j)?)?;
            let mut i1 = 0;
            let mut i2 = 0;
            let mut i3 = 0;
            if circ.is_the_same1(j)? {
                i1 = 1;
            }
            if circ.is_the_same2(j)? {
                i2 = 1;
            }
            if circ.is_the_same3(j)? {
                i3 = 1;
            }
            if rank1 == 1 {
                self.the_same1.set(j, i1)?;
                if i1 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency1(j)?;
                        self.par1sol.set(j, out1)?;
                        self.pararg1.set(j, out2)?;
                        self.pnttg1sol.set(j, out3)?;
                    }
                }
            } else if rank1 == 2 {
                self.the_same1.set(j, i2)?;
                if i2 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency2(j)?;
                        self.par1sol.set(j, out1)?;
                        self.pararg1.set(j, out2)?;
                        self.pnttg1sol.set(j, out3)?;
                    }
                }
            } else if rank1 == 3 {
                self.the_same1.set(j, i3)?;
                if i3 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency3(j)?;
                        self.par1sol.set(j, out1)?;
                        self.pararg1.set(j, out2)?;
                        self.pnttg1sol.set(j, out3)?;
                    }
                }
            }
            if rank2 == 1 {
                self.the_same2.set(j, i1)?;
                if i1 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency1(j)?;
                        self.par2sol.set(j, out1)?;
                        self.pararg2.set(j, out2)?;
                        self.pnttg2sol.set(j, out3)?;
                    }
                }
            } else if rank2 == 2 {
                self.the_same2.set(j, i2)?;
                if i2 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency2(j)?;
                        self.par2sol.set(j, out1)?;
                        self.pararg2.set(j, out2)?;
                        self.pnttg2sol.set(j, out3)?;
                    }
                }
            } else if rank2 == 3 {
                self.the_same2.set(j, i3)?;
                if i3 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency3(j)?;
                        self.par2sol.set(j, out1)?;
                        self.pararg2.set(j, out2)?;
                        self.pnttg2sol.set(j, out3)?;
                    }
                }
            }
            if rank3 == 1 {
                self.the_same3.set(j, i1)?;
                if i1 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency1(j)?;
                        self.par3sol.set(j, out1)?;
                        self.pararg3.set(j, out2)?;
                        self.pnttg3sol.set(j, out3)?;
                    }
                }
            } else if rank3 == 2 {
                self.the_same3.set(j, i2)?;
                if i2 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency2(j)?;
                        self.par3sol.set(j, out1)?;
                        self.pararg3.set(j, out2)?;
                        self.pnttg3sol.set(j, out3)?;
                    }
                }
            } else if rank3 == 3 {
                self.the_same3.set(j, i3)?;
                if i3 == 0 {
                    {
                        let (out1, out2, out3) = circ.tangency3(j)?;
                        self.par3sol.set(j, out1)?;
                        self.pararg3.set(j, out2)?;
                        self.pnttg3sol.set(j, out3)?;
                    }
                }
            }
            j += 1;
        }
        Ok(())
    }

    /// Geom2dGcc_Circ2d3Tan::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// Geom2dGcc_Circ2d3Tan::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol as i32)
    }

    /// Geom2dGcc_Circ2d3Tan::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// Geom2dGcc_Circ2d3Tan::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2, GccEnt_Position Qualif3)
    pub fn which_qualifier(&self, index: i32) -> Result<(Position, Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;
        let qualif3: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
            qualif2 = self.qualifier2.at(index)?;
            qualif3 = self.qualifier3.at(index)?;
        }
        Ok((qualif1, qualif2, qualif3))
    }

    /// Geom2dGcc_Circ2d3Tan::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index as f64 > self.nbr_sol {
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

    /// Geom2dGcc_Circ2d3Tan::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index as f64 > self.nbr_sol {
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

    /// Geom2dGcc_Circ2d3Tan::Tangency3(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency3(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same3.at(index)? == 0 {
                par_sol = self.par3sol.at(index)?;
                par_arg = self.pararg3.at(index)?;
                pnt_sol = self.pnttg3sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// Geom2dGcc_Circ2d3Tan::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same1.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// Geom2dGcc_Circ2d3Tan::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same2.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// Geom2dGcc_Circ2d3Tan::IsTheSame3(int Index)
    pub fn is_the_same3(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index as f64 > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same3.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}
