// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna against oracle/gcc_ana.cpp: every constructor on random and degenerate figures, 0 ulps.
mod common;
use common::*;
use occt_gcc::ana::*;
use occt_gcc::Result;

fn solve(name: &str, a: &mut In) -> Result<Vec<f64>> {
    let mut v = Vec::new();
    let (class, args) = name.split_once('.').unwrap();
    match class {
        "Circ2d2TanRad" => {
            let s = match args {
                "circ_circ" => Circ2d2TanRad::circ_circ(&a.qcirc(), &a.qcirc(), a.num(), a.num()),
                "circ_lin" => Circ2d2TanRad::circ_lin(&a.qcirc(), &a.qlin(), a.num(), a.num()),
                "circ_pnt" => Circ2d2TanRad::circ_pnt(&a.qcirc(), &a.pnt(), a.num(), a.num()),
                "lin_lin" => Circ2d2TanRad::lin_lin(&a.qlin(), &a.qlin(), a.num(), a.num()),
                "lin_pnt" => Circ2d2TanRad::lin_pnt(&a.qlin(), &a.pnt(), a.num(), a.num()),
                _ => Circ2d2TanRad::pnt_pnt(&a.pnt(), &a.pnt(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 is_the_same1 is_the_same2)
        }
        "Circ2d2TanOn" => {
            let s = match args {
                "circ_circ_lin" => Circ2d2TanOn::circ_circ_lin(&a.qcirc(), &a.qcirc(), &a.lin(), a.num()),
                "circ_circ_circ" => Circ2d2TanOn::circ_circ_circ(&a.qcirc(), &a.qcirc(), &a.circ(), a.num()),
                "circ_lin_lin" => Circ2d2TanOn::circ_lin_lin(&a.qcirc(), &a.qlin(), &a.lin(), a.num()),
                "circ_lin_circ" => Circ2d2TanOn::circ_lin_circ(&a.qcirc(), &a.qlin(), &a.circ(), a.num()),
                "circ_pnt_lin" => Circ2d2TanOn::circ_pnt_lin(&a.qcirc(), &a.pnt(), &a.lin(), a.num()),
                "circ_pnt_circ" => Circ2d2TanOn::circ_pnt_circ(&a.qcirc(), &a.pnt(), &a.circ(), a.num()),
                "lin_lin_lin" => Circ2d2TanOn::lin_lin_lin(&a.qlin(), &a.qlin(), &a.lin(), a.num()),
                "lin_lin_circ" => Circ2d2TanOn::lin_lin_circ(&a.qlin(), &a.qlin(), &a.circ(), a.num()),
                "lin_pnt_lin" => Circ2d2TanOn::lin_pnt_lin(&a.qlin(), &a.pnt(), &a.lin(), a.num()),
                "lin_pnt_circ" => Circ2d2TanOn::lin_pnt_circ(&a.qlin(), &a.pnt(), &a.circ(), a.num()),
                "pnt_pnt_lin" => Circ2d2TanOn::pnt_pnt_lin(&a.pnt(), &a.pnt(), &a.lin(), a.num()),
                _ => Circ2d2TanOn::pnt_pnt_circ(&a.pnt(), &a.pnt(), &a.circ(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 center_on3 is_the_same1 is_the_same2)
        }
        "Circ2d3Tan" => {
            let s = match args {
                "circ_circ_circ" => Circ2d3Tan::circ_circ_circ(&a.qcirc(), &a.qcirc(), &a.qcirc(), a.num()),
                "circ_circ_lin" => Circ2d3Tan::circ_circ_lin(&a.qcirc(), &a.qcirc(), &a.qlin(), a.num()),
                "circ_lin_lin" => Circ2d3Tan::circ_lin_lin(&a.qcirc(), &a.qlin(), &a.qlin(), a.num()),
                "lin_lin_lin" => Circ2d3Tan::lin_lin_lin(&a.qlin(), &a.qlin(), &a.qlin(), a.num()),
                "circ_circ_pnt" => Circ2d3Tan::circ_circ_pnt(&a.qcirc(), &a.qcirc(), &a.pnt(), a.num()),
                "circ_lin_pnt" => Circ2d3Tan::circ_lin_pnt(&a.qcirc(), &a.qlin(), &a.pnt(), a.num()),
                "lin_lin_pnt" => Circ2d3Tan::lin_lin_pnt(&a.qlin(), &a.qlin(), &a.pnt(), a.num()),
                "circ_pnt_pnt" => Circ2d3Tan::circ_pnt_pnt(&a.qcirc(), &a.pnt(), &a.pnt(), a.num()),
                "lin_pnt_pnt" => Circ2d3Tan::lin_pnt_pnt(&a.qlin(), &a.pnt(), &a.pnt(), a.num()),
                _ => Circ2d3Tan::pnt_pnt_pnt(&a.pnt(), &a.pnt(), &a.pnt(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 tangency3 is_the_same1 is_the_same2 is_the_same3)
        }
        "Circ2dTanCen" => {
            let s = match args {
                "circ_pnt" => Circ2dTanCen::circ_pnt(&a.qcirc(), &a.pnt(), a.num()),
                "lin_pnt" => Circ2dTanCen::lin_pnt(&a.lin(), &a.pnt()),
                _ => Circ2dTanCen::pnt_pnt(&a.pnt(), &a.pnt()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 is_the_same1)
        }
        "Circ2dTanOnRad" => {
            let s = match args {
                "circ_lin" => Circ2dTanOnRad::circ_lin(&a.qcirc(), &a.lin(), a.num(), a.num()),
                "circ_circ" => Circ2dTanOnRad::circ_circ(&a.qcirc(), &a.circ(), a.num(), a.num()),
                "lin_lin" => Circ2dTanOnRad::lin_lin(&a.qlin(), &a.lin(), a.num(), a.num()),
                "lin_circ" => Circ2dTanOnRad::lin_circ(&a.qlin(), &a.circ(), a.num(), a.num()),
                "pnt_lin" => Circ2dTanOnRad::pnt_lin(&a.pnt(), &a.lin(), a.num(), a.num()),
                _ => Circ2dTanOnRad::pnt_circ(&a.pnt(), &a.circ(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 center_on3 is_the_same1)
        }
        "Lin2d2Tan" => {
            let s = match args {
                "pnt_pnt" => Lin2d2Tan::pnt_pnt(&a.pnt(), &a.pnt(), a.num()),
                "circ_pnt" => Lin2d2Tan::circ_pnt(&a.qcirc(), &a.pnt(), a.num()),
                _ => Lin2d2Tan::circ_circ(&a.qcirc(), &a.qcirc(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2)
        }
        "Lin2dTanObl" => {
            let s = match args {
                "pnt_lin" => Lin2dTanObl::pnt_lin(&a.pnt(), &a.lin(), a.num()),
                _ => Lin2dTanObl::circ_lin(&a.qcirc(), &a.lin(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 intersection2)
        }
        "Lin2dTanPar" => {
            let s = match args {
                "pnt_lin" => Lin2dTanPar::pnt_lin(&a.pnt(), &a.lin()),
                _ => Lin2dTanPar::circ_lin(&a.qcirc(), &a.lin()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1)
        }
        "Lin2dTanPer" => {
            let s = match args {
                "pnt_lin" => Lin2dTanPer::pnt_lin(&a.pnt(), &a.lin()),
                "pnt_circ" => Lin2dTanPer::pnt_circ(&a.pnt(), &a.circ()),
                "circ_lin" => Lin2dTanPer::circ_lin(&a.qcirc(), &a.lin()),
                _ => Lin2dTanPer::circ_circ(&a.qcirc(), &a.circ()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 intersection2)
        }
        "Lin2dBisec" => {
            let s = Lin2dBisec::lin_lin(&a.lin(), &a.lin())?;
            answer!(v, s, this_solution intersection1 intersection2)
        }
        "Circ2dBisec" => {
            let s = Circ2dBisec::circ_circ(&a.circ(), &a.circ())?;
            answer!(v, s, this_solution)
        }
        "CircLin2dBisec" => {
            let s = CircLin2dBisec::circ_lin(&a.circ(), &a.lin())?;
            answer!(v, s, this_solution)
        }
        "CircPnt2dBisec" => {
            let s = match args {
                "circ_pnt" => CircPnt2dBisec::circ_pnt(&a.circ(), &a.pnt()),
                _ => CircPnt2dBisec::circ_pnt_tol(&a.circ(), &a.pnt(), a.num()),
            }?;
            answer!(v, s, this_solution)
        }
        "LinPnt2dBisec" => {
            let s = LinPnt2dBisec::lin_pnt(&a.lin(), &a.pnt())?;
            (s.is_done(), s.this_solution()).put(&mut v);
            Ok(v)
        }
        "Pnt2dBisec" => {
            let s = Pnt2dBisec::pnt_pnt(&a.pnt(), &a.pnt())?;
            (s.is_done(), s.has_solution(), s.this_solution()).put(&mut v);
            Ok(v)
        }
        _ => panic!("{name}"),
    }
}

#[test]
fn like_occt() {
    compare("gcc_ana", solve);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("gcc_ana_many", solve);
}

/// Figures that touch, coincide or almost do, of sizes from 1e-6 to 1e8.
#[test]
fn like_occt_related_figures() {
    compare("check_gcc_ana", solve);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_related_figures_many() {
    compare("check_gcc_ana_many", solve);
}
