// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dGcc against oracle/gcc_geom2d.cpp: every constructor on lines, circles, ellipses and splines, 0 ulps.
mod common;
use common::*;
use occt_gcc::geom2d::*;
use occt_gcc::Result;

fn solve(name: &str, a: &mut In) -> Result<Vec<f64>> {
    let mut v = Vec::new();
    let (class, args) = name.split_once('.').unwrap();
    // The arguments in the order of the C++ constructor: qualified curves first.
    let q: Vec<_> = args.split('_').take_while(|k| *k == "curve").map(|_| ()).collect();
    let on = matches!(class, "Circ2d2TanOn" | "Circ2dTanOnRad") as usize;
    let nq = q
        .len()
        .saturating_sub(if args.ends_with("curve") && args.split('_').all(|k| k == "curve") {
            on
        } else {
            0
        });
    let curves: Vec<_> = (0..nq).map(|_| a.qcurve()).collect();
    let q: Vec<QualifiedCurve> = curves.iter().map(|(c, p)| QualifiedCurve::new(c, *p)).collect();
    match class {
        "Circ2d2TanRad" => {
            let s = match args {
                "curve_curve" => Circ2d2TanRad::curve_curve(&q[0], &q[1], a.num(), a.num()),
                "curve_pnt" => Circ2d2TanRad::curve_pnt(&q[0], &a.pnt(), a.num(), a.num()),
                _ => Circ2d2TanRad::pnt_pnt(&a.pnt(), &a.pnt(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 is_the_same1 is_the_same2)
        }
        "Circ2d2TanOn" => {
            let s = match args {
                "curve_curve_curve" => {
                    Circ2d2TanOn::curve_curve_curve(&q[0], &q[1], &a.curve(), a.num(), a.num(), a.num(), a.num())
                }
                "curve_pnt_curve" => {
                    Circ2d2TanOn::curve_pnt_curve(&q[0], &a.pnt(), &a.curve(), a.num(), a.num(), a.num())
                }
                _ => Circ2d2TanOn::pnt_pnt_curve(&a.pnt(), &a.pnt(), &a.curve(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 center_on3 is_the_same1 is_the_same2)
        }
        "Circ2d3Tan" => {
            let s = match args {
                "curve_curve_curve" => {
                    Circ2d3Tan::curve_curve_curve(&q[0], &q[1], &q[2], a.num(), a.num(), a.num(), a.num())
                }
                "curve_curve_pnt" => Circ2d3Tan::curve_curve_pnt(&q[0], &q[1], &a.pnt(), a.num(), a.num(), a.num()),
                "curve_pnt_pnt" => Circ2d3Tan::curve_pnt_pnt(&q[0], &a.pnt(), &a.pnt(), a.num(), a.num()),
                _ => Circ2d3Tan::pnt_pnt_pnt(&a.pnt(), &a.pnt(), &a.pnt(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2 tangency3 is_the_same1 is_the_same2 is_the_same3)
        }
        "Circ2dTanCen" => {
            let s = Circ2dTanCen::curve_pnt(&q[0], &a.pnt(), a.num())?;
            answer!(v, s, this_solution which_qualifier tangency1 is_the_same1)
        }
        "Circ2dTanOnRad" => {
            let s = match args {
                "curve_curve" => Circ2dTanOnRad::curve_curve(&q[0], &a.curve(), a.num(), a.num()),
                _ => Circ2dTanOnRad::pnt_curve(&a.pnt(), &a.curve(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 center_on3 is_the_same1)
        }
        "Lin2d2Tan" => {
            let s = match args {
                "curve_curve" => Lin2d2Tan::curve_curve(&q[0], &q[1], a.num()),
                "curve_pnt" => Lin2d2Tan::curve_pnt(&q[0], &a.pnt(), a.num()),
                "curve_curve_from" => Lin2d2Tan::curve_curve_from(&q[0], &q[1], a.num(), a.num(), a.num()),
                _ => Lin2d2Tan::curve_pnt_from(&q[0], &a.pnt(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 tangency2)
        }
        _ => {
            let s = match args {
                "curve_lin" => Lin2dTanObl::curve_lin(&q[0], &a.lin(), a.num(), a.num()),
                _ => Lin2dTanObl::curve_lin_from(&q[0], &a.lin(), a.num(), a.num(), a.num()),
            }?;
            answer!(v, s, this_solution which_qualifier tangency1 intersection2)
        }
    }
}

#[test]
fn like_occt() {
    compare("gcc_geom2d", solve);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_many() {
    compare("gcc_geom2d_many", solve);
}

/// Figures that touch, coincide or almost do, of sizes from 1e-6 to 1e8, and curves of every kind.
#[test]
fn like_occt_related_figures() {
    compare("check_gcc_geom2d", solve);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn like_occt_related_figures_many() {
    compare("check_gcc_geom2d_many", solve);
}
