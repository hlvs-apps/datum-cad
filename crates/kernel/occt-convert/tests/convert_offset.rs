// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Offset curves as B-splines, which GeomConvert and Geom2dConvert approximate, against goldens/convert_offset.json
//! (oracle/convert_offset.cpp 64).

use occt_convert::approx_curve::{ApproxCurve2dConvert, GeomConvertApproxCurve};
use occt_convert::{geom2d_convert, geom_convert, ParameterisationType};
use occt_geom::geom2d::{self, BSplineCurve2d, Curve2d, HCurve2d};
use occt_geom::{BSplineCurve, Curve, HCurve, Result, Shape};
use occt_gp::{Ax2, Ax2d, Dir, Dir2d, Pnt, Pnt2d};
use occt_testkit::{fs, golden, Agreement};
use std::sync::Arc;

fn tail(mut v: Vec<f64>, knots: &[f64], mults: &[i32]) -> Vec<f64> {
    v.extend(knots.iter().zip(mults).flat_map(|(&k, &m)| [k, m as f64]));
    v
}

fn numbers(c: &BSplineCurve) -> Vec<f64> {
    let mut v = vec![c.degree() as f64, c.poles().len() as f64];
    v.extend(c.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]));
    tail(v, c.knots(), c.multiplicities())
}

fn numbers2d(c: &BSplineCurve2d) -> Vec<f64> {
    let mut v = vec![c.degree() as f64, c.poles().len() as f64];
    v.extend(c.poles().iter().flat_map(|p| [p.x(), p.y()]));
    tail(v, c.knots(), c.multiplicities())
}

struct Case {
    i: Vec<f64>,
    p: Vec<f64>,
    knots: Vec<f64>,
    mults: Vec<i32>,
}

impl Case {
    fn curve(&self) -> Result<HCurve> {
        let (i, p) = (&self.i, &self.p);
        let ax = Ax2::new(Pnt::new(1., 2., 3.), Dir::new(0., 0.6, 0.8)?, Dir::new(1., 0., 0.)?)?;
        let poles = || p.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect::<Vec<_>>();
        let basis = match i[0] as i32 {
            0 => Curve::Circle(occt_geom::Circle::new(ax, p[0])?),
            1 => Curve::Ellipse(occt_geom::Ellipse::new(ax, p[0], p[1])?),
            2 => Curve::Bezier(occt_geom::BezierCurve::new(poles())?),
            _ => Curve::BSpline(BSplineCurve::new(poles(), self.knots.clone(), self.mults.clone(), 3, false)?),
        };
        let c = Curve::Offset(occt_geom::OffsetCurve::new(Arc::new(basis), i[2], Dir::new(0.1, 0.5, 0.8)?, false)?);
        Ok(Arc::new(match i[3] != 0. {
            true => Curve::Trimmed(occt_geom::TrimmedCurve::new(Arc::new(c), i[4], i[5], true, true)?),
            false => c,
        }))
    }

    fn curve2d(&self) -> Result<HCurve2d> {
        let (i, p) = (&self.i, &self.p);
        let ax = Ax2d::new(Pnt2d::new(1., 2.), Dir2d::new(0.6, 0.8)?);
        let poles = || p.chunks_exact(2).map(|p| Pnt2d::new(p[0], p[1])).collect::<Vec<_>>();
        let basis = match i[0] as i32 {
            0 => Curve2d::Circle(geom2d::Circle2d::new(&ax, p[0], true)?),
            1 => Curve2d::Ellipse(geom2d::Ellipse2d::new(&ax, p[0], p[1], true)?),
            2 => Curve2d::Bezier(geom2d::BezierCurve2d::new(poles())?),
            _ => Curve2d::BSpline(BSplineCurve2d::new(poles(), self.knots.clone(), self.mults.clone(), 3, false)?),
        };
        let c = Curve2d::Offset(geom2d::OffsetCurve2d::new(Arc::new(basis), i[2], false)?);
        Ok(Arc::new(match i[3] != 0. {
            true => Curve2d::Trimmed(geom2d::TrimmedCurve2d::new(Arc::new(c), i[4], i[5], true, true)?),
            false => c,
        }))
    }

    fn answers(&self) -> [Result<Vec<f64>>; 2] {
        let i = &self.i;
        let form = ParameterisationType::from_index(i[6] as i32).unwrap();
        let (order, segments, degree, tol) = ([Shape::C0, Shape::C1, Shape::C2][i[7] as usize], i[8] as i32, i[9] as i32, i[10]);
        let all = |done: bool, result: bool, error: f64, curve: Option<Vec<f64>>| {
            let mut v = vec![f64::from(done), f64::from(result), error];
            v.extend(curve.unwrap_or_default());
            v
        };
        if i[1] == 2. {
            [
                self.curve2d().and_then(|c| Ok(numbers2d(&geom2d_convert::curve_to_bspline_curve(&c, form)?))),
                self.curve2d().and_then(|c| {
                    let a = ApproxCurve2dConvert::from_geom(&c, tol, order, segments, degree)?;
                    Ok(all(a.is_done(), a.has_result(), a.max_error(), a.curve().map(numbers2d)))
                }),
            ]
        } else {
            [
                self.curve().and_then(|c| Ok(numbers(&geom_convert::curve_to_bspline_curve(&c, form)?))),
                self.curve().and_then(|c| {
                    let a = GeomConvertApproxCurve::from_curve(&c, tol, order, segments, degree)?;
                    Ok(all(a.is_done(), a.has_result(), a.max_error(), a.curve().map(numbers)))
                }),
            ]
        }
    }
}

#[test]
fn convert_offset() {
    compare("convert_offset");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn convert_offset_many() {
    compare("convert_offset_many");
}

fn compare(name: &str) {
    let (mut seen, mut failed, mut bad) = (Agreement::default(), 0, Vec::new());
    for (n, c) in golden(name).iter().enumerate() {
        let case = Case {
            i: fs(&c["i"]),
            p: fs(&c["p"]),
            knots: fs(&c["k"]),
            mults: fs(&c["m"]).iter().map(|&m| m as i32).collect(),
        };
        for (what, got, right) in ["curve", "approx"].iter().zip(case.answers()).zip(0..).map(|((w, g), k)| (w, g, &c["r"][k])) {
            match (got, right.is_null()) {
                (Err(_), true) => failed += 1,
                (Ok(v), false) => {
                    let right = fs(right);
                    if v.len() != right.len() {
                        bad.push(format!("{n} {what}: {} numbers for {}", v.len(), right.len()));
                    } else {
                        seen.check_all(&format!("{n} {what}"), &v, &right);
                    }
                }
                (got, _) => bad.push(format!("{n} {what}: {got:?} for {right}")),
            }
        }
    }
    eprintln!("{failed} that OCCT refuses");
    assert!(bad.is_empty(), "{} differ:\n{}", bad.len(), bad.join("\n"));
    seen.assert_within(name, 0);
}
