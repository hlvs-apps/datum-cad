// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BndLib_Add3dCurve, BndLib_Add2dCurve and BndLib_AddSurface, Add and AddOptimal, on splines, swept and offset
//! geometry, and Bnd_OBB on points, against OCCT (oracle/bnd_free.cpp).
use occt_bnd::geom_bnd_lib::{add_curve_optimal_range, add_curve_range};
use occt_bnd::geom_bnd_lib2d::{add_curve2d_optimal_range, add_curve2d_range};
use occt_bnd::geom_bnd_surface::{add_surface_optimal_range, add_surface_range};
use occt_bnd::{BndBox, BndBox2d, BndObb, Result};
use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomSurface, Surface};
use occt_gp::{Dir, Pnt, XYZ};
use occt_testkit::{fs, golden, ulps};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, Shape};
use serde_json::Value;
use std::collections::BTreeMap;

fn raw(b: Result<BndBox>) -> Option<Vec<f64>> {
    let (v, flags) = b.ok()?.raw();
    Some(v.iter().copied().chain([flags as f64]).collect())
}
fn raw2(b: Result<BndBox2d>) -> Option<Vec<f64>> {
    let (v, flags) = b.ok()?.raw();
    Some(v.iter().copied().chain([flags as f64]).collect())
}
/// The box that is filled with `add`.
fn filled(add: impl FnOnce(&mut BndBox) -> Result<()>) -> Option<Vec<f64>> {
    let mut b = BndBox::new();
    raw(add(&mut b).map(|_| b))
}
fn filled2(add: impl FnOnce(&mut BndBox2d) -> Result<()>) -> Option<Vec<f64>> {
    let mut b = BndBox2d::new();
    raw2(add(&mut b).map(|_| b))
}

fn is_same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| ulps(*x, *y) == 0)
}
/// Whether a box (pairs of a lower and an upper end, with the gap behind them) holds the points.
fn holds(b: &[f64], points: &[Vec<f64>]) -> bool {
    let gap = b[b.len() - 2] + 1e-9;
    points.iter().all(|p| p.iter().enumerate().all(|(k, x)| b[2 * k] - gap <= *x && *x <= b[2 * k + 1] + gap))
}
fn steps(a: f64, b: f64) -> impl Iterator<Item = f64> {
    (0..=60).map(move |i| a + (b - a) * f64::from(i) / 60.)
}

/// How a box is compared.
enum Truth {
    Occt,
    /// The numbers of OCCT but for their last digits.
    LastDigits,
    /// OCCT's box may leave out a piece (DEPARTURES.md). The port's is the same or holds these points.
    Points(Vec<Vec<f64>>),
}

/// OCCT boxes a part of a Bezier surface by points on it, the port by the poles of the part.
fn is_part_of_bezier(s: &Surface, u: &[f64]) -> bool {
    match s {
        Surface::Bezier(_) => !(u[0] == 0. && u[1] == 1. && u[2] == 0. && u[3] == 1.),
        Surface::Offset(o) => is_part_of_bezier(o.basis_surface(), u),
        _ => false,
    }
}
/// OCCT boxes a part that leaves the period of a closed spline surface by points on it, the port by its poles.
fn surface_leaves_period(s: &Surface, u: &[f64]) -> bool {
    match s {
        Surface::BSpline(b) => {
            let (u1, u2, v1, v2) = b.bounds();
            b.is_u_periodic() && (u[0] < u1 || u[1] > u2) || b.is_v_periodic() && (u[2] < v1 || u[3] > v2)
        }
        Surface::Offset(o) => surface_leaves_period(o.basis_surface(), u),
        _ => false,
    }
}
/// BndLib's box of a patch of a leaning ring is too small.
fn is_ring(s: &Surface) -> bool {
    match s {
        Surface::Torus(_) => true,
        Surface::Offset(o) => is_ring(o.basis_surface()),
        _ => false,
    }
}
/// Points on a grid of an offset surface that lies on a swept one are not evaluated on the grid of the basis
/// (GeomGridEval_SurfaceOfRevolution::EvaluateGridD1), but one by one.
fn is_offset_of_swept(s: &Surface) -> bool {
    matches!(s, Surface::Offset(o) if matches!(&**o.basis_surface(), Surface::Revolution(_) | Surface::LinearExtrusion(_)))
}
/// Where the range leaves the period of a B-spline curve, OCCT cuts it off there.
fn leaves_period(c: &Curve2d, u1: f64, u2: f64) -> bool {
    matches!(c, Curve2d::BSpline(b) if b.is_periodic() && (u1 < b.first_parameter() || u2 > b.last_parameter()))
}

fn points(v: &Value) -> Vec<Pnt> {
    fs(v).chunks(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect()
}
fn raw_obb(b: &BndObb) -> Vec<f64> {
    let axes = b.directions().iter().flat_map(|d| [d.x, d.y, d.z]);
    let c = b.center();
    [c.x, c.y, c.z].into_iter().chain(axes).chain(b.half_sizes()).chain([f64::from(u8::from(b.is_aa_box()))]).collect()
}
fn obb_of(v: &[f64]) -> BndObb {
    let d = |k: usize| Dir::from_xyz_unchecked(XYZ::new(v[k], v[k + 1], v[k + 2]));
    BndObb::from_axes(&Pnt::new(v[0], v[1], v[2]), [&d(3), &d(6), &d(9)], [v[12], v[13], v[14]])
}

/// The numbers of the port and of OCCT, a line for each question.
fn turned_boxes(c: &Value) -> Vec<(Vec<f64>, Vec<f64>)> {
    let (p, tolerances, more, other) = (points(&c["points"]), fs(&c["tolerances"]), points(&c["more"]), obb_of(&fs(&c["other"])));
    let build = |tolerances: Option<&[f64]>, is_optimal: bool| {
        let mut b = BndObb::new();
        b.rebuild(&p, tolerances, is_optimal).unwrap();
        b
    };
    let plain = build(None, false);
    let (mut with_point, mut with_box) = (plain, plain);
    with_point.add_pnt(&more[0]).unwrap();
    with_box.add(&other).unwrap();
    let all = [plain, build(None, true), build(Some(&tolerances), false), build(Some(&tolerances), true), with_point, with_box];
    let mut lines: Vec<_> = all.iter().zip(c["out"].as_array().unwrap()).map(|(b, o)| (raw_obb(b), fs(o))).collect();
    let yes = |b: bool| f64::from(u8::from(b));
    lines.push((more.iter().map(|p| yes(plain.is_out_pnt(p))).collect(), fs(&c["is_out"])));
    let relations = [yes(plain.is_out(&other)), yes(plain.is_completely_inside(&other)), yes(other.is_completely_inside(&plain)), plain.square_extent()];
    lines.push((relations.to_vec(), fs(&c["relations"])));
    lines
}

fn run(name: &str) {
    // What was asked, how often, how often the port gives a larger box on purpose, and what is wrong.
    let mut counts: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let mut bad = Vec::new();
    for c in golden(name) {
        let (id, kind) = (c["name"].as_str().unwrap(), c["kind"].as_str().unwrap());
        let mut compare = |what: &str, mine: Option<Vec<f64>>, occt: Option<Vec<f64>>, truth: Truth| {
            let count = counts.entry(format!("{kind} {what}")).or_default();
            count.0 += 1;
            let right = match (&mine, &occt, truth) {
                (Some(a), Some(b), Truth::Occt) => is_same(a, b),
                (Some(a), Some(b), Truth::LastDigits) => a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-13 * x.abs().max(1.)),
                (Some(a), Some(b), Truth::Points(points)) => {
                    count.1 += usize::from(!is_same(a, b));
                    is_same(a, b) || holds(a, &points)
                }
                (None, None, _) => true,
                _ => false,
            };
            if !right {
                bad.push(format!("{id} {what}: {mine:?}, OCCT {occt:?}"));
            }
        };
        if kind == "obb" {
            for (i, (mine, occt)) in turned_boxes(&c).into_iter().enumerate() {
                compare(["plain", "optimal", "tolerances", "both", "+ point", "+ box", "is out", "relations"][i], Some(mine), Some(occt), Truth::Occt);
            }
            continue;
        }
        let shape: Shape = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        for b in c["boxes"].as_array().unwrap() {
            let b = b.as_array().unwrap();
            let u: Vec<f64> = b[..b.len() - 2].iter().map(|x| x.as_f64().unwrap()).collect();
            let occt = |i: usize| (!b[i].is_string()).then(|| fs(&b[i]));
            let (box_, optimal) = (occt(b.len() - 2), occt(b.len() - 1));
            match kind {
                "curve" => {
                    let c = bt::curve(&Edge::from_shape_unchecked(shape.clone())).0.unwrap();
                    let a = GeomAdaptorCurve::new(&c).unwrap();
                    compare("add", filled(|b| add_curve_range(&a, u[0], u[1], u[2], b)), box_, Truth::Occt);
                    compare("optimal", filled(|b| add_curve_optimal_range(&a, u[0], u[1], u[2], b)), optimal, Truth::Occt);
                }
                "curve2d" => {
                    let c = bt::curve_on_surface_first(&Edge::from_shape_unchecked(shape.clone())).0.unwrap();
                    let a = Geom2dAdaptorCurve::new(&c).unwrap();
                    let truth = if leaves_period(&c, u[0], u[1]) {
                        Truth::Points(steps(u[0], u[1]).map(|t| a.d0(t).unwrap()).map(|p| vec![p.x(), p.y()]).collect())
                    } else {
                        Truth::Occt
                    };
                    compare("add", filled2(|b| add_curve2d_range(&a, u[0], u[1], u[2], b)), box_, truth);
                    compare("optimal", filled2(|b| add_curve2d_optimal_range(&a, u[0], u[1], u[2], b)), optimal, Truth::Occt);
                }
                _ => {
                    let s = bt::surface(&Face::from_shape_unchecked(shape.clone())).0.unwrap();
                    let a = GeomAdaptorSurface::new(&s).unwrap();
                    let add = |b: &mut BndBox| add_surface_range(&a, u[0], u[1], u[2], u[3], u[4], b);
                    let truth = if is_part_of_bezier(&s, &u) || surface_leaves_period(&s, &u) || is_ring(&s) {
                        let at = |p: Pnt| vec![p.x(), p.y(), p.z()];
                        Truth::Points(steps(u[0], u[1]).flat_map(|x| steps(u[2], u[3]).map(move |y| (x, y))).map(|(x, y)| at(a.d0(x, y).unwrap())).collect())
                    } else {
                        Truth::Occt
                    };
                    compare("add", filled(add), box_, truth);
                    let add = |b: &mut BndBox| add_surface_optimal_range(&a, u[0], u[1], u[2], u[3], u[4], b);
                    compare("optimal", filled(add), optimal, if is_offset_of_swept(&s) { Truth::LastDigits } else { Truth::Occt });
                }
            }
        }
    }
    counts.iter().for_each(|(what, (n, larger))| eprintln!("{what}: {n}, {larger} of them against points of the geometry"));
    eprintln!("{name}: {} wrong", bad.len());
    bad.iter().take(40).for_each(|b| eprintln!("  {}", &b[..b.len().min(420)]));
    assert!(!counts.is_empty() && bad.is_empty());
}

#[test]
fn few() {
    run("bnd_free_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn all() {
    run("bnd_free");
}
