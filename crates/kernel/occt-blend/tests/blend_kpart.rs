// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiKPart_ComputeData` against `oracle/blend_kpart.cpp`: fillets and chamfers between planes, cylinders and cones on
//! the edges of solids, with every orientation, and the three kinds of corner.

use std::collections::BTreeMap;
use std::sync::Arc;

use occt_blend::chfids::{AnySpine, ChFiDSChamfSpine, ChFiDSFaceInterference, ChFiDSFilSpine, ChFiDSSurfData, ChamfMode};
use occt_blend::chfikpart::fil_pln_con::make_fillet_pln_con;
use occt_blend::chfikpart::{compute, compute_corner_rotule, compute_corner_sphere, compute_corner_torus};
use occt_blend::error::Result;
use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{
    CylindricalSurface, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Plane, SphericalSurface, Surface, ToroidalSurface,
};
use occt_gp::{Ax3, Circ, Cone, Dir, Pln, Pnt, Pnt2d, Vec3};
use occt_testkit::{fs, golden, Agreement};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::map_shapes;
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::{Edge, Face};
use occt_topopebrep::ds::DataStructure;
use serde_json::Value;

fn push(v: &mut Vec<f64>, p: Pnt) {
    v.extend([p.x(), p.y(), p.z()]);
}
fn push_vec(v: &mut Vec<f64>, p: Vec3) {
    v.extend([p.x(), p.y(), p.z()]);
}

fn curve2d(v: &mut Vec<f64>, c: Option<&Curve2d>) {
    let Some(c) = c else { return v.push(0.0) };
    v.extend([1.0, c.first_parameter(), c.last_parameter()]);
    for t in [0.2, 1.1] {
        let r = c.d1(t).unwrap();
        v.extend([r.p.x(), r.p.y(), r.d1.x(), r.d1.y()]);
    }
}

fn curve_in(ds: &DataStructure, i: i32) -> Option<HCurve> {
    ds.curve(i).curve().cloned()
}

fn surface_in(ds: &DataStructure, i: i32) -> Option<HSurface> {
    ds.surface(i).surface().cloned()
}

fn side(v: &mut Vec<f64>, ds: &DataStructure, i: &ChFiDSFaceInterference) {
    v.extend([
        f64::from(i.line_index()),
        i.transition() as i32 as f64,
        i.first_parameter(),
        i.last_parameter(),
    ]);
    if let Some(c) = curve_in(ds, i.line_index()) {
        for t in [0.2, 1.1] {
            let r = c.d1(t).unwrap();
            push(v, r.p);
            push_vec(v, r.d1);
        }
    }
    curve2d(v, i.p_curve_on_face().map(|c| &**c));
    curve2d(v, i.p_curve_on_surf().map(|c| &**c));
}

fn dump(ds: &DataStructure, d: &ChFiDSSurfData, ok: bool) -> Vec<f64> {
    if !ok {
        return vec![0.0];
    }
    let mut v = vec![1.0, d.orientation() as i32 as f64];
    let s = surface_in(ds, d.surf()).unwrap();
    for t in [0.3, 1.9] {
        let r = s.d1(t, 0.4 - t).unwrap();
        push(&mut v, r.p);
        push_vec(&mut v, r.d1u);
        push_vec(&mut v, r.d1v);
    }
    side(&mut v, ds, d.interference_on_s1());
    side(&mut v, ds, d.interference_on_s2());
    for first in [true, false] {
        for on in 1..=2 {
            let c = d.vertex(first, on);
            push(&mut v, *c.point());
            v.extend([c.tolerance(), f64::from(c.is_on_arc() as u8)]);
        }
    }
    v
}

fn turn(b: bool) -> Orientation {
    if b {
        Orientation::Reversed
    } else {
        Orientation::Forward
    }
}

fn edge_case(faces: &IndexedMapOfShape, edges: &IndexedMapOfShape, v: &Value) -> Result<Vec<f64>> {
    let c = v["c"].as_u64().unwrap();
    let (o1, o2, of, what) = (c & 2 != 0, c & 4 != 0, c & 8 != 0, c >> 4);
    let surf = |i: usize, or: Orientation| {
        let f = Face::try_from(faces.find_key(v["faces"][i].as_u64().unwrap() as usize).clone()).unwrap();
        BRepAdaptorSurface::new(&f.oriented(or), true).unwrap().to_surface()
    };
    let e = edges
        .find_key(v["edge"].as_u64().unwrap() as usize)
        .oriented(turn(v["reversed"].as_bool().unwrap()));
    let e = Edge::try_from(e).unwrap();
    let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
    let (mut fil, mut chamf) = (ChFiDSFilSpine::new(), ChFiDSChamfSpine::new());
    let sp = if what < 2 {
        fil.set_edges(&e);
        fil.load()?;
        fil.set_radius(if what == 0 { 0.7 } else { 1.4 })?;
        AnySpine::Fil(fil)
    } else {
        chamf.set_edges(&e);
        chamf.load()?;
        match what {
            2 => chamf.set_dist(0.8),
            3 => chamf.set_dists(0.6, 1.1),
            4 => chamf.set_dist_angle(0.7, 0.6),
            5 => chamf.set_dist_angle(0.5, 1.0),
            6 => {
                chamf.set_dist(0.5);
                chamf.set_mode(ChamfMode::ConstThroatChamfer);
            }
            _ => {
                chamf.set_dists(0.5, 0.9);
                chamf.set_mode(ChamfMode::ConstThroatWithPenetrationChamfer);
            }
        }
        AnySpine::Chamf(chamf)
    };
    // The second face is turned with the first orientation, as in the oracle.
    let ok = compute(
        &ds,
        &mut d,
        &surf(0, turn(of)),
        &surf(1, turn(o1)),
        turn(o1),
        turn(o2),
        &sp,
        1,
    )?;
    Ok(dump(&ds, &d, ok))
}

/// What needs no kernel: each border of the new surface is the same curve in space, on the face and on the new surface,
/// and a fillet touches both faces there.
fn sides_meet(ds: &DataStructure, d: &ChFiDSSurfData, faces: [&SurfaceAdaptor; 2], smooth: bool) -> Option<String> {
    let new = surface_in(ds, d.surf())?;
    for on in 1..=2 {
        let i = d.interference(on);
        let (Some(c), Some(f), Some(s)) = (curve_in(ds, i.line_index()), i.p_curve_on_face(), i.p_curve_on_surf()) else {
            continue;
        };
        for t in [0.0, 0.7, 2.9] {
            let at = c.d0(t).unwrap();
            let (p, q) = (f.d0(t).unwrap(), s.d0(t).unwrap());
            let a = faces[on as usize - 1].d1(p.x(), p.y()).unwrap();
            let b = new.d1(q.x(), q.y()).unwrap();
            let size = [at.x(), at.y(), at.z(), p.x(), p.y(), q.x(), q.y()]
                .iter()
                .fold(1.0e-3, |m: f64, x| m.max(x.abs()));
            let (on_face, on_new) = (at.distance(&a.p), at.distance(&b.p));
            if !(on_face < 1.0e-9 * size && on_new < 1.0e-9 * size) {
                return Some(format!("side {on} at {t}: {on_face:e} from the face, {on_new:e} from the new surface"));
            }
            let (n, m) = (a.d1u.crossed(&a.d1v), b.d1u.crossed(&b.d1v));
            let sin = n.crossed(&m).magnitude() / (n.magnitude() * m.magnitude());
            if smooth && sin > 1.0e-6 {
                return Some(format!("side {on} at {t}: a kink of {sin:e}"));
            }
        }
    }
    None
}

/// A case with chance numbers (`blend_nasty kfree`), and the 2D points of a sphere.
fn free_case(
    faces: &IndexedMapOfShape,
    edges: &IndexedMapOfShape,
    v: &Value,
    bad: &mut Option<String>,
) -> Result<(Vec<f64>, Vec<f64>)> {
    let surf = |i: usize, or: Orientation| {
        let f = Face::try_from(faces.find_key(v["faces"][i].as_u64().unwrap() as usize).clone()).unwrap();
        BRepAdaptorSurface::new(&f.oriented(or), true).unwrap().to_surface()
    };
    let e = edges
        .find_key(v["edge"].as_u64().unwrap() as usize)
        .oriented(turn(v["reversed"].as_bool().unwrap()));
    let e = Edge::try_from(e).unwrap();
    let (n, o) = (fs(&v["num"]), fs(&v["turned"]));
    let o = |i: usize| turn(o[i] != 0.0);
    let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
    let (mut fil, mut chamf) = (ChFiDSFilSpine::new(), ChFiDSChamfSpine::new());
    let what = v["what"].as_u64().unwrap();
    let sp = if what < 4 {
        fil.set_edges(&e);
        fil.load()?;
        fil.set_radius(n[0])?;
        AnySpine::Fil(fil)
    } else {
        chamf.set_edges(&e);
        chamf.load()?;
        match what {
            4 => chamf.set_dist(n[0]),
            5 => chamf.set_dists(n[0], n[1]),
            6 | 11 => chamf.set_dist_angle(n[0], n[2]),
            8 | 9 => chamf.set_dists(n[0], n[1]),
            _ => chamf.set_dist(n[0]),
        }
        match what {
            7 | 9 | 11 => chamf.set_mode(ChamfMode::ConstThroatChamfer),
            8 | 10 => chamf.set_mode(ChamfMode::ConstThroatWithPenetrationChamfer),
            _ => {}
        }
        AnySpine::Chamf(chamf)
    };
    let (s1, s2) = (surf(0, o(2)), surf(1, o(3)));
    let ok = compute(&ds, &mut d, &s1, &s2, o(0), o(1), &sp, 1)?;
    if ok {
        *bad = sides_meet(&ds, &d, [&s1, &s2], what < 4);
    }
    let mut points = Vec::new();
    if ok {
        for first in [true, false] {
            for on in 1..=2 {
                let p = d.get_2d_point(first, on);
                points.extend([p.x(), p.y()]);
            }
        }
    }
    Ok((dump(&ds, &d, ok), points))
}

fn corner_case(v: &Value) -> Result<Vec<f64>> {
    let x = fs(&v["in"]);
    let ax = |i: usize| {
        let a = &x[9 * i..9 * i + 9];
        Ax3::new(
            Pnt::new(a[0], a[1], a[2]),
            Dir::new(a[3], a[4], a[5])?,
            Dir::new(a[6], a[7], a[8])?,
        )
    };
    let on = |s: Surface| -> Result<SurfaceAdaptor> { Ok(GeomAdaptorSurface::new(&Arc::new(s))?.into()) };
    let plane = |i: usize| -> Result<SurfaceAdaptor> { on(Surface::Plane(Plane::new(ax(i)?))) };
    let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
    let ok = match v["what"].as_u64().unwrap() {
        0 => {
            let r = &x[9..];
            let bits = r[4] as i32;
            let ori = |b: i32| turn(bits >> b & 1 != 0);
            let c = Arc::new(Surface::Cylinder(CylindricalSurface::new(ax(0)?, r[0])?));
            let s2 = GeomAdaptorSurface::with_bounds(&c, 0.0, 2.0 * std::f64::consts::PI, -5.0, 5.0, 0.0, 0.0)?.into();
            let p = |i: usize| Pnt2d::new(r[i], r[i + 1]);
            let (q1, q2) = (Pnt2d::new(r[2], r[1]), Pnt2d::new(r[3], r[1]));
            compute_corner_torus(
                &ds,
                &mut d,
                &plane(0)?,
                &s2,
                ori(0),
                Orientation::Forward,
                ori(1),
                ori(2),
                r[1],
                r[5],
                p(6),
                p(8),
                q1,
                q2,
            )?
        }
        1 => {
            let r = &x[18..];
            let bits = r[1] as i32;
            let ori = |b: i32| turn(bits >> b & 1 != 0);
            let p = |i: usize| Pnt2d::new(r[i], r[i + 1]);
            compute_corner_sphere(
                &ds,
                &mut d,
                &plane(0)?,
                &plane(1)?,
                ori(0),
                ori(1),
                ori(2),
                ori(3),
                r[0],
                p(2),
                p(4),
                p(6),
            )?
        }
        _ => {
            let (r, bits) = (x[27], x[28] as i32);
            let ori = |b: i32| turn(bits >> b & 1 != 0);
            let (a, b, c) = (plane(0)?, plane(1)?, plane(2)?);
            compute_corner_rotule(&ds, &mut d, &a, &b, &c, ori(0), ori(1), ori(2), ori(3), r)?
        }
    };
    Ok(dump(&ds, &d, ok))
}

/// A corner of a ball that does touch its two faces (`blend_rest ball`), and what of the answer is wrong by its formula:
/// the ball lies at the given centre, and each curve of a side is the same in space, on the face and on the ball.
fn ball_case(v: &Value) -> Result<(Vec<f64>, Option<String>)> {
    let (x, radii, uv) = (fs(&v["in"]), fs(&v["radii"]), fs(&v["uv"]));
    let (turned, centre) = (fs(&v["turned"]), fs(&v["centre"]));
    let r = x[0];
    let ax = |i: usize| -> Result<Ax3> {
        let a = &x[1 + 10 * i..11 + 10 * i];
        let mut ax = Ax3::new(
            Pnt::new(a[0], a[1], a[2]),
            Dir::new(a[3], a[4], a[5])?,
            Dir::new(a[6], a[7], a[8])?,
        )?;
        if a[9] == 0.0 {
            ax.y_reverse();
        }
        Ok(ax)
    };
    let kind = |i: usize| v["what"][i].as_u64().unwrap();
    let first = match kind(0) {
        0 => Surface::Plane(Plane::new(ax(0)?)),
        1 => Surface::Cylinder(CylindricalSurface::new(ax(0)?, radii[0])?),
        _ => Surface::Sphere(SphericalSurface::new(ax(0)?, radii[0])?),
    };
    let second = match kind(1) {
        0 => Surface::Cylinder(CylindricalSurface::new(ax(1)?, r)?),
        1 => Surface::Torus(ToroidalSurface::new(ax(1)?, radii[1], r)?),
        _ => Surface::Sphere(SphericalSurface::new(ax(1)?, r)?),
    };
    let on = |s: &Surface| -> Result<SurfaceAdaptor> { Ok(GeomAdaptorSurface::new(&Arc::new(s.clone()))?.into()) };
    let ori = |i: usize| turn(turned[i] != 0.0);
    let p = |k: usize| Pnt2d::new(uv[2 * k], uv[2 * k + 1]);
    let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
    let (s1, s2) = (on(&first)?, on(&second)?);
    let ok = compute_corner_sphere(
        &ds,
        &mut d,
        &s1,
        &s2,
        ori(0),
        ori(1),
        ori(2),
        ori(3),
        r,
        p(0),
        p(1),
        p(2),
    )?;
    let numbers = dump(&ds, &d, ok);
    if !ok {
        return Ok((numbers, None));
    }
    let made = surface_in(&ds, d.surf());
    let Some(Surface::Sphere(ball)) = made.as_deref() else {
        return Ok((numbers, Some("no ball".into())));
    };
    // The curve on the ball is approximated within 1e-7.
    let far = centre.iter().fold(r + radii[1], |m, c| m.max(c.abs()));
    let near = 5.0e-7 + 1.0e-7 * r + 1.0e-13 * far;
    let on_ball = |q: Pnt2d| ball.d0(q.x(), q.y()).unwrap();
    let mut gaps = vec![(
        "the centre",
        ball.position()
            .location()
            .distance(&Pnt::new(centre[0], centre[1], centre[2])),
    )];
    let i = d.interference_on_s2();
    let circle = curve_in(&ds, i.line_index()).unwrap();
    let (a, b) = (i.first_parameter(), i.last_parameter());
    for k in 0..=8 {
        let t = a + (b - a) * f64::from(k) / 8.0;
        let at = on_ball(i.p_curve_on_surf().unwrap().d0(t).unwrap());
        gaps.push(("the curve on the ball", at.distance(&circle.d0(t).unwrap())));
    }
    for (t, k) in [(a, 1), (b, 2)] {
        let q = i.p_curve_on_face().unwrap().d0(t).unwrap();
        gaps.push(("the end on the second face", q.distance(&p(k))));
    }
    let pole = on_ball(d.interference_on_s1().p_curve_on_surf().unwrap().d0(0.3).unwrap());
    gaps.push(("the pole", pole.distance(&first.d0(uv[0], uv[1]).unwrap())));
    let bad = gaps.iter().find(|g| g.1 >= near || g.1.is_nan());
    Ok((numbers, bad.map(|(what, gap)| format!("{what} is {gap:e} away, r {r}"))))
}

/// A corner between a plane face and any other face (`blend_nasty kfree`).
fn free_corner(faces: &IndexedMapOfShape, v: &Value) -> Result<Vec<f64>> {
    let surf = |i: usize| {
        let f = faces.find_key(v["faces"][i].as_u64().unwrap() as usize);
        let f = Face::try_from(f.oriented(Orientation::Forward)).unwrap();
        BRepAdaptorSurface::new(&f, true).unwrap().to_surface()
    };
    let bits = v["bits"].as_u64().unwrap();
    let ori = |b: u64| turn(bits >> b & 1 != 0);
    let (n, q) = (fs(&v["num"]), fs(&v["uv"]));
    let p = |k: usize| Pnt2d::new(q[2 * k], q[2 * k + 1]);
    let (o0, o1, o2, o3) = (ori(0), ori(1), ori(2), ori(3));
    let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
    let (s1, s2) = (surf(0), surf(1));
    let ok = match v["what"].as_u64().unwrap() {
        0 => compute_corner_torus(
            &ds,
            &mut d,
            &s1,
            &s2,
            o0,
            o1,
            o2,
            o3,
            n[0],
            n[1],
            p(0),
            p(1),
            p(2),
            p(3),
        )?,
        1 => compute_corner_sphere(&ds, &mut d, &s1, &s2, o0, o1, o2, o3, n[0], p(0), p(2), p(3))?,
        _ => compute_corner_rotule(&ds, &mut d, &s1, &surf(2), &surf(3), o0, o1, o2, o3, n[0])?,
    };
    Ok(dump(&ds, &d, ok))
}

/// Compares with OCCT, and gives back what is wrong by its formula.
fn run(file: &str) -> Vec<String> {
    let mut ag = Agreement::default();
    let mut solids = BTreeMap::new();
    let (mut n, mut wrong) = (0, Vec::new());
    let mut by_formula: Vec<String> = Vec::new();
    for (i, v) in golden(file).iter().enumerate() {
        if v["kind"] == "solid" {
            let shape = occt_topo::brep_tools::read(v["brep"].as_str().unwrap()).unwrap().shape;
            let (mut faces, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
            map_shapes(&shape, ShapeEnum::Face, &mut faces);
            map_shapes(&shape, ShapeEnum::Edge, &mut edges);
            solids.insert(v["name"].as_str().unwrap().to_string(), (faces, edges));
            continue;
        }
        n += 1;
        let (r, name) = if v["kind"] == "free" {
            let name = v["solid"].as_str().unwrap();
            let (faces, edges) = &solids[name];
            let mut bad = None;
            let one = || {
                let (r, points) = free_case(faces, edges, v, &mut bad)?;
                if v["points"].is_array() {
                    ag.check_all(name, &points, &fs(&v["points"]));
                    if points != fs(&v["points"]) {
                        return Err(occt_blend::Error::Failure("other 2D points"));
                    }
                }
                Ok(r)
            };
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(one));
            let name = format!(
                "#{i} {name} edge {} what {} {} turned {}",
                v["edge"], v["what"], v["num"], v["turned"]
            );
            if let Some(b) = bad {
                by_formula.push(format!("{name}: {b}"));
            }
            (r.unwrap_or(Err(occt_blend::Error::Failure("panic"))), name)
        } else if v["kind"] == "corner_free" {
            let name = v["solid"].as_str().unwrap();
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| free_corner(&solids[name].0, v)));
            (
                r.unwrap_or(Err(occt_blend::Error::Failure("panic"))),
                format!("#{i} {name} corner {} faces {} {}", v["what"], v["faces"], v["num"]),
            )
        } else if v["kind"] == "ball" {
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ball_case(v)));
            let name = format!("#{i} ball {} {}", v["what"], v["in"]);
            let r = r.unwrap_or(Err(occt_blend::Error::Failure("panic")));
            if let Ok((_, Some(bad))) = &r {
                by_formula.push(format!("{name}: {bad}"));
            }
            (r.map(|r| r.0), name)
        } else if v["kind"] == "edge" {
            let name = v["solid"].as_str().unwrap();
            let (faces, edges) = &solids[name];
            (
                edge_case(faces, edges, v),
                format!("#{i} {name} edge {} faces {} c {}", v["edge"], v["faces"], v["c"]),
            )
        } else {
            (corner_case(v), format!("#{i} corner {}", v["what"]))
        };
        // Where a direction has no length the C++ goes on with numbers that are none.
        let raised = v["out"] == "raised" || v["out"].as_array().is_some_and(|a| a.iter().any(|x| x == "nan"));
        match r {
            Err(_) if raised => {}
            Err(e) => wrong.push(format!("{name}: error {e}")),
            Ok(_) if v["out"] == "raised" => wrong.push(format!("{name}: OCCT raises")),
            Ok(r) => {
                let want = fs(&v["out"]);
                if r.len() != want.len() {
                    wrong.push(format!("{name}: {} numbers, OCCT {}", r.len(), want.len()));
                    continue;
                }
                if let Some(k) = (0..r.len()).find(|k| r[*k] != want[*k] && !(r[*k].is_nan() && want[*k].is_nan())) {
                    wrong.push(format!("{name}: [{k}] {:e}, OCCT {:e}", r[k], want[k]));
                }
                ag.check_all(&name, &r, &want);
            }
        }
    }
    eprintln!(
        "{file}: {} of {n} cases equal, {} of {} numbers",
        n - wrong.len(),
        ag.exact,
        ag.compared
    );
    let show = std::env::var("BLEND_SHOW")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(40);
    wrong.iter().take(show).for_each(|w| eprintln!("  {w}"));
    by_formula
        .iter()
        .take(show)
        .for_each(|w| eprintln!("  wrong by its formula: {w}"));
    assert!(wrong.is_empty(), "{}", wrong[0]);
    by_formula
}

#[test]
fn known_parts_and_corners() {
    run("blend_kpart");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_known_parts_and_corners() {
    run("blend_kpart_all");
}

#[test]
fn known_parts_with_chance_numbers() {
    run("blend_kfree");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_known_parts_with_chance_numbers() {
    run("blend_kfree_all");
}

#[test]
fn ball_that_fits_into_a_cone() {
    run("blend_ball_in_cone");
}

/// Known parts on the solids of `blend_more.hxx`, with every mode of a chamfer.
#[test]
fn known_parts_on_more_solids() {
    run("blend_kmore");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_known_parts_on_more_solids() {
    run("blend_kmore_all");
}

/// Corners of balls that do touch their faces: as OCCT has them, and right by their formula.
#[test]
fn balls_in_corners() {
    let wrong = run("blend_ball");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_balls_in_corners() {
    run("blend_ball_all");
}

/// The three contacts lie on a great circle of the ball: by rounding their circle is larger than the ball, and the centre
/// is no number. The answer is the same as OCCT's.
#[test]
#[ignore = "fault: OCCT's, a corner whose contacts lie on a great circle of the ball gets a surface of NaN"]
fn balls_with_contacts_on_a_great_circle() {
    let wrong = run("blend_ball_great_circle");
    assert!(wrong.is_empty(), "{}", wrong[0]);
}

/// A ball on the bottom of a conical cup, just as large as the cup lets in: its centre lies on the axis, as far from the
/// wall as from the bottom.
#[test]
fn ball_on_the_bottom_of_a_cup() {
    for i in 1..=2000 {
        let part = |f: f64| (f64::from(i) * f).fract();
        let (a, foot) = (
            2.4 * part(0.618_033_988_749_895) - 1.2,
            0.3 + 40.0 * part(0.754_877_666_246_693),
        );
        let radius = foot * (std::f64::consts::FRAC_PI_4 + a / 2.0).tan();
        let ax = Ax3::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::DX).unwrap();
        let (pln, con) = (Pln::new(ax), Cone::new(ax, a, foot).unwrap());
        let spine = Circ::new(ax.ax2().unwrap(), foot).unwrap();
        let (ds, mut d) = (DataStructure::new(), ChFiDSSurfData::new());
        let (f, r) = (Orientation::Forward, Orientation::Reversed);
        let full = 2.0 * std::f64::consts::PI;
        let first = full * part(0.569_840_290_998_053);
        let ok = make_fillet_pln_con(
            &ds,
            &mut d,
            &pln,
            &con,
            0.0,
            full,
            f,
            r,
            radius,
            &spine,
            first,
            f,
            i % 2 == 0,
        );
        assert!(ok.unwrap(), "{a} {foot}");
        let made = surface_in(&ds, d.surf());
    let Some(Surface::Sphere(ball)) = made.as_deref() else {
            panic!("no ball: {a} {foot}");
        };
        let c = ball.position().location();
        let to_wall = foot * a.cos() + c.z() * a.sin();
        assert!(c.x().hypot(c.y()) < 1.0e-14 * foot && (c.z() - radius).abs() < 1.0e-14 * foot);
        assert!((ball.radius() - radius).abs() < 1.0e-14 * foot && (to_wall - radius).abs() < 1.0e-13 * foot);
    }
}

/// A chamfer that goes past the tip of its cone, where the circle on the cone gets a negative radius, and a corner whose
/// spine stands upright on the plane.
#[test]
fn parts_without_a_sensible_answer() {
    run("blend_kpart_refused");
}

/// The files of `oracle/blend_nasty.cpp`: `BLEND_FILES` holds their paths without `.json`, separated by blanks.
#[test]
#[ignore = "needs BLEND_FILES"]
fn files_like_occt() {
    let files = std::env::var("BLEND_FILES").unwrap_or_default();
    files.split_whitespace().for_each(|f| {
        run(f);
    });
}
