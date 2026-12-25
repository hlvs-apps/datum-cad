// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTopAdaptor_FClass2d and CSLib_Class2d against goldens/classify_fclass2d.json (oracle/classify_fclass2d.cpp).
use occt_classify::fclass2d::FClass2d;
use occt_gp::Pnt2d;
use occt_testkit::{f, fs, golden, Agreement};
use occt_geom::geom2d::GeomCurve2d;
use occt_topo::brep::tool::curve_on_surface;
use occt_topo::top_abs::{ShapeEnum, State};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face};

fn code(r: occt_classify::Result<State>) -> f64 {
    match r {
        Ok(State::In) => 0.0,
        Ok(State::Out) => 1.0,
        Ok(State::On) => 2.0,
        Ok(State::Unknown) => 3.0,
        Err(_) => -1.0,
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn classify_fclass2d() {
    let mut agree = Agreement::default();
    let (mut faces, mut points, mut states, mut mism, mut not_impl) = (0, 0, 0, 0, 0);
    let mut bad = Vec::new();
    for (ci, c) in golden("classify_fclass2d").iter().enumerate() {
        let name = c["name"].as_str().unwrap();
        let face = Face::from_shape_unchecked(occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape);
        let toluv = f(&c["toluv"]);
        let fc = match FClass2d::new(&face, toluv) {
            Ok(fc) => fc,
            Err(occt_classify::Error::NotImplemented(m)) => {
                not_impl += 1;
                eprintln!("case {ci} {name}: not ported: {m}");
                continue;
            }
            Err(e) => {
                assert!(c.get("err").is_some(), "case {ci} {name}: Rust error {e}, OCCT built");
                continue;
            }
        };
        assert!(c.get("err").is_none(), "case {ci} {name}: OCCT threw, Rust built");
        faces += 1;
        let orien: Vec<f64> = fc.orientations().iter().map(|&o| o as f64).collect();
        if orien != fs(&c["orien"]) {
            mism += 1;
            bad.push(format!("case {ci} {name}: orien {orien:?}, OCCT {}", c["orien"]));
            continue;
        }
        let (a, b, cc, d) = fc.bounds();
        agree.check_all(&format!("case {ci} bounds"), &[a, b, cc, d], &fs(&c["bounds"]));
        states += 1;
        if code(fc.perform_infinite_point()) != f(&c["inf"]) {
            mism += 1;
            bad.push(format!("case {ci} {name}: infinite point"));
        }
        for (pi, p) in c["pts"].as_array().unwrap().iter().enumerate() {
            points += 1;
            let q = fs(&p["p"]);
            let pt = Pnt2d::new(q[0], q[1]);
            let tol = f(&p["t"]);
            let r = [
                code(fc.perform(&pt, true)),
                code(fc.perform(&pt, false)),
                code(fc.test_on_restriction(&pt, tol, true)),
                code(fc.test_on_restriction(&pt, tol, false)),
            ];
            let mut cl = Vec::new();
            for k in fc.classes() {
                cl.push(k.si_dans(&pt) as i32 as f64);
                cl.push(k.si_dans_on_mode(&pt, tol) as i32 as f64);
            }
            states += 4 + cl.len();
            if r.as_slice() != fs(&p["s"]).as_slice() || cl != fs(&p["c"]) {
                mism += 1;
                if bad.len() < 20 {
                    bad.push(format!("case {ci} {name} pt {pi}: {r:?} {cl:?}, OCCT {} {}", p["s"], p["c"]));
                }
            }
        }
    }
    eprintln!("classify_fclass2d: {faces} faces, {points} points, {states} states, {mism} mismatches, {not_impl} not ported");
    for b in &bad {
        eprintln!("  {b}");
    }
    agree.assert_within("classify_fclass2d", 0);
    assert_eq!(mism, 0);
}

/// Where a point lies by a polygon so fine that it is within 1e-9 of the wire: 0 inside, 1 outside, 2 on it (1e-7).
fn by_counting(face: &Face, p: &Pnt2d) -> f64 {
    const STEPS: usize = 200_000;
    let (mut inside, mut near) = (false, f64::MAX);
    let mut ex = Explorer::find(face, ShapeEnum::Edge);
    while ex.more() {
        let (c, a, b, _) = curve_on_surface(&Edge::from_shape_unchecked(ex.current().clone()), face);
        let c = c.unwrap();
        let at = |i: usize| c.d0(a + (b - a) * i as f64 / STEPS as f64).unwrap();
        let mut q = at(0);
        for i in 1..=STEPS {
            let r = at(i);
            if (q.y() > p.y()) != (r.y() > p.y()) && p.x() < q.x() + (p.y() - q.y()) / (r.y() - q.y()) * (r.x() - q.x()) {
                inside = !inside;
            }
            let (dx, dy) = (r.x() - q.x(), r.y() - q.y());
            let t = (((p.x() - q.x()) * dx + (p.y() - q.y()) * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
            near = near.min((q.x() + t * dx - p.x()).hypot(q.y() + t * dy - p.y()));
            q = r;
        }
        ex.next();
    }
    match (near < 1e-7, inside) {
        (true, _) => 2.0,
        (_, true) => 0.0,
        _ => 1.0,
    }
}

/// Faces narrower than the first polygon follows them (oracle/classify_thin.cpp). Where the answer is another one
/// than OCCT's, OCCT's is wrong.
#[test]
fn thin_faces() {
    let (mut points, mut better, mut bad) = (0, 0, Vec::new());
    for c in golden("classify_thin") {
        let name = c["name"].as_str().unwrap();
        let face = Face::from_shape_unchecked(occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape);
        let fc = FClass2d::new(&face, 1e-7).unwrap();
        if code(fc.perform_infinite_point()) != f(&c["inf"]) {
            bad.push(format!("{name}: infinite point"));
        }
        for p in c["p"].as_array().unwrap() {
            points += 1;
            let q = fs(p);
            let pt = Pnt2d::new(q[0], q[1]);
            let r = [
                code(fc.perform(&pt, false)),
                code(fc.perform(&pt, true)),
                code(fc.test_on_restriction(&pt, 1e-5, false)),
            ];
            if r[..2] != q[2..4] && r[2] == q[4] && r[0] == r[1] && r[0] == by_counting(&face, &pt) {
                better += 1;
            } else if r[..] != q[2..] {
                bad.push(format!("{name}: {r:?} at {:?}, OCCT {:?}", &q[..2], &q[2..]));
            }
        }
    }
    eprintln!("classify_thin: {points} points, {better} where OCCT is wrong, {} different", bad.len());
    bad.iter().take(20).for_each(|b| eprintln!("  {b}"));
    assert!(points > 0 && bad.is_empty());
}
