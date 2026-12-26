// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_DraftAngle`, `Draft_Modification` and `Draft::Angle` against OCCT (`oracle/offset3d_draft.cpp`).

mod offset3d;

use occt_gp::{Ax3, Dir, Pln, Pnt};
use occt_offset::{draft, DraftAngle};
use occt_testkit::{fa, golden};
use occt_topo::{topods, ShapeEnum};
use offset3d::{dump, map, near, num, read, text, Index, Tally};
use serde_json::{json, Value};

fn case(t: &mut Tally, crashes: &mut usize, name: &str, c: &Value) {
    let s = read(&c["in"]);
    let ix = Index::new(&s);
    let fs = map(&s, ShapeEnum::Face);
    let face = |i: &Value| topods::face(fs.find_key(i.as_u64().unwrap() as usize)).unwrap();
    let [x, y, z] = fa::<3>(&c["d"]);
    let d = Dir::new(x, y, z).unwrap();
    let [z, tilted] = fa::<2>(&c["pl"]);
    let n = if tilted != 0.0 { Dir::new(0.1, 0.05, 1.0).unwrap() } else { Dir::new(0.0, 0.0, 1.0).unwrap() };
    let pl = Pln::new(Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, z), n));

    let angles = fs.iter().map(|f| draft::angle(&topods::face(f).unwrap(), &d).map_or(json!("x"), num)).collect();
    t.check(format!("{name} angles"), &Value::Array(angles), &c["angle"]);

    let mut a = DraftAngle::new(&s);
    let crash = c["r"] == "crash";
    let mut added = Vec::new();
    let mut why = Vec::new();
    for r in c["faces"].as_array().unwrap() {
        let angle = r[1].as_f64().unwrap() * std::f64::consts::PI / 180.0;
        let f = face(&r[0]);
        match a.add(&f, &d, angle, &pl, r[2] != 0) {
            Err(e) => {
                why.push(e.to_string());
                added.push(json!("x"));
            }
            Ok(()) if a.add_done().unwrap() => added.push(json!(1)),
            Ok(()) => {
                let state = json!([a.status().unwrap() as i32, ix.of(a.problematic_shape().unwrap())]);
                added.push(if a.remove(&f).is_err() { json!("x") } else { state });
            }
        }
    }
    let built = a.build();
    if crash {
        // OCCT ends the process. The port must come back with anything.
        *crashes += 1;
        return;
    }
    t.check(format!("{name} add {why:?}"), &Value::Array(added), &c["r"]["add"]);
    let r = &c["r"]["build"];
    if let Err(e) = built {
        t.check(format!("{name} build: {e}"), &json!("x"), r);
        return;
    }
    let state = json!([
        i32::from(a.is_done()),
        a.status().unwrap() as i32,
        ix.of(a.problematic_shape().unwrap())
    ]);
    t.check(format!("{name} status"), &state, &json!([r["done"], r["status"], r["bad"]]));
    if !a.is_done() || r["done"] != 1 {
        return;
    }
    let shape = text(a.shape().unwrap());
    if json!(shape) == r["s"] {
        t.same += 1;
    } else if near(&shape, r["s"].as_str().unwrap(), 1.0e-9) {
        // The parameters on a hyperbola come from asinh, whose last digit depends on the C library.
        t.near += 1;
    } else {
        dump(&name.replace(' ', "_"), &shape, r["s"].as_str().unwrap());
        t.check(format!("{name} shape"), &json!(shape), &r["s"]);
    }
    let mut hist = Vec::new();
    for f in fs.iter() {
        hist.push(json!([a.generated(f).unwrap().len(), a.modified(f).unwrap().len()]));
    }
    t.check(format!("{name} history"), &Value::Array(hist), &r["hist"]);
    let mut connected = Vec::new();
    for u in c["faces"].as_array().unwrap() {
        connected.push(a.connected_faces(&face(&u[0])).map_or(json!("x"), |l| ix.list(l)));
    }
    t.check(format!("{name} connected"), &Value::Array(connected), &r["connected"]);
    t.check(format!("{name} modified"), &a.modified_faces().map_or(json!("x"), |l| ix.list(l)), &r["modified"]);
}

fn compare(golden_name: &str) {
    let mut t = Tally::default();
    let mut crashes = 0;
    for c in golden(golden_name) {
        case(&mut t, &mut crashes, &format!("{} {}", c["name"].as_str().unwrap(), c["n"]), &c);
    }
    println!("{crashes} cases end OCCT");
    t.finish("draft angle");
    assert!(t.near <= 4, "{} shapes differ in the last digits", t.near);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn draft_angle() {
    compare("offset3d_draft");
}

/// The bodies of `oracle/offset3d_check.cpp`.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn other_bodies_as_occt() {
    compare("offset3d_check_draft");
}

/// Bores beside a seam, which the tilted side brings over it (`oracle/offset3d_second.cpp`), slanted prisms and parts of
/// spline surfaces.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn drafts_beside_seams_as_occt() {
    compare("offset3d_second_draft");
}

#[test]
fn some_drafts_beside_seams() {
    compare("offset3d_second_draft_small");
}
