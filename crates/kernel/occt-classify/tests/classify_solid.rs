// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepClass3d_SolidClassifier against goldens/classify_solid.json (oracle/classify_solid.cpp): one classifier per
//! solid over the golden's point sequence (the explorer keeps state between points), then PerformInfinitePoint.
//! Per point: state, raw SClassifier state, the face found, and the explorer's myFirstFace / myParamOnEdge.
//!
//! Lines cross free faces in another way than in OCCT (see DEPARTURES.md). A point within its tolerance of such a face, or
//! next to it, may be told another way. (OCCT took four such points for outside: one 5e-8 mm deep in the solid, and three
//! nearer to the face than the tolerance.)
use occt_brepadaptor::BRepAdaptorSurface;
use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::Error;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_gp::Pnt;
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::top_abs::{ShapeEnum, State};
use occt_topo::top_exp;
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::{Explorer, Face};
use serde_json::Value;

fn state_code(s: State) -> i64 {
    match s {
        State::In => 0,
        State::Out => 1,
        State::On => 2,
        State::Unknown => 3,
    }
}

fn is_free(f: &Face) -> bool {
    use occt_geom::SurfaceType::*;
    let s = BRepAdaptorSurface::new(f, true).unwrap();
    !matches!(s.get_type(), Plane | Cylinder | Cone | Sphere | Torus)
}

/// How far `p` is from the surface of `f`.
fn off(f: &Face, p: &Pnt) -> f64 {
    let s = BRepAdaptorSurface::new(f, true).unwrap().to_surface();
    let x = ExtPS::new(p, &s, 1e-9, 1e-9, ExtFlag::Min, ExtAlgo::Grad).unwrap();
    let all = (1..=x.nb_ext().unwrap()).map(|i| x.square_distance(i).unwrap().sqrt());
    all.fold(f64::INFINITY, f64::min)
}

#[derive(Default)]
struct Stats {
    agree: Agreement,
    solids: usize,
    points: usize,
    states: usize,
    mismatch: usize,
    not_ported: usize,
    solids_not_ported: usize,
    reasons: std::collections::BTreeMap<String, usize>,
    first_bad: Vec<String>,
}

impl Stats {
    fn bad(&mut self, s: String) {
        self.mismatch += 1;
        if self.first_bad.len() < 20 {
            self.first_bad.push(s);
        }
    }
}

/// Compares one result; `false` when the classifier hit an unported path (the rest of the sequence is skipped,
/// since the explorer's state would no longer follow OCCT's).
fn compare(
    st: &mut Stats,
    id: &str,
    sc: &SolidClassifier,
    faces: &IndexedMapOfShape,
    r: Result<(), Error>,
    p: &Value,
    beside_a_free_face: impl Fn() -> bool,
) -> bool {
    match r {
        Err(Error::NotImplemented(m)) => {
            st.not_ported += 1;
            *st.reasons.entry(format!("{m} ({})", id.split(" pt").next().unwrap_or(id))).or_default() += 1;
            return false;
        }
        Err(e) => {
            st.bad(format!("{id}: Rust error {e}"));
            return false;
        }
        Ok(()) => {}
    }
    if p.get("err").is_some() {
        st.bad(format!("{id}: OCCT threw, Rust returned {:?}", sc.state()));
        return false;
    }
    st.states += 1;
    let s = state_code(sc.state());
    let m = sc.raw_state() as i64;
    let fi = sc.face().map(|f| faces.find_index(f) as i64).unwrap_or(0);
    let ff = sc.explorer.first_face() as i64;
    if s != p["s"].as_i64().unwrap()
        || m != p["m"].as_i64().unwrap()
        || fi != p["f"].as_i64().unwrap()
        || ff != p["ff"].as_i64().unwrap()
    {
        if beside_a_free_face() {
            return true;
        }
        st.bad(format!("{id}: state {s} raw {m} face {fi} ff {ff}, OCCT {} {} {} {}", p["s"], p["m"], p["f"], p["ff"]));
    }
    st.agree.check(|| format!("{id} pe"), sc.explorer.param_on_edge(), f(&p["pe"]));
    true
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn classify_solid() {
    let mut st = Stats::default();
    let only: Option<usize> = std::env::var("CS_CASE").ok().map(|s| s.parse().unwrap());
    for (ci, c) in golden("classify_solid").iter().enumerate() {
        if only.is_some_and(|o| o != ci) {
            continue;
        }
        st.solids += 1;
        let name = c["name"].as_str().unwrap();
        let shape = occt_topo::brep_tools::read(c["brep"].as_str().unwrap())
            .unwrap_or_else(|e| panic!("{name}: read: {e:?}"))
            .shape;
        let mut faces = IndexedMapOfShape::new();
        top_exp::map_shapes(&shape, ShapeEnum::Face, &mut faces);
        let pts = c["pts"].as_array().unwrap();
        st.points += pts.len();
        let mut sc = match SolidClassifier::new(&shape) {
            Ok(sc) => sc,
            Err(Error::NotImplemented(_)) => {
                st.not_ported += pts.len();
                st.solids_not_ported += 1;
                continue;
            }
            Err(e) => {
                st.bad(format!("case {ci} {name}: build error {e}"));
                continue;
            }
        };
        let free: Vec<Face> = Explorer::find(&shape, ShapeEnum::Face).map(Face::from_shape_unchecked).filter(is_free).collect();
        let mut ok = true;
        for (pi, p) in pts.iter().enumerate() {
            let id = format!("case {ci} {name} pt {pi}");
            let q = fs(&p["q"]);
            let (at, tol) = (Pnt::new(q[0], q[1], q[2]), f(&p["t"]));
            let r = sc.perform(&at, tol);
            // (The explorer goes on from where the point before left it.)
            if !compare(&mut st, &id, &sc, &faces, r, p, || free.iter().any(|f| off(f, &at) < tol.max(1e-6))) {
                st.not_ported += pts.len() - pi - 1;
                ok = false;
                break;
            }
        }
        if ok {
            let r = sc.perform_infinite_point();
            compare(&mut st, &format!("case {ci} {name} infinite"), &sc, &faces, r, &c["inf"], || false);
        } else {
            st.solids_not_ported += 1;
        }
    }
    eprintln!(
        "classify_solid: {} solids ({} not ported), {} points, {} compared, {} mismatches",
        st.solids, st.solids_not_ported, st.points, st.states, st.mismatch
    );
    for (r, n) in &st.reasons {
        eprintln!("  not ported: {r} x{n}");
    }
    for b in &st.first_bad {
        eprintln!("  {b}");
    }
    st.agree.assert_within("classify_solid", 0);
    assert!(st.first_bad.is_empty(), "{} disagreements", st.mismatch);
}
