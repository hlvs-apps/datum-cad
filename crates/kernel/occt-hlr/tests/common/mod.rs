// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The bodies and views of oracle/hlr_common.hxx, read back from a golden.
#![allow(dead_code)]

use occt_gp::{Ax2, Dir, Pnt, Vec3};
use occt_hlr::hlralgo::Projector;
use occt_topo::Shape;
use serde_json::Value;
use std::collections::BTreeMap;

/// The bodies of a golden by name, and its other cases.
pub fn bodies_and_cases(name: &str) -> (BTreeMap<String, Shape>, Vec<Value>) {
    let mut bodies = BTreeMap::new();
    let mut cases = Vec::new();
    for c in occt_testkit::golden(name) {
        match c.get("body") {
            Some(b) => {
                let shape = occt_shapediff::read_text(c["text"].as_str().expect("text")).expect("a shape");
                bodies.insert(b.as_str().expect("a name").to_string(), shape);
            }
            None => cases.push(c),
        }
    }
    (bodies, cases)
}

/// The projector of the view of that name in oracle/hlr_common.hxx, from the same numbers.
pub fn projector(c: &Value) -> Projector {
    let dir = |v: [f64; 3]| Dir::from_vec(Vec3::new(v[0], v[1], v[2])).expect("a direction");
    let o = Pnt::new(0.0, 0.0, 0.0);
    let (n, x) = match c["view"].as_str().expect("a view") {
        "top" => ([0.0, 0.0, 1.0], None),
        "bottom" => ([0.0, 0.0, -1.0], None),
        "front" => ([0.0, -1.0, 0.0], Some([1.0, 0.0, 0.0])),
        "right" => ([1.0, 0.0, 0.0], Some([0.0, 1.0, 0.0])),
        "corner" => ([1.0, 1.0, 1.0], None),
        "iso" => ([1.0, -1.0, 2f64.sqrt()], Some([1.0, 1.0, 0.0])),
        "skew" | "eye" => ([1.0, 2.0, 3.0], None),
        "low" => ([0.9, -0.4, 0.1], None),
        "under" => ([-0.3, 0.7, -0.6], None),
        v => panic!("no view {v}"),
    };
    let ax = match x {
        Some(x) => Ax2::new(o, dir(n), dir(x)).expect("a frame"),
        None => Ax2::from_pnt_dir(o, dir(n)),
    };
    match c["persp"].as_bool() {
        Some(true) => Projector::from_ax2_perspective(&ax, occt_testkit::f(&c["focus"])),
        _ => Projector::from_ax2(&ax),
    }
}

/// The first line in which two texts are different.
pub fn first_difference(want: &str, got: &str) -> Option<String> {
    if want == got {
        return None;
    }
    let i = want.lines().zip(got.lines()).position(|(a, b)| a != b).unwrap_or(0);
    let line = |t: &str| t.lines().nth(i).unwrap_or_default().chars().take(150).collect::<String>();
    Some(format!("line {i}: OCCT {:?}, here {:?}", line(want), line(got)))
}

/// Drawings that OCCT gets wrong: the body and the view. From the front or the right the seam is an outline (DEPARTURES.md,
/// `vertex_along`; `a_ring_from_the_side` says what is right), from below and above a closed curve behind the face is
/// drawn as seen (`intersect_edges`; `the_seam_of_a_ball_from_above_and_below`).
const WRONG_IN_OCCT: [(&str, &str); 7] = [
    ("torus", "front"),
    ("dished-box", "front"),
    ("ring-in-box", "front"),
    ("nurbs-ring", "front"),
    ("drilled-ball", "right"),
    ("sphere", "bottom"),
    ("spline-turned", "top"),
];

/// Fails when something is different, and shows the first of it. A `wrong` begins with the bodies and the view: "a+b from
/// top". Of `WRONG_IN_OCCT` it is said only.
pub fn report(what: &str, cases: usize, wrong: &[String]) {
    let expected = |w: &&String| {
        let Some((on, rest)) = w.split_once(" from ") else { return false };
        let view = match rest.split([' ', ':']).next().unwrap_or("") {
            "[0,-1,0]" => "front",
            "[1,0,0]" => "right",
            "[0,0,-1]" => "bottom",
            "[0,0,1]" => "top",
            v => v,
        };
        on.split('+').any(|b| WRONG_IN_OCCT.contains(&(b, view)))
    };
    let (known, wrong): (Vec<_>, Vec<_>) = wrong.iter().partition(expected);
    println!("{cases} {what}, {} different, and {} that OCCT gets wrong", wrong.len(), known.len());
    let shown: Vec<_> = wrong.iter().map(|w| w.chars().take(400).collect::<String>()).take(40).collect();
    assert!(wrong.is_empty(), "{}", shown.join("\n"));
}

/// Processor time of this thread in ms.
pub fn cpu_ms() -> f64 {
    let s = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap();
    s.split_whitespace().next().unwrap().parse::<f64>().unwrap() / 1e6
}
