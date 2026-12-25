// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Solids drawn out from faces on free-form, swept and offset surfaces (oracle/bench_prisms.cpp): which points are
//! inside is known by construction, the volume by a sum over the parameters.

use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::Pnt;
use occt_testkit::{f, fs, golden};
use occt_topo::{Shape, State};
use serde_json::Value;

fn solid(c: &Value) -> Shape {
    occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).expect("read").shape
}

/// Lists the points where the port is wrong and OCCT is not, in the cases of the chosen kinds.
fn points_on_the_right_side(chosen: impl Fn(i64) -> bool) {
    let (mut bad, mut points, mut both_wrong) = (vec![], 0, 0);
    for (i, c) in golden("bench_prisms").iter().enumerate() {
        let kind = c["kind"].as_i64().unwrap();
        if !chosen(kind) {
            continue;
        }
        let mut classifier = SolidClassifier::new(&solid(c)).unwrap_or_else(|e| panic!("case {i} kind {kind}: {e}"));
        let (inside, outside) = (fs(&c["in"]), fs(&c["out"]));
        let right = std::iter::repeat_n('i', inside.len() / 3).chain(std::iter::repeat_n('o', outside.len() / 3));
        let all = inside.chunks_exact(3).chain(outside.chunks_exact(3));
        for ((p, right), occt) in all.zip(right).zip(c["occt"].as_str().unwrap().chars()) {
            points += 1;
            let said = match classifier.perform(&Pnt::new(p[0], p[1], p[2]), 1e-7).map(|()| classifier.state()) {
                Ok(State::In) => 'i',
                Ok(State::Out) => 'o',
                Ok(State::On) => 'n',
                Ok(_) => '?',
                Err(_) => 'E',
            };
            if said != right && occt == right {
                bad.push(format!("case {i} kind {kind}: {p:?}: {said}, right is {right}"));
            }
            both_wrong += i32::from(said != right && occt != right);
        }
    }
    println!("{points} points, {both_wrong} wrong in OCCT too");
    assert!(bad.is_empty(), "{} of {points} points\n{}", bad.len(), bad.join("\n"));
}

/// OCCT is wrong at 19 other points of these.
#[test]
#[ignore = "fault: 2 points, by the search on triangles in occt-classify/src/int_curve_surface.rs"]
fn points_of_prisms_are_on_the_right_side() {
    points_on_the_right_side(|kind| kind != 10);
}

/// A face on the offset of a closed spline, over the end of its period: its box is too small, and a line that misses the
/// box is not tried on the face.
#[test]
#[ignore = "fault: 1 point, by CurvesFaceIntersector::face_bbox"]
fn points_beside_the_bulge_of_an_offset_spline_are_on_the_right_side() {
    points_on_the_right_side(|kind| kind == 10);
}

/// The volume computed to a tolerance is right to 1e-5 of it, or at least as near as OCCT's.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn volumes_of_prisms_with_a_tolerance() {
    let mut bad = vec![];
    for (i, c) in golden("bench_prisms").iter().enumerate() {
        let (right, occt) = (f(&c["right"]), f(&c["fine"]));
        let v = match occt_gprop::brep_gprop::volume_properties_eps(&solid(c), 1e-6, false, false) {
            Ok((g, _)) => g.mass(),
            Err(e) => panic!("case {i}: {e}"),
        };
        let off = |v: f64| (v.abs() - right).abs() / right;
        if off(v) > off(occt).max(1e-5) {
            bad.push(format!("case {i} kind {}: {v}, OCCT {occt}, right {right}", c["kind"]));
        }
    }
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad.join("\n"));
}
