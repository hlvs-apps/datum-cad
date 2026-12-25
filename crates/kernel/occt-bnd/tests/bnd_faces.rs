// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::Add on faces of every kind of surface, against OCCT (oracle/bnd_faces.cpp) and against points on the face.
mod common;
use common::*;
use occt_bnd::brep_bnd_lib as bb;
use occt_gp::Pnt;

struct Case {
    name: String,
    text: String,
    port: Result<occt_bnd::BndBox, occt_bnd::Error>,
    occt: Vec<f64>,
    points: Vec<f64>,
}

impl Case {
    /// Whether one of the surfaces is of the kind with this number in the text of BRepTools::Write.
    fn has(&self, kind: &str) -> bool {
        let surfaces = self.text.split("\nSurfaces ").nth(1).and_then(|s| s.split("\nTriangulations").next());
        surfaces.is_some_and(|s| s.lines().any(|l| l.starts_with(kind)))
    }

    /// How far the farthest point lies outside of the port's box.
    fn outside(&self) -> f64 {
        let Ok(b) = &self.port else { return f64::INFINITY };
        let l = b.limits();
        let far = |p: &[f64]| (0..3).map(|k| (l[2 * k] - p[k]).max(p[k] - l[2 * k + 1])).fold(0.0, f64::max);
        self.points.chunks_exact(3).filter(|p| b.is_out_pnt(&Pnt::new(p[0], p[1], p[2]))).map(far).fold(0.0, f64::max)
    }
}

fn cases() -> Vec<Case> {
    let boxed = |(i, c): (usize, &serde_json::Value)| {
        let text = c["brep"].as_str().unwrap().to_string();
        let shape = occt_topo::brep_tools::read(&text).unwrap_or_else(|e| panic!("case {i}: read: {e:?}")).shape;
        let mut b = occt_bnd::BndBox::new();
        let port = bb::add(&shape, &mut b, true).map(|()| b);
        Case { name: format!("case {i} kind {}", c["kind"]), text, port, occt: fs(&c["r"]), points: fs(&c["p"]) }
    };
    golden("bnd_faces").iter().enumerate().map(boxed).collect()
}

const BEZIER: &str = "8 ";
const SPLINE: &str = "9 ";
const OFFSET: &str = "11 ";

/// A part of a Bezier surface has a box of its own (DEPARTURES.md).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_box_of_a_face_is_occts() {
    let (mut bad, mut same) = (vec![], 0);
    for c in cases().iter().filter(|c| !c.has(BEZIER)) {
        let mut v = vec![];
        match &c.port {
            Ok(b) => raw3(&mut v, b),
            Err(e) => {
                bad.push(format!("{}: {e}", c.name));
                continue;
            }
        }
        if occt_testkit::has_ring(&c.text) {
            let_ring_reach_farther(&mut v, &c.occt);
        }
        same += 1;
        if v.iter().zip(&c.occt).any(|(a, b)| occt_testkit::ulps(*a, *b) > 0) {
            bad.push(format!("{}:\n  {v:?}\n  {:?}", c.name, c.occt));
        }
    }
    assert!(bad.is_empty(), "{} of {same} differ\n{}", bad.len(), bad.join("\n"));
    assert!(same > 2900);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn the_box_of_a_face_holds_its_points() {
    let far = |c: &Case| Some(c.outside()).filter(|x| *x > 1e-6).map(|x| format!("{}: a point {x:.3e} outside", c.name));
    let bad: Vec<String> = cases().iter().filter(|c| !c.has(SPLINE) && !c.has(OFFSET)).filter_map(far).collect();
    assert!(bad.is_empty(), "{} boxes too small\n{}", bad.len(), bad.join("\n"));
}

/// Over the end of its period the box of a closed spline surface comes from points on a grid. Case 1612 is the offset of a
/// turned spline.
#[test]
#[ignore = "fault: too small by up to 9 % of the size of the face; OCCT's is the same"]
fn the_box_of_a_face_on_a_spline_or_an_offset_holds_its_points() {
    let far = |c: &Case| Some(c.outside()).filter(|x| *x > 1e-6).map(|x| format!("{}: a point {x:.3e} outside", c.name));
    let bad: Vec<String> = cases().iter().filter(|c| c.has(SPLINE) || c.has(OFFSET)).filter_map(far).collect();
    assert!(bad.is_empty(), "{} boxes too small\n{}", bad.len(), bad.join("\n"));
}
