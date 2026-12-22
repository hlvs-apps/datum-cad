//! The replay's structure, errors and pose math on the OCCT-free stub backend (the
//! geometry itself is checked against datum on OpenCascade:
//! `crates/datum-occt/tests/param_replay.rs`).

use std::collections::BTreeMap;

use datum_core::geom::{StubBackend, StubNode};

use super::*;

fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

/// A `w × d × h` box (h derived) placed once, plus a second, unplaced component.
fn boxes() -> ParamModel {
    let mut b = ModelBuilder::new("boxes");
    b.param("w", mm(40.0)).unwrap();
    b.derived("h", "w / 4 + 2mm").unwrap();
    b.guard("w", CmpOp::Gt, "10mm").unwrap();
    let c = b.component("block", ComponentRole::Made);
    let body = b.body(c, "block");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("w / 2").unwrap(),
        z: b.e("h").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let p = b.at("0mm", "0mm", "h").unwrap();
    b.occurrence(None, "block", c, p);
    let s = b.component("spare", ComponentRole::Made);
    let sb = b.body(s, "spare");
    let shape = Primitive::Sphere {
        diameter: b.e("w / 4").unwrap(),
    };
    b.feature(s, "ball", FeatureKind::Primitive { shape, body: sb });
    b.finish().unwrap()
}

#[test]
fn a_box_model_replays_one_body_per_component_and_places_its_occurrence() {
    let model = boxes();
    let mut stub = StubBackend::new();
    let point = BTreeMap::from([("w".to_string(), mm(60.0))]);
    let r = replay(&model, &point, &Scope::Assembly, &mut stub).expect("replays");
    assert_eq!(r.components.len(), 2);
    let block = r.component(ComponentId(0)).unwrap();
    assert_eq!(block.bodies.len(), 1);
    assert_eq!(block.bodies[0].name, "block");
    let h = block.shape.unwrap();
    // The box at the point: w = 60, w / 2 = 30, h = 60 / 4 + 2 = 17.
    assert_eq!(
        stub.node(h),
        Some(&StubNode::Box {
            dx: 60.0,
            dy: 30.0,
            dz: 17.0
        })
    );
    let occ = r.occurrence_named("block").unwrap();
    assert_eq!(occ.path, OccPath(vec![0]));
    assert_eq!(occ.pose.trans, [0.0, 0.0, 17.0]);
    assert!(occ.placed.is_some());
}

#[test]
fn a_component_scope_replays_that_component_alone() {
    let model = boxes();
    let mut stub = StubBackend::new();
    let r = replay(
        &model,
        &BTreeMap::new(),
        &Scope::Component(ComponentId(1)),
        &mut stub,
    )
    .unwrap();
    assert_eq!(r.components.len(), 1);
    assert_eq!(r.components[0].name, "spare");
    assert!(r.occurrences.is_empty());
    let e = replay(
        &model,
        &BTreeMap::new(),
        &Scope::Component(ComponentId(7)),
        &mut stub,
    )
    .unwrap_err();
    assert!(matches!(e, ReplayError::Scope(_)), "{e}");
}

#[test]
fn a_point_outside_the_model_is_an_error_not_a_build() {
    let model = boxes();
    let mut stub = StubBackend::new();
    let bad = BTreeMap::from([("w".to_string(), mm(5.0))]);
    let e = replay(&model, &bad, &Scope::Assembly, &mut stub).unwrap_err();
    assert!(
        matches!(
            &e,
            ReplayError::Guard {
                index: 0,
                status: GuardStatus::Violated,
                ..
            }
        ),
        "{e}"
    );
    let derived = BTreeMap::from([("h".to_string(), mm(5.0))]);
    let e = replay(&model, &derived, &Scope::Assembly, &mut stub).unwrap_err();
    assert!(
        matches!(&e, ReplayError::Point(i) if i[0].site == "point h"),
        "{e}"
    );
    assert!(stub.nodes().is_empty(), "nothing built");
}

/// A pipe along a line of 20 mm, then an arc through `arc` (its mid and end point), if any.
fn pipe(arc: Option<[(&str, &str); 2]>) -> ParamModel {
    let mut b = ModelBuilder::new("pipe");
    b.param("d", mm(6.0)).unwrap();
    let c = b.component("pipe", ComponentRole::Made);
    let body = b.body(c, "pipe");
    let start = b.p2("0mm", "0mm").unwrap();
    let mut segments = vec![Segment::Line {
        to: b.p2("0mm", "20mm").unwrap(),
    }];
    if let Some([mid, to]) = arc {
        segments.push(Segment::Arc {
            mid: b.p2(mid.0, mid.1).unwrap(),
            to: b.p2(to.0, to.1).unwrap(),
            radius: None,
        });
    }
    let path = b.sketch(
        c,
        "path",
        SketchPlane::Base(BasePlane::XZ),
        vec![Curve::Chain { start, segments }],
    );
    let center = b.p2("0mm", "0mm").unwrap();
    let diameter = b.e("d").unwrap();
    let prof = b.sketch(
        c,
        "section",
        SketchPlane::PathStart { path },
        vec![Curve::Circle { center, diameter }],
    );
    b.feature(
        c,
        "sweep",
        FeatureKind::Sweep {
            profile: prof,
            path,
            op: BodyOp::New(body),
        },
    );
    let at = b.identity().unwrap();
    b.occurrence(None, "pipe", c, at);
    b.finish().unwrap()
}

#[test]
fn a_sweep_along_one_line_is_an_extrude_along_its_tangent() {
    let mut stub = StubBackend::new();
    let r = replay(&pipe(None), &BTreeMap::new(), &Scope::Assembly, &mut stub).unwrap();
    let h = r.components[0].shape.unwrap();
    // The line runs along +Z from the origin: the canonical frame is the identity, so the
    // section is extruded straight up by the line's 20 mm.
    assert!(matches!(stub.node(h), Some(StubNode::Extrude { height, .. }) if *height == 20.0));
}

#[test]
fn a_chain_of_tangent_curves_is_one_segment_path_sweep() {
    // A quarter turn on 10 mm toward +X, tangent to the line.
    let bend = [
        ("10mm - 10mm * cos(45deg)", "20mm + 10mm * sin(45deg)"),
        ("10mm", "30mm"),
    ];
    let mut stub = StubBackend::new();
    let model = pipe(Some(bend));
    let r = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut stub).unwrap();
    let Some(StubNode::SegmentPathSweep { path, .. }) = stub.node(r.components[0].shape.unwrap())
    else {
        panic!("{:?}", stub.nodes())
    };
    let close = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-12);
    let joints = [
        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ([0.0, 0.0, 20.0], [0.0, 0.0, 1.0]),
        ([10.0, 0.0, 30.0], [1.0, 0.0, 0.0]),
    ];
    assert_eq!(path.joints.len(), joints.len());
    for (f, (origin, tangent)) in path.joints.iter().zip(joints) {
        // The section turns about the plane's normal only: one of its axes stays put.
        assert!(close(f.origin, origin) && close(f.z, tangent), "{f:?}");
        assert!(close(f.y, path.joints[0].y) && close(f.x, frame::cross(f.y, f.z)));
    }
    let [SweepPiece::Line, SweepPiece::Arc {
        centre,
        axis,
        angle,
    }] = path.pieces.as_slice()
    else {
        panic!("{:?}", path.pieces)
    };
    assert!(close(*centre, [10.0, 0.0, 20.0]) && close(*axis, [0.0, 1.0, 0.0]));
    assert!((angle - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
}

#[test]
fn a_feature_the_backend_cannot_build_is_an_error_naming_it() {
    let mut stub = StubBackend::new();
    // Not quite tangent to the line.
    let model = pipe(Some([("3mm", "27mm"), ("10mm", "30mm")]));
    let e = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut stub).unwrap_err();
    match &e {
        ReplayError::Feature {
            site,
            construct,
            message,
        } => {
            assert_eq!(site, "pipe/sweep");
            assert_eq!(*construct, Construct::Sweep);
            assert!(
                message.contains("a corner where segment 1 starts"),
                "{message}"
            );
        }
        other => panic!("{other}"),
    }
    // A frozen body without its B-rep, and the stub (no B-rep builder) with one.
    let mut b = ModelBuilder::new("f");
    let c = b.component("f", ComponentRole::Made);
    let body = b.body(c, "f");
    b.feature(
        c,
        "frozen gear",
        FeatureKind::Frozen(Frozen {
            body,
            geometry: FrozenRef {
                id: "spur_gear(…)".to_string(),
                brep: None,
            },
            ignores: Vec::new(),
            reason: String::new(),
        }),
    );
    let model = b.finish().unwrap();
    let e = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut stub).unwrap_err();
    assert!(
        matches!(&e, ReplayError::Feature { site, construct: Construct::Frozen, message }
            if site == "f/frozen gear" && message.contains("carries no B-rep")),
        "{e}"
    );
}

#[test]
fn poses_compose_and_convert_to_axis_angle() {
    let quarter = Pose {
        rot: frame::rotation([0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2),
        trans: [1.0, 0.0, 0.0],
    };
    let up = Pose {
        rot: Pose::IDENTITY.rot,
        trans: [0.0, 2.0, 3.0],
    };
    // First `up`, then the quarter turn about Z and the shift along X.
    let p = quarter.compose(&up);
    let close = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12);
    assert!(close(p.trans, [1.0 - 2.0, 0.0, 3.0]), "{:?}", p.trans);
    let (axis, angle, _) = p.axis_angle().unwrap();
    assert!(close(axis, [0.0, 0.0, 1.0]));
    assert!((angle - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    // A reflection is no pose.
    let flip = Pose::from_columns([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [0.0; 3]);
    assert!(flip.axis_angle().is_none());
}

#[test]
fn a_nan_measure_is_never_a_match() {
    let m = Measures {
        volume: 1000.0,
        area: 600.0,
        bbox_min: [0.0; 3],
        bbox_max: [10.0; 3],
        centroid: [5.0; 3],
    };
    assert_eq!(m.max_difference(&m), 0.0);
    for i in 0..11 {
        let mut r = m;
        match i {
            0 => r.volume = f64::NAN,
            1 => r.area = f64::NAN,
            2..=4 => r.bbox_min[i - 2] = f64::NAN,
            5..=7 => r.bbox_max[i - 5] = f64::NAN,
            _ => r.centroid[i - 8] = f64::NAN,
        }
        let d = m.max_difference(&r);
        assert!(d.is_nan(), "quantity {i}: {d}");
        // Also when datum's own measure is the NaN.
        assert!(r.max_difference(&m).is_nan(), "quantity {i} (datum's)");
    }
}
