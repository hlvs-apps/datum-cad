//! W3b backend contract, kernel-free: the geometry-free validators both backends share
//! (`validate_revolve_profile`, `validate_point_path`) and the dependency-free
//! `StubBackend`'s behaviour for the new trait methods (`sphere`, `revolve_profile`,
//! `sweep_point_path`, `classify_points`, `faces_in_region`, arena mark/truncate).

use datum_core::geom::{
    validate_point_path, validate_revolve_profile, GeometryBackend, Handle, PathUp,
    PointPathDefect, PointPathSpec, ProfileAxis, RevolveDefect, StubBackend, StubNode,
    MAX_POINT_PATH_POINTS,
};
use std::f64::consts::TAU;

fn spec(points: Vec<(f64, f64, f64)>, closed: bool) -> PointPathSpec {
    PointPathSpec {
        points,
        closed,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    }
}

fn square() -> Vec<(f64, f64, f64)> {
    vec![
        (0.0, 0.0, 0.0),
        (10.0, 0.0, 0.0),
        (10.0, 10.0, 0.0),
        (0.0, 10.0, 0.0),
    ]
}

#[test]
fn revolve_validation_accepts_a_full_turn_and_rejects_degenerate_requests() {
    assert_eq!(validate_revolve_profile(ProfileAxis::Y, TAU), Ok(()));
    assert_eq!(validate_revolve_profile(ProfileAxis::Y, 0.5), Ok(()));
    for angle in [0.0, -0.1, TAU + 1e-3, f64::NAN, f64::INFINITY] {
        assert!(
            matches!(
                validate_revolve_profile(ProfileAxis::Y, angle),
                Err(RevolveDefect::AngleOutOfRange { .. })
            ),
            "{angle}"
        );
    }
    let zero = ProfileAxis {
        point: (1.0, 2.0),
        dir: (0.0, 0.0),
    };
    assert_eq!(
        validate_revolve_profile(zero, 1.0),
        Err(RevolveDefect::ZeroAxis)
    );
    let inf = ProfileAxis {
        point: (f64::INFINITY, 0.0),
        dir: (0.0, 1.0),
    };
    assert_eq!(
        validate_revolve_profile(inf, 1.0),
        Err(RevolveDefect::NonFiniteAxis)
    );
}

#[test]
fn point_path_validation_reports_each_defect() {
    use PointPathDefect::*;
    assert_eq!(validate_point_path(&spec(square(), true)), Ok(()));
    assert_eq!(validate_point_path(&spec(square(), false)), Ok(()));
    // An open collinear path is a valid straight sweep; a collinear LOOP is not.
    let line = vec![(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (9.0, 0.0, 0.0)];
    assert_eq!(validate_point_path(&spec(line.clone(), false)), Ok(()));
    assert_eq!(validate_point_path(&spec(line, true)), Err(CollinearLoop));
    assert_eq!(
        validate_point_path(&spec(vec![(0.0, 0.0, 0.0)], false)),
        Err(TooFewPoints { got: 1, min: 2 })
    );
    assert_eq!(
        validate_point_path(&spec(square()[..2].to_vec(), true)),
        Err(TooFewPoints { got: 2, min: 3 })
    );
    let many: Vec<_> = (0..=MAX_POINT_PATH_POINTS)
        .map(|i| (i as f64, 0.0, 0.0))
        .collect();
    assert!(matches!(
        validate_point_path(&spec(many, false)),
        Err(TooManyPoints { .. })
    ));
    let mut nan = square();
    nan[2].1 = f64::NAN;
    assert_eq!(
        validate_point_path(&spec(nan, false)),
        Err(NonFinitePoint { index: 2 })
    );
    let mut dup = square();
    dup.insert(2, (10.0, 0.0, 0.0));
    assert_eq!(
        validate_point_path(&spec(dup, false)),
        Err(DuplicatePoint {
            first: 1,
            second: 2
        })
    );
    // A loop must not repeat its first point at the end.
    let mut repeat = square();
    repeat.push((0.0, 0.0, 0.0));
    assert_eq!(
        validate_point_path(&spec(repeat, true)),
        Err(DuplicatePoint {
            first: 4,
            second: 0
        })
    );
    let mut zero_up = spec(square(), true);
    zero_up.up = PathUp::Fixed((0.0, 0.0, 0.0));
    assert_eq!(
        validate_point_path(&zero_up),
        Err(DegenerateUp { index: 0 })
    );
    let mut short = spec(square(), true);
    short.up = PathUp::PerPoint(vec![(0.0, 0.0, 1.0); 3]);
    assert_eq!(
        validate_point_path(&short),
        Err(UpCountMismatch { got: 3, points: 4 })
    );
    let mut flip = spec(square(), true);
    flip.up = PathUp::PerPoint(vec![
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 1.0),
        (0.0, 1.0, 0.0),
        (0.0, 1.0, -0.5),
    ]);
    // Every consecutive pair is within 90 degrees except the loop's closing pair 3 -> 0.
    assert_eq!(
        validate_point_path(&flip),
        Err(UpTurnTooSharp {
            first: 3,
            second: 0
        })
    );
    // Messages are the stable texts the backends report.
    assert_eq!(
        CollinearLoop.to_string(),
        "the points of a closed point path are all collinear"
    );
}

#[test]
fn the_stub_records_the_new_builders_and_mirrors_their_input_rules() {
    let mut b = StubBackend::new();
    let s = b.sphere(8.0).expect("sphere");
    assert_eq!(b.node(s), Some(&StubNode::Sphere { diameter: 8.0 }));
    assert!(b
        .sphere(0.0)
        .unwrap_err()
        .message
        .contains("positive and finite"));

    let face = b.profile(&[(1.0, 0.0), (2.0, 0.0), (2.0, 1.0)]).unwrap();
    let r = b
        .revolve_profile(face, ProfileAxis::Y, 1.0)
        .expect("revolve");
    assert!(matches!(b.node(r), Some(StubNode::RevolveProfile { angle, .. }) if *angle == 1.0));
    let e = b.revolve_profile(face, ProfileAxis::Y, 0.0).unwrap_err();
    assert!(
        e.message.contains("angle must be greater than 0"),
        "{}",
        e.message
    );

    let p = b
        .sweep_point_path(face, &spec(square(), true))
        .expect("sweep");
    assert_eq!(
        b.node(p),
        Some(&StubNode::PointPathSweep {
            inner: face,
            path_points: 4,
            closed: true
        })
    );
    let e = b
        .sweep_point_path(face, &spec(vec![(0.0, 0.0, 0.0)], false))
        .unwrap_err();
    assert!(e.message.contains("at least 2 points"), "{}", e.message);
    assert!(b
        .sweep_point_path(Handle(999), &spec(square(), true))
        .unwrap_err()
        .message
        .contains("out of range"));
}

#[test]
fn the_stub_cannot_classify_or_select_faces_and_says_so() {
    let mut b = StubBackend::new();
    let region = b.box3(1.0, 1.0, 1.0).unwrap();
    let before = b.nodes().len();
    let e = b
        .classify_points(region, &[[0.5, 0.5, 0.5]], 1e-3)
        .unwrap_err();
    assert!(
        e.message.contains("unmeasurable without a real kernel"),
        "{}",
        e.message
    );
    let e = b.faces_in_region(region, region).unwrap_err();
    assert!(
        e.message.contains("unmeasurable without a real kernel"),
        "{}",
        e.message
    );
    assert_eq!(b.nodes().len(), before, "queries record no node");
}

#[test]
fn the_stub_arena_truncates_and_refuses_stale_handles_and_marks() {
    let mut b = StubBackend::new();
    let keep = b.box3(1.0, 1.0, 1.0).unwrap();
    let mark = b.arena_mark();
    assert_eq!(b.arena_len(), Some(1));
    let mut released = Vec::new();
    for i in 0..50 {
        let c = b.cylinder(1.0 + i as f64, 2.0).unwrap();
        let t = b.translate(c, 1.0, 0.0, 0.0).unwrap();
        released.push(t);
        b.arena_truncate(mark).unwrap();
        assert_eq!(b.arena_len(), Some(1), "bounded after iteration {i}");
    }
    // The arena re-grows over the released slots; old handles stay refused.
    let fresh = b.box3(2.0, 2.0, 2.0).unwrap();
    let _more = b.box3(3.0, 3.0, 3.0).unwrap();
    assert_ne!(fresh, Handle(1), "a reused slot carries a new generation");
    for h in released {
        let e = b.translate(h, 0.0, 0.0, 1.0).unwrap_err();
        assert!(e.message.contains("stale"), "{}", e.message);
        assert_eq!(b.node(h), None);
    }
    assert!(
        b.translate(keep, 0.0, 0.0, 1.0).is_ok(),
        "pre-mark handles stay valid"
    );
    assert!(matches!(b.node(fresh), Some(StubNode::Box { dx, .. }) if *dx == 2.0));

    // A mark inside a region an outer truncate gave up is stale.
    let outer = b.arena_mark();
    b.box3(4.0, 4.0, 4.0).unwrap();
    let inner = b.arena_mark();
    b.box3(5.0, 5.0, 5.0).unwrap();
    b.arena_truncate(outer).unwrap();
    b.box3(6.0, 6.0, 6.0).unwrap();
    b.box3(7.0, 7.0, 7.0).unwrap();
    let e = b.arena_truncate(inner).unwrap_err();
    assert!(e.message.contains("stale"), "{}", e.message);
    assert!(
        b.arena_truncate(outer).is_ok(),
        "the outer mark is reusable"
    );
}

#[test]
fn a_backend_without_arena_support_keeps_everything() {
    // The trait defaults: a dummy mark whose truncate is a no-op, and no length report.
    struct Bare;
    impl GeometryBackend for Bare {
        fn cylinder(&mut self, _: f64, _: f64) -> datum_core::geom::GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cone(&mut self, _: f64, _: f64, _: f64) -> datum_core::geom::GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn box3(&mut self, _: f64, _: f64, _: f64) -> datum_core::geom::GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cut(&mut self, a: Handle, _: Handle) -> datum_core::geom::GeometryResult<Handle> {
            Ok(a)
        }
        fn fuse(&mut self, a: Handle, _: Handle) -> datum_core::geom::GeometryResult<Handle> {
            Ok(a)
        }
        fn translate(
            &mut self,
            h: Handle,
            _: f64,
            _: f64,
            _: f64,
        ) -> datum_core::geom::GeometryResult<Handle> {
            Ok(h)
        }
        fn compound(&mut self, _: &[Handle]) -> datum_core::geom::GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn distance(&mut self, _: Handle, _: Handle) -> datum_core::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn common_volume(&mut self, _: Handle, _: Handle) -> datum_core::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn volume(&mut self, _: Handle) -> datum_core::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn bounding_extent(
            &mut self,
            _: Handle,
            _: f64,
            _: f64,
            _: f64,
        ) -> datum_core::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn write_step(
            &mut self,
            _: Handle,
            _: &std::path::Path,
        ) -> datum_core::geom::GeometryResult<()> {
            Ok(())
        }
        fn write_stl(
            &mut self,
            _: Handle,
            _: &std::path::Path,
            _: f64,
        ) -> datum_core::geom::GeometryResult<usize> {
            Ok(0)
        }
    }
    let mut b = Bare;
    let m = b.arena_mark();
    assert!(b.arena_truncate(m).is_ok());
    assert_eq!(b.arena_len(), None);
    assert!(
        b.sphere(1.0).is_err(),
        "unimplemented builders are clean errors"
    );
    assert!(b
        .sweep_point_path(Handle(0), &spec(square(), true))
        .is_err());
}
